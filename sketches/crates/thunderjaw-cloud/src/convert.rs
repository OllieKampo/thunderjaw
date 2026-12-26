use crate::{Error, Result, error::check};
use thunderjaw_core::{DepthImage, Duration, Float, LaserScan, Point3, PointCloud, Transform3, Twist3, Vector3};

/// Which readings become points.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct Sampling<T: Float = f64> {
    pub every: u32, // 2 takes every second beam, or every second pixel of every second row
    pub nearest: T, // m
    pub furthest: T,
}

impl<T: Float> Default for Sampling<T> {
    fn default() -> Self { Self { every: 1, nearest: T::zero(), furthest: T::INFINITY } }
}

impl<T: Float> Sampling<T> {
    /// Infinity, minus infinity and NaN say that there is nothing to see here.
    fn takes(&self, range: T) -> bool { range.is_finite() && range >= self.nearest && range <= self.furthest }
    fn check(&self) -> Result<()> { check(self.every > 0, "every first, second or later reading") }
}

/// A flat cloud in the sensor's frame, with the age of each point if the scan took time.
pub fn scan_to_cloud<T: Float>(scan: &LaserScan<T>, sampling: &Sampling<T>) -> Result<PointCloud<T>> {
    sampling.check()?;
    let taken = || (0..scan.ranges.len()).step_by(sampling.every as usize).filter(|&beam| sampling.takes(scan.ranges[beam]));
    let place = |beam: usize| {
        let (sin, cos) = scan.angle(beam).sin_cos();
        Point3::from(Vector3::new(cos, sin, T::zero()) * scan.ranges[beam])
    };
    let last = scan.ranges.len().max(2) - 1;
    let sweep = scan.sweep.as_secs::<T>();
    let age = |beam: usize| sweep * T::lit((last - beam.min(last)) as f64 / last as f64);
    let ages = (scan.sweep > Duration::ZERO).then(|| taken().map(age).collect());
    Ok(PointCloud { ages, ..PointCloud::new(taken().map(place).collect()) })
}

/// A cloud in the camera's frame, row by row.
pub fn depth_to_cloud<T: Float>(image: &DepthImage<T>, sampling: &Sampling<T>) -> Result<PointCloud<T>> {
    sampling.check()?;
    let (width, height) = (image.camera.width as usize, image.camera.height as usize);
    let (expected, found) = (width * height, image.depths.len());
    if expected != found { return Err(thunderjaw_core::Error::LengthMismatch { expected, found }.into()) }
    let every = sampling.every as usize;
    let pixels = (0..height).step_by(every).flat_map(|row| (0..width).step_by(every).map(move |column| (row, column)));
    Ok(PointCloud::new(pixels.filter_map(|(row, column)| {
        let depth = image.depths[row * width + column];
        let ray = image.camera.ray(T::lit(column as f64), T::lit(row as f64));
        sampling.takes(depth).then(|| Point3::from(ray * depth))
    }).collect()))
}

/// Undoes the bend that a sweep gets while its sensor moves. The velocity is the sensor's own, in
/// its frame, and stays the same during the sweep. The points are then where the sensor would
/// have seen them all at once, at the cloud's time.
pub fn steady<T: Float>(cloud: &PointCloud<T>, velocity: &Twist3<T>) -> Result<PointCloud<T>> {
    cloud.validate()?;
    let mut still = cloud.clone();
    let Some(ages) = still.ages.take() else { return Ok(still) };
    let mut last = None; // a whole ring or column shares one age
    for (index, &age) in ages.iter().enumerate() {
        let now_to_then = match last {
            Some((same, pose)) if same == age => pose,
            _ => Transform3::exp(&(*velocity * -age)),
        };
        last = Some((age, now_to_then));
        still.points[index] = now_to_then.to_parent(still.points[index]);
        if let Some(normals) = &mut still.normals { normals[index] = now_to_then.direction_to_parent(normals[index]) }
    }
    Ok(still)
}

/// Makes a flat scan of a cloud, as a lidar that sees only what stands up from the ground. The
/// ground may rise and fall under a walking robot.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct ToScan<T: Float = f64> {
    pub beams: u32,    // in a full circle
    pub low: T,        // m above the ground nearby: lower things can be stepped over
    pub high: T,       // m above the ground nearby: under higher things there is room to walk
    pub steepest: T,   // m up for each metre along that is still ground
    pub max_range: T,  // m
}

impl<T: Float> Default for ToScan<T> {
    fn default() -> Self {
        Self { beams: 360, low: T::lit(0.15), high: T::lit(0.8), steepest: T::lit(0.5), max_range: T::lit(20.0) }
    }
}

impl<T: Float> ToScan<T> {
    /// `level_to_sensor` is the sensor's pose in a level frame on the ground under the robot, which
    /// is the frame of the scan. Its height comes from the robot, and its tilt from the IMU.
    pub fn scan(&self, cloud: &PointCloud<T>, level_to_sensor: &Transform3<T>) -> Result<LaserScan<T>> {
        check(self.beams > 0, "a scan has at least one beam")?;
        check(self.low > T::zero() && self.high > self.low, "the band begins above the ground and ends above that")?;
        check(self.steepest >= T::zero(), "the steepest slope is not below zero")?;
        let step = T::two_pi() / T::lit(f64::from(self.beams));
        let mut columns: Vec<Vec<(T, T)>> = vec![vec![]; self.beams as usize]; // how far, and how high
        for (index, point) in cloud.points.iter().enumerate() {
            let place = level_to_sensor.to_parent(*point);
            if !place.iter().all(|value| value.is_finite()) { return Err(Error::Point(index)) }
            let far = place.x.hypot(place.y);
            if far > self.max_range { continue }
            // The first beam looks backwards, as in the simulator's lidar.
            let beam = ((place.y.atan2(place.x) + T::pi()) / step).round().to_f64() as usize % columns.len();
            columns[beam].push((far, place.z));
        }
        let ranges = columns.iter_mut().map(|column| self.first_rise(column)).collect();
        let (start_angle, min_range, max_range) = (-T::pi(), T::zero(), self.max_range);
        Ok(LaserScan { start_angle, angle_step: step, min_range, max_range, ranges, sweep: Duration::ZERO })
    }

    /// Walks outwards over the ground until something stands in the way.
    fn first_rise(&self, column: &mut [(T, T)]) -> T {
        column.sort_unstable_by(|a, b| a.partial_cmp(b).unwrap());
        let mut ground = (T::zero(), T::zero());
        for (index, &(far, height)) in column.iter().enumerate() {
            // What stands straight up has a foot at the same place, and noise may put that behind it.
            let beside = |&(other, _): &(T, T)| (other - far).abs() <= self.low;
            let (before, after) = column.split_at(index);
            let foot = before.iter().rev().take_while(|p| beside(p)).chain(after.iter().take_while(|p| beside(p)));
            let up = height - foot.fold(height, |low, point| low.min(point.1));
            if up > self.low {
                if up <= self.high { return far }
                continue;
            }
            let (along, up) = (far - ground.0, height - ground.1);
            if up <= self.low.max(along * self.steepest) {
                // A wall's lowest points are close together, and each is a little higher than the
                // last. The ground stays at the lowest, or it would climb up the wall with them.
                if along > self.low || up < T::zero() { ground = (far, height) }
            } else if up <= self.high.max(along * self.steepest) {
                return far;
            }
        }
        T::INFINITY
    }
}
