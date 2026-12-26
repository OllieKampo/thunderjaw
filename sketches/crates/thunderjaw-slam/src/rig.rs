use crate::error::check;
use crate::travel::Travel;
use crate::Result;
use thunderjaw_cloud::{CloudIndex, Normals, Sampling, ToScan, scan_to_cloud, steady};
use thunderjaw_core::{Float, LaserScan, Measurement, Point2, Point3, PointCloud, Reading, Rotation, Stamped, Transform3, Twist3, Vector3};
use thunderjaw_filters::ComplementaryAttitude;

/// Makes a flat, level look around out of what a lidar saw, whatever way the robot leaned
/// meanwhile and however it moved while the lidar turned.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct Level<T: Float = f64> {
    /// m above the floor. A beam that ends lower than this has hit the floor, or something that a
    /// wheel rolls over.
    pub low: T,
    /// m. A longer beam tells nothing.
    pub reach: T,
    /// m. A beam that hit nothing says that this much is free. Not all that it could have reached,
    /// since black things and glass send nothing back either.
    pub nothing: T,
    pub normals: Normals<T>,
}

impl<T: Float> Default for Level<T> {
    fn default() -> Self {
        Self { low: T::lit(0.05), reach: T::lit(30.0), nothing: T::lit(5.0), normals: Normals { flat: true, ..Normals::default() } }
    }
}

/// What stands around a robot, seen from above, in a level frame under its body.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FlatScan<T: Float = f64> {
    /// Where beams ended, all at height zero, with normals.
    pub walls: PointCloud<T>,
    /// How far beams surely got that hit nothing.
    pub open: Vec<Point2<T>>,
}

impl<T: Float> Level<T> {
    /// `level_to_sensor` is the sensor's pose in the level frame, with its height above the floor
    /// and its tilt. `velocity` is the sensor's own, in its frame, and only counts for a scan that
    /// took time.
    pub fn flatten(&self, scan: &LaserScan<T>, level_to_sensor: &Transform3<T>, velocity: &Twist3<T>) -> Result<FlatScan<T>> {
        check(self.reach > T::zero(), "beams reach further than zero")?;
        let far = scan.max_range.min(self.reach);
        let sampling = Sampling { nearest: scan.min_range, furthest: far, ..Sampling::default() };
        let mut walls = steady(&scan_to_cloud(scan, &sampling)?, velocity)?.to_parent(level_to_sensor);
        walls.points.retain(|point| point.z >= self.low);
        for point in walls.points.iter_mut().chain([&mut walls.seen_from]) { point.z = T::zero() }
        let mut index = CloudIndex::new(walls)?;
        self.normals.add_to(&mut index)?;
        let clear = far.min(self.nothing);
        let nothing = scan.ranges.iter().enumerate().filter(|(_, range)| far.is_finite() && **range > far);
        let open = nothing.filter_map(|(beam, _)| {
            let (sin, cos) = scan.angle(beam).sin_cos();
            let end = level_to_sensor.to_parent(Point3::new(cos * clear, sin * clear, T::zero()));
            (end.z >= self.low).then(|| end.xy())
        });
        Ok(FlatScan { open: open.collect(), walls: index.into_cloud() })
    }
}

/// Where the sensors sit on a robot, and how to make a flat scan of what they say.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct Rig<T: Float = f64> {
    pub lidar: Transform3<T>, // from the body to the lidar
    pub imu: Transform3<T>,   // from the body to the IMU, if there is one
    pub height: T,            // m, of the body's origin above the floor
    pub level: Level<T>,
    /// For a lidar with many rings.
    pub to_scan: ToScan<T>,
    /// Finds out from the IMU which way the robot leans.
    pub attitude: ComplementaryAttitude<T>,
}

impl<T: Float> Default for Rig<T> {
    fn default() -> Self {
        Self {
            lidar: Transform3::identity(), imu: Transform3::identity(), height: T::zero(),
            level: Level::default(), to_scan: ToScan::default(), attitude: ComplementaryAttitude::default(),
        }
    }
}

impl<T: Float> Rig<T> {
    /// Keeps odometry and IMU readings in mind, makes a flat scan of a scan or a cloud, and passes
    /// over everything else. `velocity` is the body's, for a robot without wheels.
    pub(crate) fn hear<M: Measurement<T> + Clone>(&self, travel: &mut Travel<T>, heard: &Stamped<M>, velocity: &Twist3<T>) -> Result<Option<FlatScan<T>>> {
        let (time, frame) = (heard.time, heard.frame);
        let place = |travel: &Travel<T>| {
            let level = Transform3::new(travel.tilt_at(time), Vector3::new(T::zero(), T::zero(), self.height)) * self.lidar;
            let body = travel.twist_at(time).unwrap_or(*velocity);
            let turn = travel.turn_rate_at(time).unwrap_or(body.angular);
            // The scanner's own velocity, in its frame.
            let linear = self.lidar.direction_to_child(body.linear + turn.cross(&self.lidar.translation));
            (level, Twist3 { linear, angular: self.lidar.direction_to_child(turn) })
        };
        match heard.value.clone().into() {
            Reading::Odometry(value) => travel.hear_odometry(&Stamped { time, frame, value }),
            Reading::Imu(value) => travel.hear_imu(&Stamped { time, frame, value }, &self.imu.rotation, &self.attitude)?,
            Reading::Scan(scan) => {
                let (level, velocity) = place(travel);
                return self.level.flatten(&scan, &level, &velocity).map(Some);
            }
            Reading::Cloud(cloud) => {
                let (level, velocity) = place(travel);
                let scan = self.to_scan.scan(&steady(&cloud, &velocity)?, &level)?;
                // What is left of it stands up from the ground, so none of it is too low.
                let raised = Transform3::from_translation(T::zero(), T::zero(), self.level.low + T::one());
                return self.level.flatten(&scan, &raised, &Twist3::zero()).map(Some);
            }
            _ => {}
        }
        Ok(None)
    }
}

/// The same body with its heading taken out, so that only the tilt is left.
pub(crate) fn tilt<T: Float>(rotation: &Rotation<T>) -> Rotation<T> {
    let up = rotation.inverse() * Vector3::z();
    let roll = up.y.atan2(up.z);
    let pitch = (-up.x).atan2(up.y.hypot(up.z));
    Rotation::from_euler_angles(roll, pitch, T::zero())
}
