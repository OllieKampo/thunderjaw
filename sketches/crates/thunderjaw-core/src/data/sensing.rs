use crate::{Float, Matrix, Point3, Transform3, Vector3};
#[cfg(feature = "alloc")]
use {crate::{Duration, Error, Result}, alloc::vec::Vec};

#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct ImuSample<T: Float = f64> {
    pub angular_velocity: Vector3<T>, // rad/s
    pub acceleration: Vector3<T>,     // m/s², what an accelerometer reads: +9.81 up at rest
}

/// How noisy a gyroscope or an accelerometer is, as a data sheet says it. The simulator makes its
/// readings from this and the filters weigh them by it, so the numbers are typed in once.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", deny_unknown_fields))]
pub struct ImuNoise<T: Float = f64> {
    pub density: T,    // per √Hz, so the noise of one reading grows with the rate
    pub bias_walk: T,  // per √s
    pub start_bias: T, // the spread of the bias at switch-on
}

impl<T: Float> ImuNoise<T> {
    pub fn none() -> Self {
        Self { density: T::zero(), bias_walk: T::zero(), start_bias: T::zero() }
    }

    /// Of a small, cheap gyroscope, in rad/s.
    pub fn small_gyro() -> Self {
        Self { density: T::lit(1e-4), bias_walk: T::lit(2e-5), start_bias: T::lit(5e-3) }
    }

    /// Of a small, cheap accelerometer, in m/s².
    pub fn small_accelerometer() -> Self {
        Self { density: T::lit(2e-3), bias_walk: T::lit(3e-4), start_bias: T::lit(5e-2) }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct PositionFix<T: Float = f64> {
    pub position: Point3<T>,
    pub covariance: Matrix<T, 3, 3>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct Detection<T: Float = f64> {
    pub position: Point3<T>,
    pub covariance: Matrix<T, 3, 3>,
}

impl<T: Float> Detection<T> {
    /// The same detection seen from the parent frame, such as the world for a detector on a robot.
    pub fn to_parent(&self, parent_to_child: &Transform3<T>) -> Self {
        let turn = parent_to_child.rotation.to_rotation_matrix().into_inner();
        Self {
            position: parent_to_child.to_parent(self.position),
            covariance: turn * self.covariance * turn.transpose(),
        }
    }
}

/// Stays the same for as long as a tracker follows one thing, and never comes back.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct TrackId(pub u32);

/// Something that moves, as a tracker gives it and a planner takes it. Always in space: a tracker
/// that works in the plane leaves the height at zero.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct TrackedObject<T: Float = f64> {
    pub id: TrackId,
    pub position: Point3<T>,
    pub velocity: Vector3<T>,
    pub covariance: Matrix<T, 6, 6>, // of the position, then the velocity
}

#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct RangeBearing<T: Float = f64> {
    pub landmark: u32,
    pub range: T,
    pub bearing: T,
    pub range_deviation: T,
    pub bearing_deviation: T,
}

#[cfg(feature = "alloc")]
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct LaserScan<T: Float = f64> {
    pub start_angle: T,
    pub angle_step: T,
    pub min_range: T,
    pub max_range: T,
    /// Infinity where a beam hit nothing, minus infinity where it hit something nearer than
    /// `min_range`, and NaN where the reading is lost.
    pub ranges: Vec<T>,
    /// From the first beam to the last, which is taken at the reading's time. Zero for a scan
    /// taken all at once.
    pub sweep: Duration,
}

#[cfg(feature = "alloc")]
impl<T: Float> LaserScan<T> {
    /// Which way a beam points, from the sensor's x axis.
    pub fn angle(&self, beam: usize) -> T { self.start_angle + self.angle_step * T::lit(beam as f64) }
}

#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct CameraIntrinsics<T: Float = f64> {
    pub width: u32,
    pub height: u32,
    pub focal: [T; 2],  // pixels
    pub centre: [T; 2], // pixels
}

#[cfg(feature = "alloc")]
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct DepthImage<T: Float = f64> {
    pub camera: CameraIntrinsics<T>,
    pub depths: Vec<T>, // row by row, with the same three special values as a scan
}

#[cfg(feature = "alloc")]
#[derive(Clone, Debug, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct PointCloud<T: Float = f64> {
    pub points: Vec<Point3<T>>,
    /// One metre long and facing the sensor, or zero where the points around do not tell.
    pub normals: Option<Vec<Vector3<T>>>,
    pub intensity: Option<Vec<T>>,
    /// How long before the cloud's own time each point was measured, in seconds.
    pub ages: Option<Vec<T>>,
    /// Where the sensor was, in the cloud's frame. The origin, until the cloud changes frames.
    #[cfg_attr(feature = "serde", serde(default = "Point3::origin"))]
    pub seen_from: Point3<T>,
}

#[cfg(feature = "alloc")]
impl<T: Float> PointCloud<T> {
    /// Points and nothing else, seen from the origin.
    pub fn new(points: Vec<Point3<T>>) -> Self { Self { points, ..Self::default() } }
    pub fn len(&self) -> usize { self.points.len() }
    pub fn is_empty(&self) -> bool { self.points.is_empty() }

    /// The same cloud seen from the parent frame, such as the robot for a cloud of its lidar.
    pub fn to_parent(&self, parent_to_child: &Transform3<T>) -> Self {
        // As a matrix, because that is quicker for many points than the rotation itself.
        let turn = parent_to_child.rotation.to_rotation_matrix().into_inner();
        let place = |point: &Point3<T>| Point3::from(turn * point.coords + parent_to_child.translation);
        Self {
            points: self.points.iter().map(place).collect(),
            normals: self.normals.as_ref().map(|all| all.iter().map(|normal| turn * normal).collect()),
            intensity: self.intensity.clone(),
            ages: self.ages.clone(),
            seen_from: place(&self.seen_from),
        }
    }

    /// The points with these numbers, in this order, with all that is known about them.
    pub fn select(&self, points: &[u32]) -> Self {
        fn pick<V: Copy>(from: &[V], points: &[u32]) -> Vec<V> { points.iter().map(|&i| from[i as usize]).collect() }
        Self {
            points: pick(&self.points, points),
            normals: self.normals.as_ref().map(|all| pick(all, points)),
            intensity: self.intensity.as_ref().map(|all| pick(all, points)),
            ages: self.ages.as_ref().map(|all| pick(all, points)),
            seen_from: self.seen_from,
        }
    }

    /// All the others.
    pub fn without(&self, points: &[u32]) -> Self {
        let mut stays = alloc::vec![true; self.len()];
        for &point in points { stays[point as usize] = false }
        let rest: Vec<u32> = (0..self.len() as u32).filter(|&i| stays[i as usize]).collect();
        self.select(&rest)
    }

    /// Adds the points of another cloud in the same frame. What only one of them knows about its
    /// points is lost, and the place it was seen from stays that of the first.
    pub fn append(&mut self, other: &Self) {
        fn join<V: Copy>(own: &mut Option<Vec<V>>, more: &Option<Vec<V>>) {
            match more {
                Some(more) if own.is_some() => own.as_mut().unwrap().extend(more),
                _ => *own = None,
            }
        }
        if self.is_empty() { return *self = other.clone() }
        self.points.extend(&other.points);
        join(&mut self.normals, &other.normals);
        join(&mut self.intensity, &other.intensity);
        join(&mut self.ages, &other.ages);
    }

    /// The fields are public, so a function that needs matching lengths checks first.
    pub fn validate(&self) -> Result<()> {
        let expected = self.points.len();
        let numbers = [&self.intensity, &self.ages].map(|list| list.as_ref().map(Vec::len));
        let lengths = [self.normals.as_ref().map(Vec::len), numbers[0], numbers[1]];
        match lengths.into_iter().flatten().find(|&found| found != expected) {
            Some(found) => Err(Error::LengthMismatch { expected, found }),
            None => Ok(()),
        }
    }
}

impl<T: Float> CameraIntrinsics<T> {
    /// A camera that sees `angle` radians from its left edge to its right one.
    pub fn from_width(width: u32, height: u32, angle: T) -> Self {
        let half = |pixels: u32| T::lit(f64::from(pixels) * 0.5);
        let focal = half(width) / (angle * T::lit(0.5)).tan();
        // Whole numbers are the middles of pixels, so the middle of the picture is half a pixel
        // less than half its width.
        let centre = [width, height].map(|pixels| half(pixels) - T::lit(0.5));
        Self { width, height, focal: [focal; 2], centre }
    }

    /// The way a pixel looks, for one metre of depth. The camera looks along x, with y to the
    /// left and z up, like every other frame in Thunderjaw.
    pub fn ray(&self, column: T, row: T) -> Vector3<T> {
        let left = (self.centre[0] - column) / self.focal[0];
        let up = (self.centre[1] - row) / self.focal[1];
        Vector3::new(T::one(), left, up)
    }
}
