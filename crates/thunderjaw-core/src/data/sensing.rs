//! What a robot's sensors see, and what is made of it.

#[cfg(feature = "alloc")]
mod cloud;
mod ranges;

#[cfg(feature = "alloc")]
pub use cloud::PointCloud;
pub use ranges::CameraIntrinsics;
#[cfg(feature = "alloc")]
pub use ranges::{DepthImage, LaserScan};

use super::cast;
#[cfg(feature = "serde")]
use super::stored;
use crate::error::{finite, zero_or_more};
use crate::noise::is_covariance;
use crate::{Float, Matrix, Point3, Result, Transform3, Vector3};

/// One reading of an inertial measurement unit: how fast it turns, and what
/// pushes it. Both are along the sensor's own axes.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(bound = "", try_from = "stored::ImuSample<T>")
)]
pub struct ImuSample<T: Float = f64> {
    /// How fast it turns about each axis, in rad/s.
    pub angular_velocity: Vector3<T>,
    /// What an accelerometer feels, in m/s²: every push but that of gravity.
    /// One that lies still reads [`GRAVITY`](crate::GRAVITY) upwards, for
    /// the floor pushes it up, and one that falls reads zero.
    pub acceleration: Vector3<T>,
}

impl<T: Float> ImuSample<T> {
    /// The same reading in another number type.
    pub fn cast<U: Float>(&self) -> ImuSample<U> {
        ImuSample {
            angular_velocity: self.angular_velocity.map(cast),
            acceleration: self.acceleration.map(cast),
        }
    }

    /// Refuses a number that is not finite.
    pub fn validate(&self) -> Result<()> {
        finite("angular_velocity", self.angular_velocity.as_slice())?;
        finite("acceleration", self.acceleration.as_slice())
    }
}

/// How noisy a gyroscope or an accelerometer is, on each axis alike.
///
/// A simulator makes its readings from this and a filter weighs them by it,
/// so the numbers are written down once. The unit below is rad/s for a
/// gyroscope and m/s² for an accelerometer.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(bound = "", try_from = "stored::ImuNoise<T>")
)]
pub struct ImuNoise<T: Float = f64> {
    /// The noise that is new in each reading, in the unit per √Hz. Its
    /// deviation is this times the square root of the rate.
    pub density: T,
    /// How fast the bias wanders, in the unit per √s. After some seconds the
    /// deviation of the way it went is this times their square root.
    pub bias_walk: T,
    /// The deviation of the bias when the sensor is switched on, in the unit.
    pub start_bias: T,
}

impl<T: Float> ImuNoise<T> {
    /// The same noise in another number type.
    pub fn cast<U: Float>(&self) -> ImuNoise<U> {
        ImuNoise {
            density: cast(self.density),
            bias_walk: cast(self.bias_walk),
            start_bias: cast(self.start_bias),
        }
    }

    /// Refuses a number that is not finite or is below zero.
    pub fn validate(&self) -> Result<()> {
        zero_or_more("density", &[self.density])?;
        zero_or_more("bias_walk", &[self.bias_walk])?;
        zero_or_more("start_bias", &[self.start_bias])
    }
}

/// Where a GPS receiver, or anything else that knows, says it is.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(bound = "", try_from = "stored::PositionFix<T>")
)]
pub struct PositionFix<T: Float = f64> {
    /// The place of the sensor, most often in the world, in metres.
    pub position: Point3<T>,
    /// How sure that is, along the axes of the same frame, in m².
    pub covariance: Matrix<T, 3, 3>,
}

impl<T: Float> PositionFix<T> {
    /// The same fix in another number type.
    pub fn cast<U: Float>(&self) -> PositionFix<U> {
        PositionFix {
            position: self.position.map(cast),
            covariance: self.covariance.map(cast),
        }
    }

    /// Refuses a number that is not finite, and a matrix that is no
    /// covariance.
    pub fn validate(&self) -> Result<()> {
        finite("position", self.position.coords.as_slice())?;
        is_covariance("covariance", &self.covariance)
    }
}

/// Something that a sensor saw, and where. It does not say what it is, or
/// whether it was seen before: a tracker finds that out.
///
/// ```
/// use std::f64::consts::FRAC_PI_2;
/// use thunderjaw_core::{Detection, Matrix, Point3, Rotation, Transform3, Vector3};
///
/// // A sensor sees something 4 m ahead. It is sure to 0.1 m across the way
/// // it looks, and to 0.2 m along it.
/// let seen = Detection {
///     position: Point3::new(4.0, 0.0, 0.0),
///     covariance: Matrix::from_diagonal(&Vector3::new(0.04, 0.01, 0.01)),
/// };
/// // The sensor stands 2 m along x and looks to the left, which is along y.
/// let left = Rotation::from_euler_angles(0.0, 0.0, FRAC_PI_2);
/// let world_to_sensor = Transform3::new(left, Vector3::new(2.0, 0.0, 0.0));
/// let in_the_world = seen.to_parent(&world_to_sensor);
/// assert!((in_the_world.position - Point3::new(2.0, 4.0, 0.0)).norm() < 1e-12);
/// assert!((in_the_world.covariance[(1, 1)] - 0.04).abs() < 1e-12);
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(bound = "", try_from = "stored::Detection<T>")
)]
pub struct Detection<T: Float = f64> {
    /// The place of what was seen, in metres.
    pub position: Point3<T>,
    /// How sure that is, along the axes of the same frame, in m².
    pub covariance: Matrix<T, 3, 3>,
}

impl<T: Float> Detection<T> {
    /// A detection given in the child frame, as the parent frame has it.
    ///
    /// It takes the pose as certain. What a robot does not know about its own
    /// place comes on top.
    pub fn to_parent(&self, parent_to_child: &Transform3<T>) -> Self {
        let turn = parent_to_child.rotation.to_rotation_matrix();
        let turn = turn.matrix();
        Self {
            position: parent_to_child.to_parent(self.position),
            covariance: turn * self.covariance * turn.transpose(),
        }
    }

    /// The same detection in another number type.
    pub fn cast<U: Float>(&self) -> Detection<U> {
        Detection {
            position: self.position.map(cast),
            covariance: self.covariance.map(cast),
        }
    }

    /// Refuses a number that is not finite, and a matrix that is no
    /// covariance.
    pub fn validate(&self) -> Result<()> {
        finite("position", self.position.coords.as_slice())?;
        is_covariance("covariance", &self.covariance)
    }
}

/// The number of one thing that a tracker follows. It stays the same for as
/// long as the tracker follows it, and is never given to another.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct TrackId(pub u32);

/// Something that moves, as a tracker follows it and a planner keeps clear
/// of it.
///
/// It is always in space. A tracker that works in the plane leaves the
/// height at zero.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(bound = "", try_from = "stored::TrackedObject<T>")
)]
pub struct TrackedObject<T: Float = f64> {
    /// Which one it is.
    pub id: TrackId,
    /// Where it is, in metres.
    pub position: Point3<T>,
    /// How fast it goes, along the axes of the same frame, in m/s.
    pub velocity: Vector3<T>,
    /// How sure both are: the three numbers of the position first, then the
    /// three of the velocity.
    pub covariance: Matrix<T, 6, 6>,
}

impl<T: Float> TrackedObject<T> {
    /// The same object in another number type.
    pub fn cast<U: Float>(&self) -> TrackedObject<U> {
        TrackedObject {
            id: self.id,
            position: self.position.map(cast),
            velocity: self.velocity.map(cast),
            covariance: self.covariance.map(cast),
        }
    }

    /// Refuses a number that is not finite, and a matrix that is no
    /// covariance.
    pub fn validate(&self) -> Result<()> {
        finite("position", self.position.coords.as_slice())?;
        finite("velocity", self.velocity.as_slice())?;
        is_covariance("covariance", &self.covariance)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Error, Rotation};

    /// Where a number is that is not finite.
    fn place(checked: Result<()>) -> (&'static str, usize) {
        match checked {
            Err(Error::NotFinite { part, place, .. }) => (part, place),
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn an_imu_gives_finite_numbers_and_has_no_noise_below_zero() {
        fn check<T: Float>() {
            let l = T::lit;
            let good = ImuSample {
                angular_velocity: Vector3::new(l(0.1), l(-0.2), l(3.0)),
                acceleration: Vector3::new(l(0.0), l(-0.5), l(crate::GRAVITY)),
            };
            assert_eq!(good.validate(), Ok(()));
            let mut bad = good;
            bad.angular_velocity.z = T::INFINITY;
            assert_eq!(place(bad.validate()), ("angular_velocity", 3));
            let mut bad = good;
            bad.acceleration.y = l(f64::NAN);
            assert_eq!(place(bad.validate()), ("acceleration", 2));

            let noise = |[density, bias_walk, start_bias]: [f64; 3]| ImuNoise {
                density: l(density),
                bias_walk: l(bias_walk),
                start_bias: l(start_bias),
            };
            assert_eq!(noise([0.0; 3]).validate(), Ok(()));
            assert_eq!(noise([1e-4, 2e-5, 5e-3]).validate(), Ok(()));
            for (i, name) in ["density", "bias_walk", "start_bias"].iter().enumerate() {
                let mut numbers = [1e-4; 3];
                numbers[i] = -0.5;
                let wanted = Error::OutOfRange {
                    part: name,
                    place: 1,
                    value: -0.5,
                    valid: "zero or more",
                };
                assert_eq!(noise(numbers).validate(), Err(wanted));
                numbers[i] = f64::INFINITY;
                assert_eq!(place(noise(numbers).validate()), (*name, 1));
            }
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn a_place_is_finite_and_has_a_covariance() {
        fn check<T: Float>() {
            let l = T::lit;
            let position = Point3::new(l(1.0), l(2.0), l(-3.0));
            let covariance = Matrix::<T, 3, 3>::identity();
            let fix = PositionFix {
                position,
                covariance,
            };
            let seen = Detection {
                position,
                covariance,
            };
            let object = TrackedObject {
                id: TrackId(7),
                position,
                velocity: Vector3::zeros(),
                covariance: Matrix::<T, 6, 6>::identity(),
            };
            assert_eq!(fix.validate(), Ok(()));
            assert_eq!(seen.validate(), Ok(()));
            assert_eq!(object.validate(), Ok(()));

            let nan = l(f64::NAN);
            let (mut a, mut b, mut c, mut d) = (fix, seen, object, object);
            a.position.x = nan;
            b.position.y = nan;
            c.position.z = nan;
            d.velocity.y = nan;
            assert_eq!(place(a.validate()), ("position", 1));
            assert_eq!(place(b.validate()), ("position", 2));
            assert_eq!(place(c.validate()), ("position", 3));
            assert_eq!(place(d.validate()), ("velocity", 2));

            // Not symmetric.
            let (mut a, mut b, mut c) = (fix, seen, object);
            a.covariance[(0, 1)] = l(0.5);
            b.covariance[(0, 1)] = l(0.5);
            c.covariance[(4, 5)] = l(0.5);
            let wanted = |row, column, value| Err(Error::NotACovariance { row, column, value });
            assert_eq!(a.validate(), wanted(1, 2, 0.5));
            assert_eq!(b.validate(), wanted(1, 2, 0.5));
            assert_eq!(c.validate(), wanted(5, 6, 0.5));
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn a_detection_turns_with_its_frame() {
        fn check<T: Float>() {
            let l = T::lit;
            let near = |found: T, wanted: T| {
                let off = (found - wanted).abs();
                assert!(
                    off <= l(16.0) * T::default_epsilon(),
                    "{found}, not {wanted}"
                );
            };
            // 1.5 m ahead and a little up, surest across the way it looks, and
            // with what is too far ahead also too high.
            let mut covariance = Matrix::<T, 3, 3>::zeros();
            covariance[(0, 0)] = l(0.09);
            covariance[(1, 1)] = l(0.0004);
            covariance[(2, 2)] = l(0.01);
            covariance[(0, 2)] = l(0.02);
            covariance[(2, 0)] = l(0.02);
            let position = Point3::new(l(1.5), l(0.0), l(0.2));
            let seen = Detection {
                position,
                covariance,
            };
            for (roll, pitch, yaw) in [(0.0, 0.0, 0.5), (0.3, -0.4, 2.0), (-1.0, 1.2, -3.0)] {
                let turn = Rotation::from_euler_angles(l(roll), l(pitch), l(yaw));
                let pose = Transform3::new(turn, Vector3::new(l(0.5), l(-1.0), l(0.3)));
                let there = seen.to_parent(&pose);
                assert_eq!(there.validate(), Ok(()));
                assert_eq!(there.position, pose.to_parent(position));
                // How sure it is along a way, and how two ways go together,
                // is the same for one and the same way in both frames.
                for a in [
                    Vector3::x(),
                    Vector3::y(),
                    Vector3::new(l(0.6), l(0.0), l(-0.8)),
                ] {
                    for b in [a, Vector3::z()] {
                        let [turned_a, turned_b] = [a, b].map(|way| pose.direction_to_parent(way));
                        let found = turned_a.dot(&(there.covariance * turned_b));
                        near(found, a.dot(&(covariance * b)));
                    }
                }
            }
        }
        check::<f32>();
        check::<f64>();
    }
}
