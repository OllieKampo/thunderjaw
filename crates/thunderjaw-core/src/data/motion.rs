//! How a robot moves, and how it is asked to.

use super::cast;
#[cfg(feature = "alloc")]
use super::cast_all;
#[cfg(feature = "serde")]
use super::stored;
use crate::error::finite;
#[cfg(feature = "alloc")]
use crate::error::{all_finite, one_for_each};
use crate::noise::is_covariance;
use crate::{Float, Matrix, Result, Transform3, Twist3};
#[cfg(feature = "alloc")]
use alloc::vec::Vec;

/// Where a robot thinks it is from its own motion alone, and how it moves
/// now.
///
/// It comes from wheels or legs, or from matching one scan with the next.
/// Each error stays in the pose for good, so the pose drifts without bound
/// and has no covariance here. A filter goes by the twist.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(bound = "", try_from = "stored::Odometry<T>")
)]
pub struct Odometry<T: Float = f64> {
    /// The robot's pose in the frame where it started.
    pub pose: Transform3<T>,
    /// Its velocity along and about its own axes, in m/s and rad/s.
    pub twist: Twist3<T>,
    /// How sure the twist is, in the order of [`Twist3::to_vector`]. A robot
    /// that cannot move some way has no variance there.
    pub twist_covariance: Matrix<T, 6, 6>,
}

impl<T: Float> Odometry<T> {
    /// The same odometry in another number type.
    pub fn cast<U: Float>(&self) -> Odometry<U> {
        Odometry {
            pose: self.pose.cast(),
            twist: self.twist.cast(),
            twist_covariance: self.twist_covariance.map(cast),
        }
    }

    /// Refuses a number that is not finite, and a matrix that is no
    /// covariance.
    pub fn validate(&self) -> Result<()> {
        self.pose.check_finite()?;
        self.twist.check_finite()?;
        is_covariance("twist_covariance", &self.twist_covariance)
    }
}

/// How fast a robot's body is asked to go, along axes that turn with the
/// robot and stay level when it tilts.
///
/// It holds until the next one comes. The default is to stand still:
///
/// ```
/// use thunderjaw_core::VelocityCommand;
///
/// // Ahead at half a metre a second, and gently to the left.
/// let command = VelocityCommand { forward: 0.5, turn: 0.2, ..Default::default() };
/// assert_eq!(command.sideways, 0.0);
/// assert!(command.validate().is_ok());
/// ```
///
/// What the robot can do is not checked here, for that belongs to the robot.
/// One that is asked for more speed than it has shrinks all the speeds by
/// the same share, and so keeps to the curve.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(bound = "", try_from = "stored::VelocityCommand<T>")
)]
pub struct VelocityCommand<T: Float = f64> {
    /// The way the robot faces, in m/s.
    pub forward: T,
    /// To its left, in m/s.
    pub sideways: T,
    /// Up, in m/s. Zero for a robot on the ground.
    pub up: T,
    /// The turn, in rad/s, positive anticlockwise seen from above.
    pub turn: T,
}

impl<T: Float> VelocityCommand<T> {
    /// The same command in another number type.
    pub fn cast<U: Float>(&self) -> VelocityCommand<U> {
        VelocityCommand {
            forward: cast(self.forward),
            sideways: cast(self.sideways),
            up: cast(self.up),
            turn: cast(self.turn),
        }
    }

    /// Refuses a speed that is not finite.
    pub fn validate(&self) -> Result<()> {
        finite("forward", &[self.forward])?;
        finite("sideways", &[self.sideways])?;
        finite("up", &[self.up])?;
        finite("turn", &[self.turn])
    }
}

/// A way to go: poses in order, and how fast to pass each of them.
///
/// ```
/// use thunderjaw_core::{Path, Transform3};
///
/// let ahead = |x| Transform3::from_translation(x, 0.0, 0.0);
/// let mut path = Path { poses: vec![ahead(0.0), ahead(2.0)], speeds: None };
/// assert!(path.validate().is_ok());
///
/// path.speeds = Some(vec![0.5]);
/// assert_eq!(
///     path.validate().unwrap_err().to_string(),
///     "`speeds` holds 1 and must hold 2, one for each pose"
/// );
/// ```
#[cfg(feature = "alloc")]
#[derive(Clone, Debug, Default, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(bound = "", try_from = "stored::Path<T>")
)]
pub struct Path<T: Float = f64> {
    /// Where to go, each pose facing along the path.
    pub poses: Vec<Transform3<T>>,
    /// The speed along the path at each pose, in m/s, once it has been worked
    /// out.
    pub speeds: Option<Vec<T>>,
}

#[cfg(feature = "alloc")]
impl<T: Float> Path<T> {
    /// The same path in another number type.
    pub fn cast<U: Float>(&self) -> Path<U> {
        Path {
            poses: self.poses.iter().map(Transform3::cast).collect(),
            speeds: self.speeds.as_deref().map(cast_all),
        }
    }

    /// Refuses a number that is not finite, and speeds that are not one for
    /// each pose.
    pub fn validate(&self) -> Result<()> {
        let rotations = self.poses.iter().map(|pose| &pose.rotation.coords);
        all_finite("poses", rotations.map(|numbers| numbers.as_slice()))?;
        let places = self.poses.iter().map(|pose| &pose.translation);
        all_finite("poses", places.map(|numbers| numbers.as_slice()))?;
        let Some(speeds) = &self.speeds else {
            return Ok(());
        };
        one_for_each("pose", self.poses.len(), "speeds", speeds.len())?;
        finite("speeds", speeds)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Error, Rotation, Vector3};

    fn odometry<T: Float>() -> Odometry<T> {
        let l = T::lit;
        let turn = Rotation::from_euler_angles(l(0.1), l(-0.2), l(0.3));
        let part = Matrix::<T, 6, 1>::new(l(0.2), l(0.0), l(0.0), l(0.0), l(0.0), l(0.1));
        Odometry {
            pose: Transform3::new(turn, Vector3::new(l(0.1), l(2.0), l(-0.3))),
            twist: Twist3::planar(l(0.7), l(0.0), l(-0.1)),
            // Wheels: it goes ahead and turns, and nothing else.
            twist_covariance: part * part.transpose(),
        }
    }

    #[test]
    fn what_is_wrong_with_odometry_is_said() {
        fn check<T: Float>() {
            let good = odometry::<T>();
            assert_eq!(good.validate(), Ok(()));
            let refused = |change: &dyn Fn(&mut Odometry<T>)| {
                let mut bad = good;
                change(&mut bad);
                bad.validate().expect_err("it is not valid")
            };
            let place = |error| match error {
                Error::NotFinite { part, place, value } => {
                    assert!(!value.is_finite());
                    (part, place)
                }
                other => panic!("{other:?}"),
            };
            let nan = T::zero() / T::zero();
            let found = refused(&|bad| bad.pose.translation.y = nan);
            assert_eq!(place(found), ("translation", 2));
            let found = refused(&|bad| bad.twist.linear.z = T::INFINITY);
            assert_eq!(place(found), ("linear", 3));
            let found = refused(&|bad| bad.twist.angular.x = -T::INFINITY);
            assert_eq!(place(found), ("angular", 1));
            let found = refused(&|bad| bad.twist_covariance[(1, 0)] = nan);
            assert_eq!(place(found), ("twist_covariance", 2));
            let found = refused(&|bad| bad.twist_covariance[(1, 1)] = T::lit(-0.01));
            let (row, column) = (2, 2);
            let value = T::lit(-0.01).to_f64();
            assert_eq!(found, Error::NotACovariance { row, column, value });
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn a_command_that_is_not_finite_is_refused() {
        fn check<T: Float>() {
            assert_eq!(VelocityCommand::<T>::default().validate(), Ok(()));
            // Backwards, to the right and down are as good as any.
            let l = T::lit;
            let [forward, sideways, up, turn] = [-1.0, -0.5, -0.1, -9.0].map(l);
            let good = VelocityCommand {
                forward,
                sideways,
                up,
                turn,
            };
            assert_eq!(good.validate(), Ok(()));
            for bad in [T::INFINITY, -T::INFINITY, T::zero() / T::zero()] {
                let [mut a, mut b, mut c, mut d] = [good; 4];
                a.forward = bad;
                b.sideways = bad;
                c.up = bad;
                d.turn = bad;
                for (command, name) in [(a, "forward"), (b, "sideways"), (c, "up"), (d, "turn")] {
                    match command.validate() {
                        Err(Error::NotFinite { part, place: 1, .. }) => assert_eq!(part, name),
                        other => panic!("{name}: {other:?}"),
                    }
                }
            }
        }
        check::<f32>();
        check::<f64>();
    }

    #[cfg(feature = "alloc")]
    #[test]
    fn a_path_has_a_speed_for_each_pose_or_none_at_all() {
        fn check<T: Float>() {
            let l = T::lit;
            let pose = odometry::<T>().pose;
            let path = |speeds| Path {
                poses: alloc::vec![pose; 3],
                speeds,
            };
            let speeds = |list: &[f64]| Some(list.iter().map(|&speed| l(speed)).collect());
            assert_eq!(Path::<T>::default().validate(), Ok(()));
            assert_eq!(path(None).validate(), Ok(()));
            assert_eq!(path(speeds(&[0.5, 1.0, 0.0])).validate(), Ok(()));
            for list in [&[][..], &[1.0; 2], &[1.0; 4]] {
                let wanted = Error::LengthMismatch {
                    part: "speeds",
                    found: list.len(),
                    expected: 3,
                    each: "pose",
                };
                assert_eq!(path(speeds(list)).validate(), Err(wanted));
            }
            let place = |path: Path<T>| match path.validate() {
                Err(Error::NotFinite { part, place, .. }) => (part, place),
                other => panic!("{other:?}"),
            };
            let bad = path(speeds(&[1.0, f64::NAN, 1.0]));
            assert_eq!(place(bad), ("speeds", 2));
            let mut bad = path(None);
            bad.poses[2].translation.x = T::INFINITY;
            assert_eq!(place(bad), ("poses", 3));
            let mut bad = path(None);
            let turn = nalgebra::Quaternion::new(l(1.0), l(f64::NAN), l(0.0), l(0.0));
            bad.poses[1].rotation = Rotation::new_unchecked(turn);
            assert_eq!(place(bad), ("poses", 2));
        }
        check::<f32>();
        check::<f64>();
    }
}
