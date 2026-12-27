//! A robot's joints: how they are, and what they are asked to do.

use super::cast_all;
#[cfg(feature = "serde")]
use super::stored;
use crate::error::{finite, one_for_each};
use crate::{Float, Result};
use alloc::vec::Vec;

/// How a robot's joints are at one moment, in the order in which its model
/// lists them.
///
/// The units are those of the joint: rad, rad/s and N·m for one that turns,
/// and m, m/s and N for one that slides.
#[derive(Clone, Debug, Default, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(bound = "", try_from = "stored::JointState<T>")
)]
pub struct JointState<T: Float = f64> {
    /// How far each joint is from its zero. One that turns may have gone
    /// round more than once, so it is not wrapped.
    pub positions: Vec<T>,
    /// How fast each joint moves. Empty if that was not measured.
    pub velocities: Vec<T>,
    /// The torque or the force that each motor puts out. Empty if that was
    /// not measured.
    pub efforts: Vec<T>,
}

impl<T: Float> JointState<T> {
    /// The same joints in another number type.
    pub fn cast<U: Float>(&self) -> JointState<U> {
        JointState {
            positions: cast_all(&self.positions),
            velocities: cast_all(&self.velocities),
            efforts: cast_all(&self.efforts),
        }
    }

    /// Refuses a number that is not finite, and velocities or efforts that
    /// are there but are not one for each joint.
    pub fn validate(&self) -> Result<()> {
        finite("positions", &self.positions)?;
        for (part, numbers) in [("velocities", &self.velocities), ("efforts", &self.efforts)] {
            if !numbers.is_empty() {
                one_for_each("joint", self.positions.len(), part, numbers.len())?;
                finite(part, numbers)?;
            }
        }
        Ok(())
    }
}

/// What a robot's joints are asked to do, in the order in which its model
/// lists them.
///
/// It can be matched without a last arm for the rest, so that a driver that
/// does not know a new kind of command does not compile, and cannot pass over
/// it.
///
/// ```
/// use thunderjaw_core::JointCommand;
///
/// let bend_the_knee = JointCommand::Targets { positions: vec![0.0, 0.8], feed_forward: None };
/// match &bend_the_knee {
///     JointCommand::Torques(torques) => assert_eq!(torques.len(), 2),
///     JointCommand::Targets { positions, .. } => assert_eq!(positions[1], 0.8),
/// }
/// ```
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(
        bound = "",
        rename_all = "snake_case",
        try_from = "stored::JointCommand<T>"
    )
)]
pub enum JointCommand<T: Float = f64> {
    /// The torque of each joint in N·m, or its force in N if it slides.
    Torques(Vec<T>),
    /// Where each joint should go. The motor's own controller takes it there,
    /// and how stiff that is belongs to the motor and not to the command.
    Targets {
        /// The position of each joint, in rad, or in m if it slides.
        positions: Vec<T>,
        /// What to add to the torque or the force that the controller works
        /// out, such as what holds the robot up against gravity.
        feed_forward: Option<Vec<T>>,
    },
}

impl<T: Float> JointCommand<T> {
    /// The same command in another number type.
    pub fn cast<U: Float>(&self) -> JointCommand<U> {
        match self {
            Self::Torques(torques) => JointCommand::Torques(cast_all(torques)),
            Self::Targets {
                positions,
                feed_forward,
            } => JointCommand::Targets {
                positions: cast_all(positions),
                feed_forward: feed_forward.as_deref().map(cast_all),
            },
        }
    }

    /// Refuses a number that is not finite, and a feed forward that is not
    /// one for each joint. How many joints the robot has, the command cannot
    /// know.
    pub fn validate(&self) -> Result<()> {
        match self {
            Self::Torques(torques) => finite("torques", torques),
            Self::Targets {
                positions,
                feed_forward,
            } => {
                finite("positions", positions)?;
                let Some(more) = feed_forward else {
                    return Ok(());
                };
                one_for_each("joint", positions.len(), "feed_forward", more.len())?;
                finite("feed_forward", more)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Error;
    use alloc::vec;

    /// Where a number is that is not finite.
    fn place(checked: Result<()>) -> (&'static str, usize) {
        match checked {
            Err(Error::NotFinite { part, place, .. }) => (part, place),
            other => panic!("{other:?}"),
        }
    }

    fn mismatch(part: &'static str, found: usize) -> Result<()> {
        Err(Error::LengthMismatch {
            part,
            found,
            expected: 2,
            each: "joint",
        })
    }

    #[test]
    fn a_joint_state_may_leave_out_what_was_not_measured() {
        fn check<T: Float>() {
            let l = T::lit;
            let good = JointState {
                // More than once around.
                positions: vec![l(0.5), l(-7.0)],
                velocities: vec![l(0.0), l(3.0)],
                efforts: vec![l(-20.0), l(1.0)],
            };
            assert_eq!(good.validate(), Ok(()));
            assert_eq!(JointState::<T>::default().validate(), Ok(()));
            let mut bare = good.clone();
            bare.velocities.clear();
            bare.efforts.clear();
            assert_eq!(bare.validate(), Ok(()));

            let [mut a, mut b, mut c, mut d, mut e] = [(); 5].map(|()| good.clone());
            a.velocities.pop();
            assert_eq!(a.validate(), mismatch("velocities", 1));
            b.efforts.push(l(0.0));
            assert_eq!(b.validate(), mismatch("efforts", 3));
            c.positions[1] = l(f64::NAN);
            assert_eq!(place(c.validate()), ("positions", 2));
            d.velocities[0] = T::INFINITY;
            assert_eq!(place(d.validate()), ("velocities", 1));
            e.efforts[1] = -T::INFINITY;
            assert_eq!(place(e.validate()), ("efforts", 2));
            // Nothing can move where there is no joint.
            bare.positions.clear();
            bare.efforts.push(l(1.0));
            assert!(bare.validate().is_err());
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn a_joint_command_is_finite_and_has_one_for_each_joint() {
        fn check<T: Float>() {
            let list = |numbers: &[f64]| numbers.iter().map(|&number| T::lit(number)).collect();
            let targets = |positions: &[f64], more: Option<&[f64]>| JointCommand::<T>::Targets {
                positions: list(positions),
                feed_forward: more.map(list),
            };
            let torques = |numbers| JointCommand::<T>::Torques(list(numbers));
            assert_eq!(torques(&[1.0, -20.0]).validate(), Ok(()));
            assert_eq!(targets(&[0.5, 1.0], None).validate(), Ok(()));
            assert_eq!(targets(&[0.5, 1.0], Some(&[0.0, 2.0])).validate(), Ok(()));

            let nan = f64::NAN;
            assert_eq!(place(torques(&[1.0, nan]).validate()), ("torques", 2));
            let bad = targets(&[nan, 1.0], None);
            assert_eq!(place(bad.validate()), ("positions", 1));
            let bad = targets(&[0.5, 1.0], Some(&[0.0, nan]));
            assert_eq!(place(bad.validate()), ("feed_forward", 2));
            let bad = targets(&[0.5, 1.0], Some(&[]));
            assert_eq!(bad.validate(), mismatch("feed_forward", 0));
        }
        check::<f32>();
        check::<f64>();
    }
}
