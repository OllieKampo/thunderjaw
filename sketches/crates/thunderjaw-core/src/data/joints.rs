use crate::{Float, Vector3};
use alloc::vec::Vec;

/// One entry per joint, in the order the robot's model lists them.
#[derive(Clone, Debug, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct JointState<T: Float = f64> {
    pub positions: Vec<T>,
    pub velocities: Vec<T>,
    pub efforts: Vec<T>,
}

#[derive(Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub enum JointCommand<T: Float = f64> {
    Torques(Vec<T>),
    /// Position targets. The gains belong to the actuator, as they do on the real motor.
    Targets { positions: Vec<T>, feed_forward: Option<Vec<T>> },
}

/// Written out for `clone_from`, which keeps the memory. A loop gives an order hundreds of times a second.
impl<T: Float> Clone for JointCommand<T> {
    fn clone(&self) -> Self {
        match self {
            Self::Torques(torques) => Self::Torques(torques.clone()),
            Self::Targets { positions, feed_forward } => Self::Targets { positions: positions.clone(), feed_forward: feed_forward.clone() },
        }
    }

    fn clone_from(&mut self, from: &Self) {
        match (&mut *self, from) {
            (Self::Torques(into), Self::Torques(from)) => into.clone_from(from),
            (Self::Targets { positions, feed_forward }, Self::Targets { positions: places, feed_forward: more }) => {
                positions.clone_from(places);
                feed_forward.clone_from(more);
            }
            _ => *self = from.clone(),
        }
    }
}

/// One entry per foot. Arrives in 0.6.0.
#[derive(Clone, Debug, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct FootContacts<T: Float = f64> {
    pub touching: Vec<bool>,
    pub forces: Vec<Vector3<T>>, // on the foot, in the world frame
}
