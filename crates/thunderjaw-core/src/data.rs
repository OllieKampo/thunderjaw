//! The plain data that the crates hand each other: how a robot moves, what
//! its sensors see, its joints, and what it is told to do.
//!
//! The fields are public, so a value that a program made itself has not been
//! checked. Each type has a `validate` that says what is wrong with one, and
//! a stored value goes through it as it is read.

mod command;
#[cfg(feature = "alloc")]
mod joints;
mod motion;
#[cfg(feature = "alloc")]
mod reading;
mod sensing;
#[cfg(feature = "serde")]
mod stored;

pub use command::{Action, ClockCommand, Command, RobotId};
#[cfg(feature = "alloc")]
pub use joints::{JointCommand, JointState};
#[cfg(feature = "alloc")]
pub use motion::Path;
pub use motion::{Odometry, VelocityCommand};
#[cfg(feature = "alloc")]
pub use reading::{Measurement, Reading};
pub use sensing::CameraIntrinsics;
#[cfg(feature = "alloc")]
pub use sensing::{DepthImage, LaserScan, PointCloud};
pub use sensing::{Detection, ImuNoise, ImuSample, PositionFix, TrackId, TrackedObject};

use crate::Float;
#[cfg(feature = "alloc")]
use alloc::vec::Vec;

/// A number in the other type. One that an `f32` cannot hold is infinite.
pub(crate) fn cast<T: Float, U: Float>(value: T) -> U {
    U::lit(value.to_f64())
}

/// A list of numbers in the other type.
#[cfg(feature = "alloc")]
fn cast_all<T: Float, U: Float>(values: &[T]) -> Vec<U> {
    values.iter().copied().map(cast).collect()
}
