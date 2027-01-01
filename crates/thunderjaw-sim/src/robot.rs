//! What every robot has, and where it truly is.

mod kinematic;

#[cfg(doc)]
use crate::Error;
use crate::{Result, Touch, World};
pub use kinematic::{Ackermann, DiffDrive, Drive, Kinematic, Limits, Omni};
use serde::{Deserialize, Serialize};
use thunderjaw_core::{Action, Duration, Float, Solid, Transform3, Twist3, Vector3};

/// Anything that takes orders and moves through a world.
///
/// Most robots on wheels are a [`Kinematic`], and need a [`Drive`] and not
/// this. An error that this crate does not know goes through
/// [`Error::outside`].
pub trait Robot<T: Float = f64>: Send {
    /// Where it is and how it moves, after the last step.
    fn state(&self) -> &BodyState<T>;

    /// What it runs into things with, placed in its own frame.
    fn body(&self) -> &[Solid<T>];

    /// What it remembers from one step to the next beside its state and its
    /// order, such as where a car's wheels point. The fingerprint of a
    /// simulation counts these numbers, so give all that decide how it goes
    /// on.
    fn remembered(&self) -> &[T] {
        &[]
    }

    /// Refuses an order that makes no sense or that this robot has no way to
    /// carry out. So it is refused as it is given, and not a step later.
    fn check(&self, action: &Action<T>) -> Result<()>;

    /// Takes an order, which holds until the next one. One that
    /// [`check`](Self::check) refuses is refused here too, and the one before
    /// then holds on.
    fn command(&mut self, action: &Action<T>) -> Result<()>;

    /// Moves by one step, and adds what it ran into to `touches`.
    fn advance(&mut self, world: &World, step: Duration, touches: &mut Vec<Touch<T>>)
    -> Result<()>;
}

/// Where a robot truly is and how it truly moves.
///
/// Its sensors go by this. What steers it may not, for a real robot does not
/// know it.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", deny_unknown_fields)]
pub struct BodyState<T: Float = f64> {
    /// The pose of its frame in the world.
    pub pose: Transform3<T>,
    /// Its velocity over the last step, along and about its own axes, in m/s
    /// and rad/s.
    pub twist: Twist3<T>,
    /// How its velocity changed in the last step, along the world's axes, in
    /// m/s². Gravity has no part in it.
    pub acceleration: Vector3<T>,
}

impl<T: Float> BodyState<T> {
    /// Standing still at this pose.
    pub fn at_rest(pose: Transform3<T>) -> Self {
        Self {
            pose,
            twist: Twist3::zero(),
            acceleration: Vector3::zeros(),
        }
    }

    /// Its velocity along the world's axes, in m/s.
    pub fn velocity(&self) -> Vector3<T> {
        self.pose.direction_to_parent(self.twist.linear)
    }

    /// The state after a step of so many seconds that ended at this pose,
    /// with this velocity.
    fn after(&self, pose: Transform3<T>, twist: Twist3<T>, seconds: T) -> Self {
        let velocity = pose.direction_to_parent(twist.linear);
        Self {
            pose,
            twist,
            acceleration: (velocity - self.velocity()) / seconds,
        }
    }
}
