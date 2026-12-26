use serde::{Deserialize, Serialize};
use crate::{Result, Touch, World};
use crate::Error;
use thunderjaw_core::{Action, Duration, Float, FootContacts, JointState, Solid, Transform3, Twist3, Vector3};

#[cfg(feature = "dynamics")]
mod dynamic;
mod kinematic;
mod quadrotor;
#[cfg(feature = "dynamics")]
pub use dynamic::{ContactModel, Dynamic, DynamicRobot, Load};
pub use kinematic::{Ackermann, DiffDrive, Drive, Kinematic, Limits, Omni};
pub use quadrotor::{FlightGains, Flying, Quadrotor};

/// Anything that moves and takes orders.
pub trait Robot<T: Float = f64>: Send {
    fn state(&self) -> &BodyState<T>;

    /// Takes an order. It stays in force until the next one.
    fn command(&mut self, action: &Action<T>) -> Result<()>;

    /// Refuses an order that it cannot carry out, as the order is given and not a step later.
    fn check(&self, _: &Action<T>) -> Result<()> { Ok(()) }

    /// Something outside pushes it, from now on and for as long as the shove lasts.
    fn push(&mut self, _: &Shove<T>) -> Result<()> { Err(Error::CannotObey { robot: "robot without masses", action: "push" }) }

    /// Moves by one step, and says what it ran into.
    fn advance(&mut self, world: &World, dt: Duration) -> Result<Option<Touch<T>>>;

    /// Its solids as they stand in the world now, which other robots see and run into.
    fn solids(&mut self, _: &mut dyn FnMut(Solid<T>)) {}

    /// The true state of the joints and the feet, on a robot that has them.
    fn joints(&self) -> Option<&JointState<T>> { None }
    fn feet(&self) -> Option<&FootContacts<T>> { None }
    /// How near each motor came to what it can do in the last step, one for each joint.
    fn strain(&self) -> &[Strain<T>] { &[] }
}

/// How much of what it can do a motor did: 1 is all of it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Strain<T: Float = f64> {
    /// Of the torque that it can give at the speed it turns with.
    pub torque: T,
    /// Of the speed at which nothing is left to give.
    pub speed: T,
}

/// A push from outside that a robot has to live with: a kick, a gust, a hand.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", deny_unknown_fields)]
pub struct Shove<T: Float = f64> {
    pub force: Vector3<T>, // N, along the world's axes
    pub time: Duration,
    /// A link or a place that the robot's file names. The middle of its body if left out.
    #[serde(default)]
    pub on: Option<String>,
}

/// Where a robot truly is and how it truly moves. Sensors read this. Algorithms must not.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "")]
pub struct BodyState<T: Float = f64> {
    pub pose: Transform3<T>,      // world_to_body
    pub twist: Twist3<T>,         // in the body frame
    pub acceleration: Vector3<T>, // in the world frame, without gravity
}

impl<T: Float> BodyState<T> {
    pub fn at_rest(pose: Transform3<T>) -> Self {
        Self { pose, twist: Twist3::zero(), acceleration: Vector3::zeros() }
    }

    pub fn velocity(&self) -> Vector3<T> { self.pose.direction_to_parent(self.twist.linear) }

    /// The state one step later. The acceleration is whatever changed the velocity.
    fn after(&self, pose: Transform3<T>, twist: Twist3<T>, dt: T) -> Self {
        let velocity = pose.direction_to_parent(twist.linear);
        Self { pose, twist, acceleration: (velocity - self.velocity()) / dt }
    }
}
