use serde::{Deserialize, Serialize};
use super::{BodyState, Robot};
use crate::{Error, Result, Shape, Solid, Touch, World};
use thunderjaw_core::{Action, Duration, Float, Transform3, Twist3, VelocityCommand};

/// What sets one robot without forces apart from another: how an order becomes a velocity.
/// `Kinematic` does everything else, so this is all a new wheeled robot has to write. As with a
/// sensor, the type holds settings and nothing else.
pub trait Drive<T: Float = f64>: Send {
    const NAME: &'static str = "kinematic robot";
    /// What it remembers from one step to the next. Most drives need only `()`.
    type State: Default + Send;

    /// The body's velocity over the next step, from the order and the velocity now.
    fn twist(
        &self,
        state: &mut Self::State,
        order: &VelocityCommand<T>,
        now: &Twist3<T>,
        dt: T,
    ) -> Result<Twist3<T>>;
}

/// A robot that moves exactly as its `Drive` says, and stops when it runs into something.
pub struct Kinematic<D: Drive<T>, T: Float = f64> {
    pub drive: D,
    remembered: D::State,
    body: Solid<T>, // in the body frame, clear of the floor
    order: VelocityCommand<T>,
    state: BodyState<T>,
}

impl<D: Drive<T>, T: Float> Kinematic<D, T> {
    /// The body frame lies on the floor under the robot's middle.
    pub fn new(drive: D, start: Transform3<T>) -> Self {
        let (radius, height) = (T::lit(0.2), T::lit(0.3));
        let middle = Transform3::from_translation(T::zero(), T::zero(), T::lit(0.02 + 0.15));
        Self {
            drive,
            remembered: D::State::default(),
            body: Solid::new(Shape::Cylinder { radius, height }, middle),
            order: VelocityCommand::default(),
            state: BodyState::at_rest(start),
        }
    }

    pub fn with_body(mut self, body: Solid<T>) -> Self {
        self.body = body;
        self
    }
}

impl<D: Drive<T>, T: Float> Robot<T> for Kinematic<D, T> {
    fn state(&self) -> &BodyState<T> { &self.state }

    fn check(&self, action: &Action<T>) -> Result<()> {
        match action {
            Action::Velocity(_) | Action::Stop => Ok(()),
            Action::Joints(_) => Err(Error::CannotObey { robot: D::NAME, action: "joint" }),
            _ => Err(Error::CannotObey { robot: D::NAME, action: "thrust" }),
        }
    }

    fn command(&mut self, action: &Action<T>) -> Result<()> {
        self.check(action)?;
        self.order = if let Action::Velocity(order) = action { *order } else { VelocityCommand::default() };
        Ok(())
    }

    fn advance(&mut self, world: &World, dt: Duration) -> Result<Option<Touch<T>>> {
        let dt = dt.as_secs::<T>();
        let now = self.state;
        let twist = self.drive.twist(&mut self.remembered, &self.order, &now.twist, dt)?;
        // A steady velocity traces an arc, and `plus` follows the arc exactly.
        let pose = now.pose.plus(&(twist * dt));
        let touch = world.contact(&self.body, &pose);
        // A robot that something has walked into may back out of it.
        let free = |deep: f64| world.contact(&self.body, &now.pose).is_some_and(|(_, deeper)| deep < deeper);
        self.state = match touch {
            Some((_, deep)) if !free(deep) => now.after(now.pose, Twist3::zero(), dt), // stay put, at rest
            _ => now.after(pose, twist, dt),
        };
        Ok(touch.map(|(touch, _)| touch))
    }

    fn solids(&mut self, tell: &mut dyn FnMut(Solid<T>)) { tell(Solid { at: self.state.pose * self.body.at, ..self.body }) }
}

/// How fast a robot may go, and how quickly it may change its mind.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", default, deny_unknown_fields)]
pub struct Limits<T: Float = f64> {
    pub speed: T,             // m/s
    pub acceleration: T,      // m/s²
    pub turn: T,              // rad/s
    pub turn_acceleration: T, // rad/s²
}

impl<T: Float> Default for Limits<T> {
    fn default() -> Self {
        let [speed, acceleration, turn, turn_acceleration] = [1.0, 2.0, 2.0, 8.0].map(T::lit);
        Self { speed, acceleration, turn, turn_acceleration }
    }
}

/// Moves `now` toward `wanted` by at most `step`.
fn approach<T: Float>(now: T, wanted: T, step: T) -> T {
    now + (wanted - now).clamp(-step, step)
}

/// Two driven wheels on one axle. `limits.speed` is the speed of a wheel's rim, so a robot at
/// full speed has to slow down to turn.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", default, deny_unknown_fields)]
pub struct DiffDrive<T: Float = f64> {
    pub wheel_base: T,   // m, between the wheels
    pub wheel_radius: T, // m, read by the wheel odometry
    pub limits: Limits<T>,
}

impl<T: Float> Default for DiffDrive<T> {
    fn default() -> Self {
        Self { wheel_base: T::lit(0.3), wheel_radius: T::lit(0.05), limits: Limits::default() }
    }
}

impl<T: Float> Drive<T> for DiffDrive<T> {
    const NAME: &'static str = "differential-drive robot";
    type State = ();

    fn twist(&self, _: &mut (), order: &VelocityCommand<T>, now: &Twist3<T>, dt: T) -> Result<Twist3<T>> {
        let max = &self.limits;
        let turn = order.turn.clamp(-max.turn, max.turn);
        // Slowing both by the same share keeps the curve that was asked for.
        let rim = order.forward.abs() + turn.abs() * self.wheel_base * T::lit(0.5);
        let share = if rim > max.speed { max.speed / rim } else { T::one() };
        Ok(Twist3::planar(
            approach(now.linear.x, order.forward * share, max.acceleration * dt),
            T::zero(), // wheels do not slide sideways
            approach(now.angular.z, turn * share, max.turn_acceleration * dt),
        ))
    }
}

/// A car: the front wheels steer, so it cannot turn on the spot.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", default, deny_unknown_fields)]
pub struct Ackermann<T: Float = f64> {
    pub wheel_base: T,  // m, front axle to rear axle
    pub max_steer: T,   // rad
    pub steer_rate: T,  // rad/s
    pub limits: Limits<T>,
}

impl<T: Float> Default for Ackermann<T> {
    fn default() -> Self {
        let [wheel_base, max_steer, steer_rate] = [0.5, 0.6, 1.5].map(T::lit);
        Self { wheel_base, max_steer, steer_rate, limits: Limits::default() }
    }
}

impl<T: Float> Drive<T> for Ackermann<T> {
    const NAME: &'static str = "car";
    type State = T; // rad, where the wheels point now

    fn twist(&self, steering: &mut T, order: &VelocityCommand<T>, now: &Twist3<T>, dt: T) -> Result<Twist3<T>> {
        let max = &self.limits;
        let speed = order.forward.clamp(-max.speed, max.speed);
        // The bicycle model, turned round: which angle gives the turn rate that was asked for?
        // Standing still, no angle does, so the wheels stay where they are.
        let wanted = if speed == T::zero() {
            *steering
        } else {
            (order.turn * self.wheel_base / speed).atan().clamp(-self.max_steer, self.max_steer)
        };
        *steering = approach(*steering, wanted, self.steer_rate * dt);
        let forward = approach(now.linear.x, speed, max.acceleration * dt);
        Ok(Twist3::planar(forward, T::zero(), forward * steering.tan() / self.wheel_base))
    }
}

/// Moves in any direction while turning, as on mecanum wheels.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", default, deny_unknown_fields)]
pub struct Omni<T: Float = f64> {
    pub limits: Limits<T>,
}

impl<T: Float> Drive<T> for Omni<T> {
    const NAME: &'static str = "omni robot";
    type State = ();

    fn twist(&self, _: &mut (), order: &VelocityCommand<T>, now: &Twist3<T>, dt: T) -> Result<Twist3<T>> {
        let max = &self.limits;
        let wanted = Twist3::planar(order.forward, order.sideways, T::zero()).linear;
        let change = wanted.cap_magnitude(max.speed) - now.linear;
        let moved = now.linear + change.cap_magnitude(max.acceleration * dt);
        let turn = order.turn.clamp(-max.turn, max.turn);
        Ok(Twist3::planar(
            moved.x,
            moved.y,
            approach(now.angular.z, turn, max.turn_acceleration * dt),
        ))
    }
}
