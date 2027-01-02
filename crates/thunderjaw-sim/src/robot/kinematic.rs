//! Robots that move as they are told, within their limits, and with no forces.
//!
//! A robot on two wheels and a car move as in S. M. LaValle, *Planning
//! Algorithms* (2006), sections 13.1.2.2 and 13.1.2.1. Both take it that no
//! wheel slips, which holds at the speeds of a robot indoors.

use super::{BodyState, Robot};
use crate::{Error, Result, Touch, World};
use serde::{Deserialize, Serialize};
use std::f64::consts::FRAC_PI_2;
use thunderjaw_core::checks::{above_zero, finite};
use thunderjaw_core::{
    Action, Duration, Float, Solid, Transform2, Twist3, VelocityCommand, nalgebra,
};

/// What sets one robot without forces apart from another: how an order
/// becomes a velocity.
///
/// A [`Kinematic`] does all the rest, so this is what a new robot on wheels
/// has to write. The type itself holds settings, which never change while it
/// drives.
///
/// ```
/// use thunderjaw_core::{Action, Duration, Solid, Transform2, Twist3, VelocityCommand};
/// use thunderjaw_sim::{Drive, Kinematic, Result, Robot, World};
///
/// /// Goes sideways only, at once, and slower as it turns.
/// struct Crab;
///
/// impl Drive for Crab {
///     const NAME: &'static str = "a crab";
///     type State = [f64; 0];
///
///     fn twist(
///         &self,
///         _: &mut [f64; 0],
///         order: &VelocityCommand,
///         _: &Twist3,
///         _: f64,
///     ) -> Result<Twist3> {
///         let pace = order.sideways / (1.0 + order.turn.abs());
///         Ok(Twist3::planar(0.0, pace, order.turn))
///     }
/// }
///
/// let body = Solid::block([0.2, 0.3, 0.1], 0.0, 0.0, 0.0);
/// let mut crab = Kinematic::new(Crab, body, Transform2::identity())?;
/// let left = VelocityCommand { sideways: 0.4, ..Default::default() };
/// crab.command(&Action::Velocity(left))?;
/// crab.advance(&World::new(), Duration::from_secs(1.0), &mut Vec::new())?;
/// assert_eq!(crab.state().pose.translation.y, 0.4);
/// # Ok::<(), thunderjaw_sim::Error>(())
/// ```
pub trait Drive<T: Float = f64>: Send {
    /// What a message calls such a robot, such as `a car`.
    const NAME: &'static str;

    /// What it remembers from one step to the next, such as where its wheels
    /// point, as an array of numbers. Most remember nothing, which is
    /// `[T; 0]`.
    type State: Default + Send + AsRef<[T]>;

    /// The velocity of the robot's frame for the next step, along and about
    /// its own axes. It comes from the order, from the velocity now, and from
    /// how many seconds the step takes.
    fn twist(
        &self,
        state: &mut Self::State,
        order: &VelocityCommand<T>,
        now: &Twist3<T>,
        seconds: T,
    ) -> Result<Twist3<T>>;

    /// Refuses settings that make no sense.
    fn validate(&self) -> Result<()> {
        Ok(())
    }

    /// Refuses an order that such a robot has no way to carry out. One that
    /// is only too fast is no such order.
    fn check(&self, _: &VelocityCommand<T>) -> Result<()> {
        Ok(())
    }
}

/// A robot that moves exactly as its [`Drive`] says, and stops when it runs
/// into something.
///
/// ```
/// use thunderjaw_core::{Action, Duration, Solid, Transform2, VelocityCommand};
/// use thunderjaw_sim::{DiffDrive, Kinematic, Robot, World};
///
/// // A wall across x at 2 m, and a robot 40 cm long that drives at it.
/// let mut world = World::new();
/// world.add(Solid::block([0.2, 4.0, 1.0], 2.0, 0.0, 0.0))?;
/// let body = Solid::block([0.4, 0.3, 0.2], 0.0, 0.0, 0.0);
/// let mut rover = Kinematic::new(DiffDrive::default(), body, Transform2::identity())?;
/// let ahead = VelocityCommand { forward: 1.0, ..Default::default() };
/// rover.command(&Action::Velocity(ahead))?;
///
/// let (step, mut touches) = (Duration::from_millis(2), Vec::new());
/// while touches.is_empty() {
///     rover.advance(&world, step, &mut touches)?;
/// }
/// assert!((rover.state().pose.translation.x - 1.7_f64).abs() < 1e-5);
/// assert_eq!(rover.state().velocity().norm(), 0.0);
/// # Ok::<(), thunderjaw_sim::Error>(())
/// ```
pub struct Kinematic<D: Drive<T>, T: Float = f64> {
    drive: D,
    remembered: D::State,
    body: Solid<T>,
    order: VelocityCommand<T>,
    state: BodyState<T>,
}

impl<D: Drive<T>, T: Float> Kinematic<D, T> {
    /// A robot that stands on the floor at this pose, with this body, which
    /// is placed in the robot's frame. Settings and a body that make no sense
    /// are refused.
    ///
    /// The frame lies on the floor, under the robot's middle, and for a car
    /// under the middle of its rear axle.
    pub fn new(drive: D, body: Solid<T>, start: Transform2<T>) -> Result<Self> {
        drive.validate()?;
        body.validate()?;
        finite("start", &[start.angle])?;
        finite("start", start.translation.as_slice())?;
        Ok(Self {
            drive,
            remembered: D::State::default(),
            body,
            order: VelocityCommand::default(),
            state: BodyState::at_rest(start.to_spatial(T::zero())),
        })
    }

    /// Its settings.
    pub fn drive(&self) -> &D {
        &self.drive
    }
}

impl<D: Drive<T>, T: Float> Robot<T> for Kinematic<D, T> {
    fn state(&self) -> &BodyState<T> {
        &self.state
    }

    fn body(&self) -> &[Solid<T>] {
        std::slice::from_ref(&self.body)
    }

    fn remembered(&self) -> &[T] {
        self.remembered.as_ref()
    }

    fn check(&self, action: &Action<T>) -> Result<()> {
        action.validate()?;
        match action {
            Action::Velocity(order) => self.drive.check(order),
            Action::Stop => Ok(()),
            _ => Err(Error::CannotObey {
                who: D::NAME,
                what: "obey an order of this kind",
            }),
        }
    }

    fn command(&mut self, action: &Action<T>) -> Result<()> {
        self.check(action)?;
        self.order = match action {
            Action::Velocity(order) => *order,
            _ => VelocityCommand::default(),
        };
        Ok(())
    }

    fn advance(
        &mut self,
        world: &World,
        step: Duration,
        touches: &mut Vec<Touch<T>>,
    ) -> Result<()> {
        let (seconds, now) = (step.as_secs::<T>(), self.state);
        let remembered = &mut self.remembered;
        let twist = (self.drive).twist(remembered, &self.order, &now.twist, seconds)?;
        // A steady velocity leads along an arc, which `travel` follows
        // exactly.
        let met_before = touches.len();
        let pose = world.travel(&self.body, &now.pose, &twist, step, touches)?;
        let twist = match touches.len() == met_before {
            true => twist,
            false => Twist3::zero(),
        };
        self.state = now.after(pose, twist, seconds);
        Ok(())
    }
}

/// How fast a robot may go and turn, and how quickly that may change.
///
/// What is asked beyond a limit is shared out: all the speeds shrink by the
/// same share, so that the robot keeps to the curve it was asked for. A
/// change that is too quick is shared out in the same way, so a robot that
/// starts from rest is on the curve at once.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", default, deny_unknown_fields)]
pub struct Limits<T: Float = f64> {
    /// The highest speed, in m/s.
    pub speed: T,
    /// The most that the speed may change, in m/s². It holds for braking as
    /// well.
    pub acceleration: T,
    /// The fastest turn, in rad/s.
    pub turn: T,
    /// The most that the turn may change, in rad/s².
    pub turn_acceleration: T,
}

impl<T: Float> Limits<T> {
    fn validate(&self) -> Result<()> {
        above_zero("speed", &[self.speed])?;
        above_zero("acceleration", &[self.acceleration])?;
        above_zero("turn", &[self.turn])?;
        Ok(above_zero("turn_acceleration", &[self.turn_acceleration])?)
    }

    /// The velocity after this many seconds on the way from one to another.
    fn change(&self, now: &Twist3<T>, wanted: Twist3<T>, seconds: T) -> Twist3<T> {
        let linear = wanted.linear - now.linear;
        let angular = wanted.angular - now.angular;
        let share = share(linear.norm(), self.acceleration * seconds)
            .smaller(share(angular.norm(), self.turn_acceleration * seconds));
        // All of the change could be off by a rounding.
        if share == T::one() {
            return wanted;
        }
        Twist3 {
            linear: now.linear + linear * share,
            angular: now.angular + angular * share,
        }
    }
}

impl<T: Float> Default for Limits<T> {
    /// 1 m/s and 2 rad/s, each reached within half a second.
    fn default() -> Self {
        let [speed, acceleration, turn, turn_acceleration] = [1.0, 2.0, 2.0, 8.0].map(T::lit);
        Self {
            speed,
            acceleration,
            turn,
            turn_acceleration,
        }
    }
}

/// How much of what was asked is within the limit: all of it, which is 1, or
/// less.
fn share<T: Float>(asked: T, limit: T) -> T {
    if asked > limit {
        limit / asked
    } else {
        T::one()
    }
}

/// The same curve, no faster than anybody could ask for in earnest. The square
/// of a number beyond that may be too large for an `f32`.
fn in_earnest<T: Float>(order: &VelocityCommand<T>) -> VelocityCommand<T> {
    let fastest = (order.forward.abs())
        .larger(order.sideways.abs())
        .larger(order.turn.abs());
    let share = share(fastest, T::lit(1e9));
    VelocityCommand {
        forward: order.forward * share,
        sideways: order.sideways * share,
        up: order.up * share,
        turn: order.turn * share,
    }
}

/// The nearest number to `wanted` that is no further than this from `now`.
fn approach<T: Float>(now: T, wanted: T, most: T) -> T {
    let change = wanted - now;
    if change.abs() <= most {
        wanted
    } else {
        now + most.copysign(change)
    }
}

/// Refuses what no robot on the floor can do, and to go sideways unless this
/// one can.
fn stays_on_the_floor<T: Float>(
    who: &'static str,
    order: &VelocityCommand<T>,
    can_go_sideways: bool,
) -> Result<()> {
    if order.up != T::zero() {
        let what = "go up or down";
        return Err(Error::CannotObey { who, what });
    }
    if order.sideways != T::zero() && !can_go_sideways {
        let what = "go sideways";
        return Err(Error::CannotObey { who, what });
    }
    Ok(())
}

/// Two driven wheels on one axle, which turn it by going at different speeds.
/// Most robots indoors are driven so.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", default, deny_unknown_fields)]
pub struct DiffDrive<T: Float = f64> {
    /// How far apart the two wheels are, in metres.
    pub wheel_base: T,
    /// Its limits. The speed is that of the faster wheel over the floor, so a
    /// robot at full speed slows down to turn.
    pub limits: Limits<T>,
}

impl<T: Float> Default for DiffDrive<T> {
    /// Wheels 30 cm apart, and the default [`Limits`].
    fn default() -> Self {
        Self {
            wheel_base: T::lit(0.3),
            limits: Limits::default(),
        }
    }
}

impl<T: Float> Drive<T> for DiffDrive<T> {
    const NAME: &'static str = "a robot on two wheels";
    type State = [T; 0];

    fn twist(
        &self,
        _: &mut [T; 0],
        order: &VelocityCommand<T>,
        now: &Twist3<T>,
        seconds: T,
    ) -> Result<Twist3<T>> {
        let order = in_earnest(order);
        let turn = order.turn.abs();
        let faster_wheel = order.forward.abs() + turn * self.wheel_base * T::lit(0.5);
        let share = share(faster_wheel, self.limits.speed).smaller(share(turn, self.limits.turn));
        let wanted = Twist3::planar(order.forward * share, T::zero(), order.turn * share);
        Ok(self.limits.change(now, wanted, seconds))
    }

    fn validate(&self) -> Result<()> {
        above_zero("wheel_base", &[self.wheel_base])?;
        self.limits.validate()
    }

    fn check(&self, order: &VelocityCommand<T>) -> Result<()> {
        let who = <Self as Drive<T>>::NAME;
        stays_on_the_floor(who, order, false)
    }
}

/// A car: the front wheels steer, so it cannot turn on the spot.
///
/// It is told how fast to turn, as every robot is, and works out where its
/// wheels have to point. If they cannot point there, it takes its tightest
/// turn. They keep their place while it is told to stand still. Its frame is
/// under the middle of the rear axle.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", default, deny_unknown_fields)]
pub struct Ackermann<T: Float = f64> {
    /// How far the front axle is from the rear one, in metres.
    pub wheel_base: T,
    /// How far the front wheels turn to either side, in radians. Less than a
    /// quarter turn.
    pub max_steer: T,
    /// How fast they do so, in rad/s.
    pub steer_rate: T,
    /// The highest speed, in m/s.
    pub speed: T,
    /// The most that the speed may change, in m/s². It holds for braking as
    /// well.
    pub acceleration: T,
}

impl<T: Float> Default for Ackermann<T> {
    /// A small car: axles 50 cm apart, which turns within 73 cm of its rear
    /// axle, at 1 m/s and 2 m/s².
    fn default() -> Self {
        let [wheel_base, max_steer, steer_rate] = [0.5, 0.6, 1.5].map(T::lit);
        let [speed, acceleration] = [1.0, 2.0].map(T::lit);
        Self {
            wheel_base,
            max_steer,
            steer_rate,
            speed,
            acceleration,
        }
    }
}

impl<T: Float> Ackermann<T> {
    /// How fast it turns, in rad/s, at this forward speed with its front
    /// wheels at this angle. Going back, it turns the other way round.
    ///
    /// ```
    /// use thunderjaw_sim::Ackermann;
    ///
    /// let car = Ackermann::default();
    /// // Its fastest turn to the left: 1 m/s, 73 cm from the middle.
    /// let turn: f64 = car.turn_rate(car.speed, car.max_steer);
    /// assert!((turn - 1.0 / 0.731).abs() < 1e-3);
    /// ```
    pub fn turn_rate(&self, forward: T, steering: T) -> T {
        forward * nalgebra::ComplexField::tan(steering) / self.wheel_base
    }
}

impl<T: Float> Drive<T> for Ackermann<T> {
    const NAME: &'static str = "a car";
    /// Where the front wheels point, in radians, positive to the left.
    type State = [T; 1];

    fn twist(
        &self,
        [steering]: &mut [T; 1],
        order: &VelocityCommand<T>,
        now: &Twist3<T>,
        seconds: T,
    ) -> Result<Twist3<T>> {
        // At rest no angle gives a turn, so the wheels stay as they are.
        if order.forward != T::zero() {
            // By what was asked and not by what it can do, so that a car that
            // is too slow keeps to the curve.
            let angle = nalgebra::ComplexField::atan(order.turn * self.wheel_base / order.forward);
            let wanted = angle.smaller(self.max_steer).larger(-self.max_steer);
            *steering = approach(*steering, wanted, self.steer_rate * seconds);
        }
        let wanted = order.forward * share(order.forward.abs(), self.speed);
        let forward = approach(now.linear.x, wanted, self.acceleration * seconds);
        let turn = self.turn_rate(forward, *steering);
        Ok(Twist3::planar(forward, T::zero(), turn))
    }

    fn validate(&self) -> Result<()> {
        above_zero("wheel_base", &[self.wheel_base])?;
        above_zero("max_steer", &[self.max_steer])?;
        // By the type's own number, for the nearest f32 is beyond the quarter.
        if self.max_steer.to_f64() >= FRAC_PI_2 {
            return Err(Error::Core(thunderjaw_core::Error::OutOfRange {
                part: "max_steer",
                place: 1,
                value: self.max_steer.to_f64(),
                valid: "less than a quarter turn",
            }));
        }
        above_zero("steer_rate", &[self.steer_rate])?;
        above_zero("speed", &[self.speed])?;
        Ok(above_zero("acceleration", &[self.acceleration])?)
    }

    fn check(&self, order: &VelocityCommand<T>) -> Result<()> {
        let who = <Self as Drive<T>>::NAME;
        stays_on_the_floor(who, order, false)
    }
}

/// Goes in any direction and turns at the same time, as on mecanum wheels. It
/// says nothing of how each wheel turns.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", default, deny_unknown_fields)]
pub struct Omni<T: Float = f64> {
    /// Its limits. The speed is that of its frame, in whichever direction.
    pub limits: Limits<T>,
}

impl<T: Float> Drive<T> for Omni<T> {
    const NAME: &'static str = "an omnidirectional robot";
    type State = [T; 0];

    fn twist(
        &self,
        _: &mut [T; 0],
        order: &VelocityCommand<T>,
        now: &Twist3<T>,
        seconds: T,
    ) -> Result<Twist3<T>> {
        let order = in_earnest(order);
        let asked = Twist3::planar(order.forward, order.sideways, order.turn);
        let share = share(asked.linear.norm(), self.limits.speed)
            .smaller(share(order.turn.abs(), self.limits.turn));
        Ok(self.limits.change(now, asked * share, seconds))
    }

    fn validate(&self) -> Result<()> {
        self.limits.validate()
    }

    fn check(&self, order: &VelocityCommand<T>) -> Result<()> {
        let who = <Self as Drive<T>>::NAME;
        stays_on_the_floor(who, order, true)
    }
}
