use crate::Simulation;
use serde::{Deserialize, Serialize};
use thunderjaw_core::{Action, Duration, Float, Point2, RobotId, Time, Vector3, VelocityCommand};

/// How to judge a walk: what counts as a fall, and what the robot's speed is compared over.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", default, deny_unknown_fields)]
pub struct Gait<T: Float = f64> {
    /// It has fallen when its body leans this far, in rad...
    pub tilt: T,
    /// ...or is this much lower above the ground than at the start, as a share of its height then.
    pub drop: T,
    /// A body sways within every stride, so its speed is averaged over this long.
    pub stride: Duration,
    /// How long it may take to pick up a new speed before the difference counts.
    pub settle: Duration,
    /// From which share of what it can do a motor counts as at its limit.
    pub limit: T,
}

impl<T: Float> Default for Gait<T> {
    fn default() -> Self {
        Self { tilt: T::one(), drop: T::lit(0.5), stride: Duration::from_millis(500), settle: Duration::from_millis(1000), limit: T::lit(0.98) }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Fall { Tipped, Dropped }

/// How a walk went, up to where the robot fell if it did.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct GaitReport<T: Float = f64> {
    /// How far the speed over a stride was from the one that was asked for, root mean square. `None`
    /// before the first whole stride.
    pub speed_error: Option<T>, // m/s
    pub turn_error: Option<T>, // rad/s
    pub fall: Option<(Time, Fall)>,
    /// The share of the time that each joint's motor gave all it could, or turned as fast as it can.
    pub at_torque: Vec<T>,
    pub at_speed: Vec<T>,
}

impl<T: Float> GaitReport<T> {
    /// The share of the time that the busiest motor was at either limit.
    pub fn busiest(&self) -> T { self.at_torque.iter().chain(&self.at_speed).fold(T::zero(), |most, &share| most.max(share)) }
}

/// Watches one robot walk.
#[derive(Clone, Debug)]
pub struct GaitWatch<T: Float = f64> {
    settings: Gait<T>,
    robot: RobotId,
    height: Option<T>,
    command: VelocityCommand<T>,
    /// Since when the speed has counted, and how far the body has gone and turned since then.
    since: Time,
    gone: (Vector3<T>, T),
    /// Squares of the errors of whole strides, and how many of those there were.
    squares: [T; 2],
    strides: u32,
    fall: Option<(Time, Fall)>,
    steps: u32,
    busy: Vec<[u32; 2]>,
}

impl<T: Float> Gait<T> {
    /// Whether a robot has fallen whose own z axis rises this much, and whose body is this high.
    pub fn judge(&self, up: T, height: T, standing: T) -> Option<Fall> {
        if up < self.tilt.cos() { Some(Fall::Tipped) } else if height < standing * (T::one() - self.drop) { Some(Fall::Dropped) } else { None }
    }

    pub fn watch(self, robot: RobotId) -> GaitWatch<T> {
        let still = (Vector3::zeros(), T::zero());
        GaitWatch { settings: self, robot, height: None, command: VelocityCommand::default(), since: Time::ZERO + self.settle, gone: still, squares: [T::zero(); 2], strides: 0, fall: None, steps: 0, busy: vec![] }
    }
}

impl<T: Float> GaitWatch<T> {
    /// The speed that it has been told to walk at.
    pub fn command(&self) -> VelocityCommand<T> { self.command }

    /// Called after every step of the simulation. The order comes from the step's report.
    pub fn look(&mut self, simulation: &Simulation<T>) {
        let (Some(robot), Gait { stride, settle, limit, .. }) = (simulation.robot(self.robot), self.settings) else { return };
        let (state, now, dt) = (robot.state(), simulation.report().time, simulation.clock().step());
        let at = state.pose.translation;
        let height = at.z - simulation.world().ground_at(&Point2::new(at.x, at.y)).0;
        let standing = *self.height.get_or_insert(height);

        let report = simulation.report();
        for (_, action) in report.orders.iter().chain(&report.asked).filter(|(id, _)| *id == self.robot) {
            let command = match action { Action::Velocity(velocity) => *velocity, Action::Stop => VelocityCommand::default(), _ => continue };
            if command != self.command {
                self.command = command;
                (self.since, self.gone) = (now + (settle - dt), (Vector3::zeros(), T::zero()));
            }
        }
        if self.fall.is_some() { return }
        if let Some(how) = self.settings.judge((state.pose.rotation * Vector3::z()).z, height, standing) { self.fall = Some((now, how)); return }

        // In the frame that turns with the robot and does not lean with it.
        if now > self.since {
            let (ahead, seconds) = (state.pose.rotation * Vector3::x(), dt.as_secs::<T>());
            let ahead = Vector3::new(ahead.x, ahead.y, T::zero()).normalize();
            let velocity = state.velocity();
            self.gone.0 += Vector3::new(velocity.dot(&ahead), ahead.x * velocity.y - ahead.y * velocity.x, velocity.z) * seconds;
            self.gone.1 += state.pose.direction_to_parent(state.twist.angular).z * seconds;
        }
        if now - self.since >= stride {
            let time = (now - self.since).as_secs::<T>();
            let off = [self.gone.0.x / time - self.command.forward, self.gone.0.y / time - self.command.sideways, self.gone.1 / time - self.command.turn];
            self.squares[0] += off[0] * off[0] + off[1] * off[1];
            self.squares[1] += off[2] * off[2];
            self.strides += 1;
            (self.since, self.gone) = (now, (Vector3::zeros(), T::zero()));
        }
        self.steps += 1;
        self.busy.resize(robot.strain().len(), [0; 2]);
        for (busy, strain) in self.busy.iter_mut().zip(robot.strain()) {
            busy[0] += u32::from(strain.torque >= limit);
            busy[1] += u32::from(strain.speed >= limit);
        }
    }

    pub fn has_fallen(&self) -> bool { self.fall.is_some() }
    pub(crate) fn speed_error(&self) -> Option<T> { (self.strides > 0).then(|| (self.squares[0] / T::lit(f64::from(self.strides))).sqrt()) }
    pub(crate) fn busiest(&self) -> Option<T> {
        let most = self.busy.iter().flatten().max()?;
        Some(T::lit(f64::from(*most) / f64::from(self.steps)))
    }

    pub fn report(&self) -> GaitReport<T> {
        let count = |n: u32| T::lit(f64::from(n));
        let share = |which: usize| self.busy.iter().map(|busy| count(busy[which]) / count(self.steps)).collect();
        let turn_error = (self.strides > 0).then(|| (self.squares[1] / count(self.strides)).sqrt());
        GaitReport { speed_error: self.speed_error(), turn_error, fall: self.fall, at_torque: share(0), at_speed: share(1) }
    }
}
