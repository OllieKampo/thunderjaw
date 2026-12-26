use crate::randomize::{Pushing, between, moment};
use crate::{Error, Randomizer, Result};
use serde::{Deserialize, Serialize};
use std::sync::Arc;
use thunderjaw_core::{Action, Duration, Float, JointCommand, Point2, Rng, Rotation, Solid, Transform3, Twist3, Vector3};
use thunderjaw_dynamics::{Machine, Part, Scratch, Site, State};
use thunderjaw_sim::{Dynamic, DynamicRobot, Robot as _, Shove, World, WorldSpec};

/// A robot of links, where it is let loose, and what is left to chance. Every task with such a
/// robot begins with one, and so can yours.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Arena {
    /// How long one step of the physics is, and one of the robot's own loop.
    #[serde(default = "step")]
    pub step: Duration,
    #[serde(default = "period")]
    pub period: Duration,
    #[serde(default)]
    pub randomizer: Randomizer,
    #[serde(default)]
    pub world: WorldSpec,
    pub robot: Dynamic,
}

fn step() -> Duration { Duration::from_millis(4) }
fn period() -> Duration { Duration::from_millis(20) }

/// One attempt after another in an arena. Copies share everything that stays the same.
#[derive(Clone)]
pub struct Rollout<T: Float = f64> {
    of: Arc<Nominal<T>>,
    pub robot: DynamicRobot<T>,
    pub world: World,
    order: Action<T>,
    draws: Rng,
    /// How long until the next push begins, and the one that is on now.
    calm: Duration,
    pub push: Vector3<T>, // N
    pushed: Duration,
    /// In the order of `robot.stands_on()`.
    pub feet: Vec<Foot<T>>,
    scratch: Scratch<T>,
}

/// What a foot is doing at the end of a period.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Foot<T: Float = f64> {
    pub height: T, // of its lowest point above the ground, m
    pub velocity: Vector3<T>, // along the world's axes
    pub down: bool,
    /// It came down in this period. How long it was in the air and how high it went are still there.
    pub landed: bool,
    pub air: T, // s
    pub highest: T,
}

/// The robot as its file describes it, and the state it begins in.
struct Nominal<T: Float> {
    arena: Arena,
    machine: Machine<T>,
    start: State<T>,
    world: World,
    steps: i64,
    /// The part that each foot is.
    feet: Vec<Part<T>>,
}

/// Which random numbers are for what, so that a change to one leaves the others alone.
pub(crate) mod draws { pub const BODY: u64 = 0; pub const START: u64 = 1; pub const PUSHES: u64 = 2; pub const COMMANDS: u64 = 3; pub const NOISE: u64 = 4; }

impl Arena {
    pub fn new(robot: Dynamic) -> Self {
        Self { step: step(), period: period(), randomizer: Randomizer::default(), world: WorldSpec::default(), robot }
    }

    /// Makes the robot and the world. The robot's file has to have been read.
    pub fn open<T: Float>(&self) -> Result<Rollout<T>> {
        self.randomizer.check()?;
        let steps = self.period.div_steps(self.step);
        if steps < 1 || self.step * steps != self.period { return Err(Error::Settings("a period has to be a whole number of steps".to_owned())) }
        let robot = self.robot.robot::<T>(Transform3::identity(), &[])?;
        let (machine, mut start, world) = (robot.machine.clone(), robot.motion().state.clone(), self.world.build()?);
        let order = Action::Joints(JointCommand::Targets { positions: start.positions.clone(), feed_forward: None });
        robot.machine.check(&JointCommand::Targets { positions: start.positions.clone(), feed_forward: None })?;
        // It is set down on its feet, however high the file has it.
        let (mut scratch, body) = (Scratch::default(), machine.body());
        let feet: Vec<_> = robot.stands_on().iter().map(|&part| body.parts()[part].clone()).collect();
        let now = body.look(&start, &mut scratch)?;
        let gap = feet.iter().map(|foot| lowest(&now.solid(foot))).reduce(|a, b| a.min(b));
        start.pose.translation.z -= gap.unwrap_or(T::zero());
        let standing = vec![Foot::default(); feet.len()];
        let of = Arc::new(Nominal { arena: self.clone(), machine, start, world: world.clone(), steps, feet });
        Ok(Rollout { of, robot, world, order, draws: Rng::new(0), calm: Duration::ZERO, push: Vector3::zeros(), pushed: Duration::ZERO, feet: standing, scratch })
    }
}

/// How high the lowest point of a solid is.
fn lowest<T: Float>(solid: &Solid<T>) -> T { solid.at.translation.z - solid.extent(&Vector3::z()) }

impl<T: Float> Default for Foot<T> {
    /// Standing.
    fn default() -> Self { Self { height: T::zero(), velocity: Vector3::zeros(), down: true, landed: false, air: T::zero(), highest: T::zero() } }
}

impl<T: Float> Rollout<T> {
    pub fn arena(&self) -> &Arena { &self.of.arena }
    /// The state it begins in, before chance has its say.
    pub fn start(&self) -> &State<T> { &self.of.start }
    /// The joint that each foot hangs on, and nothing for a foot on the body itself.
    pub fn last_joints(&self) -> impl Iterator<Item = Option<usize>> { self.of.feet.iter().map(|foot| foot.link) }

    /// Begins again: a robot and a ground drawn anew, facing anywhere.
    pub fn reset(&mut self, rng: &Rng) -> Result<()> {
        let Nominal { arena: Arena { randomizer, .. }, machine, start, world, .. } = &*self.of;
        let mut body = rng.child(draws::BODY);
        self.world.friction = Some(between(&mut body, randomizer.friction));
        randomizer.draw(machine, &mut self.robot.machine, &mut body)?;

        let mut rng_start = rng.child(draws::START);
        let mut one = |most: f64| T::lit(between(&mut rng_start, [-most, most]));
        let yaw = one(core::f64::consts::PI);
        let mut state = start.clone();
        state.pose = Transform3::new(Rotation::from_scaled_axis(Vector3::z() * yaw), Vector3::zeros()) * state.pose;
        let (x, y) = (one(0.5), one(0.5));
        let at = &mut state.pose.translation;
        (at.x, at.y) = (at.x + x, at.y + y);
        let ground = world.ground_at(&Point2::new(at.x, at.y)).0;
        at.z += ground;
        state.twist = Twist3 { linear: Vector3::from_fn(|_, _| one(0.2)), angular: Vector3::from_fn(|_, _| one(0.5)) };
        self.robot.restart(&state)?;

        self.feet.fill(Foot::default());
        self.draws = rng.child(draws::PUSHES);
        (self.push, self.pushed) = (Vector3::zeros(), Duration::ZERO);
        self.calm = moment(&mut self.draws, randomizer.push.every);
        Ok(())
    }

    /// Lets the robot's motors hold these positions, for one period of its loop.
    pub fn step(&mut self, positions: impl Iterator<Item = T>) -> Result<()> {
        if let Action::Joints(JointCommand::Targets { positions: targets, .. }) = &mut self.order { (targets.clear(), targets.extend(positions)); }
        self.robot.command(&self.order)?;
        let Arena { step, period, randomizer: Randomizer { push: Pushing { every, speed, time }, .. }, .. } = self.of.arena;
        if self.pushed <= Duration::ZERO { self.push = Vector3::zeros() }
        if speed[1] > 0.0 && self.calm <= Duration::ZERO {
            let (sin, cos) = T::lit(between(&mut self.draws, [0.0, core::f64::consts::TAU])).sin_cos();
            let mass = self.robot.machine.body().mass();
            let force = mass * T::lit(between(&mut self.draws, speed)) / time.as_secs::<T>();
            self.push = Vector3::new(cos, sin, T::zero()) * force;
            self.robot.push(&Shove { force: self.push, time, on: None })?;
            (self.pushed, self.calm) = (time, time + moment(&mut self.draws, every));
        }
        for _ in 0..self.of.steps { self.robot.advance(&self.world, step)?; }
        (self.calm, self.pushed) = (self.calm - period, self.pushed - period);
        self.watch_feet(period.as_secs())
    }

    fn watch_feet(&mut self, dt: T) -> Result<()> {
        let now = self.robot.machine.body().look(&self.robot.motion().state, &mut self.scratch)?;
        let touching = self.robot.feet().map_or(&[][..], |feet| &feet.touching);
        for ((foot, part), &down) in self.feet.iter_mut().zip(&self.of.feet).zip(touching) {
            let (solid, site) = (now.solid(part), Site { link: part.link, place: part.solid.at });
            let height = lowest(&solid) - self.world.ground_at(&solid.at.translation.xy().into()).0;
            let (air, highest) = if foot.down { (T::zero(), T::zero()) } else { (foot.air, foot.highest) };
            *foot = Foot {
                height,
                velocity: solid.at.rotation * now.twist(&site).linear,
                down,
                landed: down && !foot.down,
                air: if down { air } else { air + dt },
                highest: highest.max(height),
            };
        }
        Ok(())
    }

    /// How high its body is above the ground.
    pub fn height(&self) -> T {
        let at = self.robot.state().pose.translation;
        at.z - self.world.ground_at(&Point2::new(at.x, at.y)).0
    }
}
