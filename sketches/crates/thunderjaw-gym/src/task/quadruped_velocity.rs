use crate::arena::{Arena, Rollout, draws};
use crate::randomize::between;
use crate::{Env, Error, Result, Sizes, StepResult};
use serde::{Deserialize, Serialize};
use std::sync::Arc;
use thunderjaw_core::{Duration, Float, Rng, Vector3, VelocityCommand};
use thunderjaw_sim::{Dynamic, Gait, Robot as _};

/// Walk as fast and turn as fast as asked. What is paid for, and what is seen, follows the Go1's
/// joystick task in MuJoCo Playground, Zakka et al. (2025).
///
/// The robot sees its gyro, which way is up, its joints, what it last did and what is asked of it.
/// It does not see its own speed, which no sensor on it can read.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct QuadrupedVelocity {
    #[serde(default = "episode")]
    pub episode: Duration,
    /// How far an action of 1 moves a joint from where it is in the stance, rad.
    #[serde(default = "reach")]
    pub reach: f64,
    /// What counts as a fall. The gait measures use the same rule.
    #[serde(default)]
    pub fall: Gait,
    #[serde(default)]
    pub commands: Commands,
    #[serde(default)]
    pub noise: SenseNoise,
    #[serde(default)]
    pub rewards: Rewards,
    pub arena: Arena,
}

fn episode() -> Duration { Duration::from_secs(20.0) }
fn reach() -> f64 { 0.25 }

/// What is asked of it.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Commands {
    /// The fastest, either way: forward and sideways in m/s, and turning in rad/s.
    pub most: [f64; 3],
    /// How often each of them is not zero.
    pub often: [f64; 3],
    /// How long one lasts, on average.
    pub hold: Duration,
}

impl Default for Commands {
    fn default() -> Self { Self { most: [1.0, 0.5, 1.0], often: [0.9, 0.5, 0.5], hold: Duration::from_secs(5.0) } }
}

/// How far off each thing that it senses can be, either way.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct SenseNoise {
    pub gyro: f64,       // rad/s
    pub up: f64,         // a share of 1
    pub positions: f64,  // rad
    pub velocities: f64, // rad/s
}

impl Default for SenseNoise {
    fn default() -> Self { Self { gyro: 0.2, up: 0.05, positions: 0.03, velocities: 1.5 } }
}

macro_rules! rewards {
    ($($(#[$doc:meta])* $name:ident = $usual:literal,)*) => {
        /// What each thing is worth, for every second that it lasts.
        #[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
        #[serde(default, deny_unknown_fields)]
        pub struct Rewards {
            $($(#[$doc])* pub $name: f64,)*
            /// How far off a speed can be and still earn most of its reward, m/s and rad/s.
            pub near: f64,
            /// How high a foot should swing, m.
            pub lift_height: f64,
        }
        impl Default for Rewards {
            fn default() -> Self { Self { $($name: $usual,)* near: 0.5, lift_height: 0.05 } }
        }
        impl Rewards {
            pub const NAMES: &'static [&'static str] = &[$(stringify!($name)),*];
            fn worth(&self) -> [f64; TERMS] { [$(self.$name),*] }
        }
    };
}

const TERMS: usize = 16;

rewards! {
    /// Moving as fast as asked.
    speed = 1.0,
    turn = 0.5,
    /// Going up and down, (m/s)².
    bounce = -0.5,
    /// Rolling and pitching, (rad/s)².
    wobble = -0.05,
    /// Not being level, sine squared.
    lean = -5.0,
    fall = -1.0,
    /// Joints near the stance. The last joint of each leg may go further.
    stance = 0.5,
    /// Joints off the stance while nothing is asked, rad.
    fidget = -1.0,
    /// N·m, of all joints.
    torque = -2e-4,
    /// W.
    power = -1e-3,
    /// How much the action changed, squared.
    jerk = -0.01,
    /// Joints in the last twentieth of their range, rad.
    range = -1.0,
    /// Feet that slide while they are down, (m/s)².
    slip = -0.1,
    /// Feet that move while they are too low or too high.
    clearance = -2.0,
    /// Steps that were too low or too high.
    lift = -0.2,
    /// Seconds in the air beyond a tenth, for each step.
    air = 0.1,
}

#[derive(Clone)]
pub struct QuadrupedVelocityEnv<T: Float = f64> {
    task: Arc<QuadrupedVelocity>,
    rollout: Rollout<T>,
    /// Every joint's place in the stance, and how much it matters to be near it.
    stance: Vec<T>,
    matters: Vec<T>,
    commands: Rng,
    noise: Rng,
    command: VelocityCommand<T>,
    left: Duration, // until it changes
    action: Vec<f32>, // the last one
    sums: [f32; TERMS],
}

impl QuadrupedVelocity {
    /// With a robot whose file has been read, and the usual settings.
    pub fn new(robot: Dynamic) -> Self {
        Self { episode: episode(), reach: reach(), fall: Gait::default(), commands: Commands::default(), noise: SenseNoise::default(), rewards: Rewards::default(), arena: Arena::new(robot) }
    }

    pub fn env<T: Float>(&self) -> Result<QuadrupedVelocityEnv<T>> {
        let rollout = self.arena.open::<T>()?;
        if !rollout.robot.machine.body().is_floating() || rollout.feet.is_empty() {
            return Err(Error::Settings("only a robot with feet, that is not bolted down, can walk".to_owned()));
        }
        let stance = rollout.start().positions.clone();
        let mut matters = vec![T::one(); stance.len()];
        rollout.last_joints().flatten().for_each(|joint| matters[joint] = T::lit(0.1));
        let (none, action) = (Rng::new(0), vec![0.0; stance.len()]);
        Ok(QuadrupedVelocityEnv {
            task: Arc::new(self.clone()), rollout, stance, matters, commands: none.clone(), noise: none,
            command: VelocityCommand::default(), left: Duration::ZERO, action, sums: [0.0; TERMS],
        })
    }
}

impl<T: Float> QuadrupedVelocityEnv<T> {
    pub fn task(&self) -> &QuadrupedVelocity { &self.task }
    pub fn rollout(&self) -> &Rollout<T> { &self.rollout }
    /// What is asked of it now.
    pub fn command(&self) -> VelocityCommand<T> { self.command }

    fn ask(&mut self) {
        let Commands { most, often, hold } = self.task.commands;
        let rng = &mut self.commands;
        let [forward, sideways, turn] = std::array::from_fn(|i| {
            let (wanted, zero) = (between(rng, [-most[i], most[i]]), !rng.happens(often[i]));
            if zero { T::zero() } else { T::lit(wanted) }
        });
        self.command = VelocityCommand { forward, sideways, turn, ..VelocityCommand::default() };
        // Changes that do not know of one another, so that none can be expected.
        let wait = -nalgebra::ComplexField::ln(1.0 - rng.uniform::<f64>());
        self.left = Duration::from_secs(hold.as_secs::<f64>() * wait);
    }

    fn show(&mut self, observation: &mut [f32]) {
        let (state, robot) = (self.rollout.robot.state(), &self.rollout.robot);
        let joints = robot.joints().expect("it has joints");
        let up = state.pose.rotation.inverse() * Vector3::z();
        let mut fill = Fill(observation.iter_mut());
        let SenseNoise { gyro, up: lean, positions, velocities } = self.task.noise;
        let noise = &mut self.noise;
        let mut off = |v: T, most: f64| v + T::lit(between(noise, [-most, most]));
        fill.with(state.twist.angular.iter().map(|&v| off(v, gyro)));
        fill.with(up.iter().map(|&v| off(v, lean)));
        fill.with(joints.positions.iter().zip(&self.stance).map(|(&v, &rest)| off(v - rest, positions)));
        fill.with(joints.velocities.iter().map(|&v| off(v, velocities)));
        fill.with(self.action.iter().copied());
        fill.with([self.command.forward, self.command.sideways, self.command.turn].into_iter());

        // From here on, what only training knows.
        fill.with(state.twist.linear.iter().copied());
        fill.with(state.twist.angular.iter().copied());
        fill.with(up.iter().copied());
        fill.with(joints.positions.iter().zip(&self.stance).map(|(&v, &rest)| v - rest));
        fill.with(joints.velocities.iter().copied());
        fill.with(joints.efforts.iter().copied());
        for foot in &self.rollout.feet {
            fill.with([if foot.down { T::one() } else { T::zero() }, foot.air].into_iter().chain(foot.velocity.iter().copied()));
        }
        fill.with(self.rollout.push.iter().map(|&force| force / self.rollout.robot.machine.body().mass()));
        fill.with([T::lit(self.rollout.world.friction.unwrap_or(0.0))].into_iter());
        debug_assert!(fill.0.next().is_none());
    }
}

struct Fill<'a>(std::slice::IterMut<'a, f32>);
impl Fill<'_> {
    fn with<T: Float>(&mut self, values: impl Iterator<Item = T>) {
        for value in values { *self.0.next().expect("there is room for it") = value.to_f64() as f32 }
    }
}

impl<T: Float> Env for QuadrupedVelocityEnv<T> {
    fn sizes(&self) -> Sizes {
        let (joints, feet) = (self.stance.len(), self.rollout.feet.len());
        Sizes { seen: 9 + 3 * joints, hidden: 13 + 3 * joints + 5 * feet, action: joints }
    }
    fn limit(&self) -> u32 { self.task.episode.div_steps(self.task.arena.period) as u32 }
    fn terms(&self) -> (&'static [&'static str], &[f32]) { (Rewards::NAMES, &self.sums) }

    fn reset(&mut self, seed: u64, observation: &mut [f32]) -> Result<()> {
        let rng = Rng::new(seed);
        self.rollout.reset(&rng)?;
        (self.commands, self.noise) = (rng.child(draws::COMMANDS), rng.child(draws::NOISE));
        self.ask();
        self.action.fill(0.0);
        self.sums = [0.0; TERMS];
        self.show(observation);
        Ok(())
    }

    /// An action is where each joint should go, 0 for its place in the stance.
    fn step(&mut self, action: &[f32], observation: &mut [f32]) -> Result<StepResult> {
        let task = self.task.clone();
        let (reach, period, zero, one) = (T::lit(task.reach), task.arena.period, T::zero(), T::one());
        self.rollout.step(self.stance.iter().zip(action).map(|(&rest, &a)| rest + T::lit(f64::from(a)) * reach))?;

        let robot = &self.rollout.robot;
        let (state, joints, body) = (robot.state(), robot.joints().expect("it has joints"), robot.machine.body());
        let (up, dt) = (state.pose.rotation * Vector3::z(), period.as_secs::<T>());
        let rule = Gait { tilt: T::lit(task.fall.tilt), drop: T::lit(task.fall.drop), ..Gait::default() };
        let failed = rule.judge(up.z, self.rollout.height(), self.rollout.start().pose.translation.z).is_some();

        let asked = self.command;
        let moving = asked != VelocityCommand::default();
        let near = |off: T| (-off / T::lit(task.rewards.near * task.rewards.near)).exp();
        let square = |v: T| v * v;
        let velocity = state.pose.rotation * state.twist.linear;
        let spin = state.pose.rotation * state.twist.angular;
        let sum = |values: &mut dyn Iterator<Item = T>| values.fold(zero, |sum, v| sum + v);
        let off = || joints.positions.iter().zip(&self.stance).map(|(&v, &rest)| v - rest);

        let [mut slip, mut clearance, mut lift, mut air] = [zero; 4];
        let high = T::lit(task.rewards.lift_height);
        for foot in &self.rollout.feet {
            let along = (square(foot.velocity.x) + square(foot.velocity.y)).sqrt();
            clearance += (foot.height - high).abs() * along.sqrt();
            if foot.down && moving { slip += square(along) }
            if foot.landed && moving {
                lift += square(foot.highest / high - one);
                air += foot.air - T::lit(0.1);
            }
        }

        let flag = |on: bool| if on { one } else { zero };
        let values = [
            near(square(asked.forward - state.twist.linear.x) + square(asked.sideways - state.twist.linear.y)),
            near(square(asked.turn - state.twist.angular.z)),
            square(velocity.z),
            square(spin.x) + square(spin.y),
            square(up.x) + square(up.y),
            flag(failed),
            (-sum(&mut off().zip(&self.matters).map(|(v, &matters)| square(v) * matters))).exp(),
            if moving { zero } else { sum(&mut off().map(|v| v.abs())) },
            sum(&mut joints.efforts.iter().map(|&t| t.abs())) + sum(&mut joints.efforts.iter().map(|&t| square(t))).sqrt(),
            sum(&mut joints.efforts.iter().zip(&joints.velocities).map(|(&t, &v)| (t * v).abs())),
            sum(&mut action.iter().zip(&self.action).map(|(&new, &old)| square(T::lit(f64::from(new - old))))),
            sum(&mut body.links().iter().zip(&joints.positions).filter_map(|(link, &p)| {
                let [low, high] = link.joint.range?;
                let soft = T::lit(0.95);
                Some((low * soft - p).max(zero) + (p - high * soft).max(zero))
            })),
            slip, clearance, lift, air,
        ];
        let mut reward = 0.0;
        for ((value, worth), sum) in values.into_iter().zip(task.rewards.worth()).zip(&mut self.sums) {
            let part = (value * T::lit(worth) * dt).to_f64() as f32;
            (reward += part, *sum += part);
        }

        self.action.copy_from_slice(action);
        self.left = self.left - period;
        if self.left <= Duration::ZERO { self.ask() }
        self.show(observation);
        // Never less than nothing, or falling over at once would be the best it could do.
        Ok(StepResult { reward: reward.max(0.0), failed })
    }
}
