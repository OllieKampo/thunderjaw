use crate::{Arena, Env, Result, Rollout, Sizes, StepResult};
use thunderjaw_core::{Float, Rng};
use thunderjaw_sim::Robot as _;

/// A robot in its arena and no task at all: it shows everything there is to know, pays nothing and
/// never fails. For tasks written over whole arrays, such as in NumPy. An action is a target for
/// each joint, in rad.
#[derive(Clone)]
pub struct RobotEnv<T: Float = f64>(pub Rollout<T>);

/// Some of the numbers in an observation, and what they are.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Field { pub name: &'static str, pub start: usize, pub size: usize }

impl Arena {
    pub fn env<T: Float>(&self) -> Result<RobotEnv<T>> { Ok(RobotEnv(self.open()?)) }
}

impl<T: Float> RobotEnv<T> {
    /// Calls `tell` with every field in turn.
    fn fields(&self, mut tell: impl FnMut(&'static str, &mut dyn Iterator<Item = T>)) {
        let Rollout { robot, world, push, feet, .. } = &self.0;
        let (state, joints) = (robot.state(), robot.joints().expect("it has joints"));
        let turn = state.pose.rotation;
        tell("place", &mut state.pose.translation.iter().copied());
        tell("rotation", &mut [turn.w, turn.i, turn.j, turn.k].into_iter());
        tell("linear", &mut state.twist.linear.iter().copied());
        tell("angular", &mut state.twist.angular.iter().copied());
        tell("height", &mut [self.0.height()].into_iter());
        tell("positions", &mut joints.positions.iter().copied());
        tell("velocities", &mut joints.velocities.iter().copied());
        tell("torques", &mut joints.efforts.iter().copied());
        let flag = |on: bool| if on { T::one() } else { T::zero() };
        tell("feet_down", &mut feet.iter().map(|foot| flag(foot.down)));
        tell("feet_landed", &mut feet.iter().map(|foot| flag(foot.landed)));
        tell("feet_height", &mut feet.iter().map(|foot| foot.height));
        tell("feet_highest", &mut feet.iter().map(|foot| foot.highest));
        tell("feet_air", &mut feet.iter().map(|foot| foot.air));
        tell("feet_velocity", &mut feet.iter().flat_map(|foot| foot.velocity.iter().copied()));
        tell("push", &mut push.iter().copied());
        tell("friction", &mut [T::lit(world.friction.unwrap_or(0.0))].into_iter());
    }

    pub fn layout(&self) -> Vec<Field> {
        let (mut all, mut start) = (vec![], 0);
        self.fields(|name, values| {
            let size = values.count();
            all.push(Field { name, start, size });
            start += size;
        });
        all
    }

    fn show(&self, observation: &mut [f32]) {
        let mut into = observation.iter_mut();
        self.fields(|_, values| values.for_each(|v| *into.next().expect("there is room for it") = v.to_f64() as f32));
    }
}

impl<T: Float> Env for RobotEnv<T> {
    fn sizes(&self) -> Sizes {
        let joints = self.0.start().positions.len();
        Sizes { seen: 18 + 3 * joints + 8 * self.0.feet.len(), hidden: 0, action: joints }
    }
    /// Whoever made the task counts.
    fn limit(&self) -> u32 { u32::MAX }

    fn reset(&mut self, seed: u64, observation: &mut [f32]) -> Result<()> {
        self.0.reset(&Rng::new(seed))?;
        self.show(observation);
        Ok(())
    }

    fn step(&mut self, action: &[f32], observation: &mut [f32]) -> Result<StepResult> {
        self.0.step(action.iter().map(|&target| T::lit(f64::from(target))))?;
        self.show(observation);
        Ok(StepResult { reward: 0.0, failed: false })
    }
}
