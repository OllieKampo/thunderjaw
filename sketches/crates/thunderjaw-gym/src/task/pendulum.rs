use crate::randomize::between;
use crate::{Env, Result, Sizes, StepResult};
use serde::{Deserialize, Serialize};
use thunderjaw_core::{Duration, Float, Rng, Vector, wrap_angle};
use thunderjaw_sim::{Pendulum, Plant};

/// Swing a rod up and hold it there, with a motor too weak to lift it in one go. The numbers are
/// those of `Pendulum-v1` in Gymnasium.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct PendulumTask {
    pub plant: Pendulum,
    pub period: Duration,
    pub episode: Duration,
}

impl Default for PendulumTask {
    fn default() -> Self {
        Self { plant: Pendulum { max_torque: 2.0, ..Pendulum::default() }, period: Duration::from_millis(50), episode: Duration::from_secs(10.0) }
    }
}

#[derive(Clone, Debug)]
pub struct PendulumEnv<T: Float = f64> { task: PendulumTask, plant: Pendulum<T>, state: Vector<T, 2> }

impl PendulumTask {
    pub fn env<T: Float>(&self) -> PendulumEnv<T> {
        let Pendulum { mass, length, friction, max_torque } = self.plant;
        let [mass, length, friction, max_torque] = [mass, length, friction, max_torque].map(T::lit);
        PendulumEnv { task: *self, plant: Pendulum { mass, length, friction, max_torque }, state: Vector::zeros() }
    }
}

impl<T: Float> PendulumEnv<T> {
    fn show(&self, observation: &mut [f32]) {
        let (sin, cos) = self.state[0].sin_cos();
        observation.copy_from_slice(&[cos, sin, self.state[1]].map(|v| v.to_f64() as f32));
    }
}

impl<T: Float> Env for PendulumEnv<T> {
    fn sizes(&self) -> Sizes { Sizes { seen: 3, hidden: 0, action: 1 } }
    fn limit(&self) -> u32 { self.task.episode.div_steps(self.task.period) as u32 }

    fn reset(&mut self, seed: u64, observation: &mut [f32]) -> Result<()> {
        let mut rng = Rng::new(seed);
        self.state = Vector::from([core::f64::consts::PI, 1.0].map(|most| T::lit(between(&mut rng, [-most, most]))));
        self.show(observation);
        Ok(())
    }

    /// One action is the share of the motor's torque.
    fn step(&mut self, action: &[f32], observation: &mut [f32]) -> Result<StepResult> {
        let push = T::lit(f64::from(action[0].clamp(-1.0, 1.0))) * self.plant.max_torque;
        let off = wrap_angle(self.state[0]);
        let cost = off * off + self.state[1] * self.state[1] * T::lit(0.1) + push * push * T::lit(0.001);
        self.state = self.plant.after(&self.state, push, self.task.period);
        self.show(observation);
        Ok(StepResult { reward: -cost.to_f64() as f32, failed: false })
    }
}
