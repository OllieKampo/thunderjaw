use crate::randomize::between;
use crate::{Env, Result, Sizes, StepResult};
use serde::{Deserialize, Serialize};
use thunderjaw_core::{Duration, Float, Rng, Vector};
use thunderjaw_sim::{CartPole, Plant};

/// Keep a rod standing on a cart, near the middle of its track. The limits are those of
/// `CartPole-v1` in Gymnasium, but the push can have any strength up to the greatest.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct CartPoleTask {
    pub plant: CartPole,
    pub period: Duration,
    pub episode: Duration,
    /// How far the cart may go, m, and how far the rod may lean, rad.
    pub track: f64,
    pub lean: f64,
}

impl Default for CartPoleTask {
    fn default() -> Self {
        Self { plant: CartPole::default(), period: Duration::from_millis(20), episode: Duration::from_secs(10.0), track: 2.4, lean: 12f64.to_radians() }
    }
}

#[derive(Clone, Debug)]
pub struct CartPoleEnv<T: Float = f64> { task: CartPoleTask, plant: CartPole<T>, state: Vector<T, 4> }

impl CartPoleTask {
    pub fn env<T: Float>(&self) -> CartPoleEnv<T> {
        let CartPole { cart, pole, length, cart_friction, pole_friction, max_force } = self.plant;
        let [cart, pole, length, cart_friction, pole_friction, max_force] = [cart, pole, length, cart_friction, pole_friction, max_force].map(T::lit);
        CartPoleEnv { task: *self, plant: CartPole { cart, pole, length, cart_friction, pole_friction, max_force }, state: Vector::zeros() }
    }
}

impl<T: Float> CartPoleEnv<T> {
    fn show(&self, observation: &mut [f32]) {
        observation.iter_mut().zip(&self.state).for_each(|(seen, v)| *seen = v.to_f64() as f32);
    }
}

impl<T: Float> Env for CartPoleEnv<T> {
    fn sizes(&self) -> Sizes { Sizes { seen: 4, hidden: 0, action: 1 } }
    fn limit(&self) -> u32 { self.task.episode.div_steps(self.task.period) as u32 }

    fn reset(&mut self, seed: u64, observation: &mut [f32]) -> Result<()> {
        let mut rng = Rng::new(seed);
        self.state = Vector::from_fn(|_, _| T::lit(between(&mut rng, [-0.05, 0.05])));
        self.show(observation);
        Ok(())
    }

    /// One action is the share of the greatest push.
    fn step(&mut self, action: &[f32], observation: &mut [f32]) -> Result<StepResult> {
        let push = T::lit(f64::from(action[0].clamp(-1.0, 1.0))) * self.plant.max_force;
        self.state = self.plant.after(&self.state, push, self.task.period);
        self.show(observation);
        let failed = self.state[0].abs() > T::lit(self.task.track) || self.state[1].abs() > T::lit(self.task.lean);
        Ok(StepResult { reward: 1.0, failed })
    }
}
