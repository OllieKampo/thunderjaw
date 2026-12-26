mod cart_pole;
mod pendulum;
mod quadruped_velocity;

pub use cart_pole::{CartPoleEnv, CartPoleTask};
pub use pendulum::{PendulumEnv, PendulumTask};
pub use quadruped_velocity::{Commands, QuadrupedVelocity, QuadrupedVelocityEnv, Rewards, SenseNoise};

use crate::{BatchEnv, Env, Error, Result};
use serde::{Deserialize, Serialize};
use thunderjaw_core::Float;

/// Any of the tasks here, as a file names it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
#[non_exhaustive]
pub enum Task {
    Pendulum(PendulumTask),
    CartPole(CartPoleTask),
    QuadrupedVelocity(Box<QuadrupedVelocity>),
}

impl From<PendulumTask> for Task { fn from(task: PendulumTask) -> Self { Self::Pendulum(task) } }
impl From<CartPoleTask> for Task { fn from(task: CartPoleTask) -> Self { Self::CartPole(task) } }
impl From<QuadrupedVelocity> for Task { fn from(task: QuadrupedVelocity) -> Self { Self::QuadrupedVelocity(Box::new(task)) } }

impl Task {
    /// Many of it at once. The robot's file is read only once.
    pub fn batch<T: Float>(&self, count: usize, seed: u64) -> Result<BatchEnv<Box<dyn Env>>> {
        fn many(one: impl Env + Clone + Sync + 'static, count: usize, seed: u64) -> Result<BatchEnv<Box<dyn Env>>> {
            BatchEnv::new(count, seed, |_| Ok(Box::new(one.clone()) as Box<dyn Env>))
        }
        match self {
            Self::Pendulum(task) => many(task.env::<T>(), count, seed),
            Self::CartPole(task) => many(task.env::<T>(), count, seed),
            Self::QuadrupedVelocity(task) => many(task.env::<T>()?, count, seed),
        }
    }

    pub fn from_toml(text: &str) -> Result<Self> { toml::from_str(text).map_err(|e| Error::Settings(e.to_string())) }
    pub fn to_toml(&self) -> Result<String> { toml::to_string(self).map_err(|e| Error::Settings(e.to_string())) }
}
