//! Worlds to learn in, many at once.
//!
//! ```
//! use thunderjaw_gym::{BatchEnv, CartPoleTask};
//!
//! let mut batch = BatchEnv::new(64, 7, |_| Ok(CartPoleTask::default().env::<f32>()))?;
//! let mut rows = batch.rows();
//! batch.reset(&mut rows.observations)?;
//! let actions = vec![0.1; 64];
//! for _ in 0..100 { batch.step(&actions, rows.each())? }
//!
//! let tally = batch.take_tally();
//! assert!(tally.failed > 0 && tally.length < 100.0); // nobody holds the poles up yet
//! # Ok::<(), thunderjaw_gym::Error>(())
//! ```
mod arena;
mod batch;
mod env;
mod error;
mod policy;
mod randomize;
mod robots;
mod task;

pub use arena::{Arena, Foot, Rollout};
pub use batch::{BatchEnv, Each, Rows, Tally, Trouble};
pub use env::{Env, Sizes, StepResult};
pub use error::{Error, Result};
pub use policy::{Layer, Policy, PolicyLoop};
pub use randomize::{Pushing, Randomizer};
pub use robots::{Field, RobotEnv};
pub use task::*;
