//! Tries settings of an algorithm in many runs, says which is best, and how sure that is.
//!
//! ```
//! use thunderjaw_lab::{Bayes, Experiment, Goal, Limit, Runner, Setting, Space};
//! # fn main() -> thunderjaw_lab::Result<()> {
//! # let fly = |speed: f64, tilt: f64, seed: u64| (10.0 / speed + tilt + 0.01 * (seed % 7) as f64, if speed * (1.0 + tilt) > 6.0 { 1.0 } else { 0.0 });
//!
//! // One run: a setting and a seed in, scores out.
//! let course = |setting: &Setting, seed: u64| {
//!     let (time, crashes) = fly(setting.real("speed")?, setting.real("tilt")?, seed);
//!     Ok([("time", time), ("crashes", crashes)])
//! };
//! let experiment = Experiment {
//!     limits: vec![Limit::at_most("crashes", 0.0)],
//!     start: Some(Setting::new().with("speed", 2.0).with("tilt", 0.5)),
//!     search: Bayes::default().into(),
//!     seeds: 10,
//!     budget: 400,
//!     ..Experiment::new("slalom", Space::new().real("speed", 1.0, 9.0).log("tilt", 0.01, 1.0), Goal::least("time"))
//! };
//! let results = Runner::default().run(&experiment, &course)?;
//!
//! println!("{}", results.best()?.unwrap().setting);
//! println!("time: {}", results.gain()?.unwrap()); // on seeds that the search never saw
//! # assert!(results.gain()?.unwrap().after < 1.8, "{}", results.gain()?.unwrap());
//! # Ok(())
//! # }
//! ```
mod command;
mod error;
mod experiment;
mod math;
mod objective;
mod record;
mod runner;
#[cfg(feature = "sim")]
mod scenario;
mod score;
pub mod search;
mod setting;
mod space;
mod stats;
mod training;

pub use command::command_line;
pub use error::{Error, Result};
pub use experiment::Experiment;
pub use objective::{Objective, Problem};
pub use runner::{Finished, Results, Runner, Trial};
#[cfg(feature = "sim")]
pub use scenario::InScenario;
pub use score::{Goal, Limit, Mark, Over, Scores, Want};
pub use search::{Bayes, CmaEs, Grid, Halving, Method, Pareto, Random};
pub use setting::{Setting, Value};
pub use space::{Param, Space};
pub use stats::{Acceptance, Comparison, Rule, Summary};
pub use training::{About, Round, Training};
