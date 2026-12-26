//! Robots, sensors and worlds that behave the same on every run.

mod check;
mod clock;
#[cfg(feature = "dynamics")]
mod contact;
mod error;
#[cfg(feature = "mcap")]
pub mod mcap;
mod generate;
mod geom;
mod gait;
#[cfg(feature = "dynamics")]
mod lockstep;
mod mover;
mod plant;
mod robot;
mod record;
mod route;
mod run;
mod scenario;
mod sensor;
mod simulation;
mod target;
mod terrain;
mod world;

pub use check::{Check, CheckResult, Measure, Verdict, When};
pub use clock::{Clock, Pacer};
pub use error::{Error, Result};
pub use gait::{Fall, Gait, GaitReport, GaitWatch};
pub use generate::{Generated, Place, WorldGen};
#[cfg(feature = "dynamics")]
pub use lockstep::{Apart, ControlLoop, Kept, Lockstep, RobotLog, Senses};
pub use mover::{Figure, Mover};
pub use plant::{CartPole, Pendulum, Plant, Standing};
pub use robot::*;
pub use record::{Difference, Entry, Header, Keep, LogWriter, Replay, Truth, What};
pub use route::Route;
pub use run::Run;
pub use scenario::*;
pub use sensor::*;
pub use simulation::{Collision, SensorId, Simulation, Report};
pub use target::{Target, TargetMotion};
pub use thunderjaw_core::{Shape, Solid, SolidId};
pub use terrain::Terrain;
pub use world::{Patch, RayHit, Touch, World};
