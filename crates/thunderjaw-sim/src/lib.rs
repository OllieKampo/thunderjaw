//! A robot simulator that gives the same run on every platform, to the last
//! bit. So far robots on wheels drive in it, and carry sensors.
//!
//! - A [`Scenario`] is everything that a run starts from, in one text file or
//!   put together in code. It builds the simulation.
//! - A [`World`] holds solids on a flat floor. A ray that is cast into it
//!   gives a [`RayHit`], which names the solid by its [`SolidId`]. Planners
//!   ask it where a robot can go.
//! - A [`Robot`] takes orders and moves. One on wheels is a [`Kinematic`] with
//!   a [`Drive`]: a [`DiffDrive`], an [`Ackermann`] or an [`Omni`], or one of
//!   your own. Its [`BodyState`] is where it truly is.
//! - A [`Sensor`] is mounted on a robot and reads the truth with errors like
//!   those of a real one. So far there are [`WheelOdometry`], an [`Imu`], a
//!   [`Gps`] and a flat lidar, [`Lidar2`]. One of your own gets a [`Scene`] to
//!   look at.
//! - A [`Simulation`] moves the robots through the world, step by step. Each
//!   step gives a [`Report`], with every [`Collision`] that began in it and
//!   what the sensors read.
//! - A [`Clock`] counts the time in whole steps, and a [`Pacer`] says how many
//!   are due for somebody who watches.
//! - A [`Run`] plays a scenario. It follows the script, looks at every
//!   [`Check`] after each step, and ends in a [`Verdict`]. It can write a log
//!   of all that happens, and so can a [`Recorder`] for a simulation alone.
//! - A [`Replay`] reads a log back, from any moment. It also runs it again or
//!   compares it with another, and the [`Comparison`] says where they part.
//! - The program `thunderjaw-run` does all this with a scenario's file, and
//!   answers whether the run passed.
//! - [`Error`] says why something was refused.
//!
//! Lengths are in metres and angles in radians. Z is up, and the floor is at
//! z = 0. With `serde` you can read and write a scenario and its parts, and
//! also what rays and robots met and where robots are.

mod check;
mod clock;
mod error;
mod fingerprint;
mod geom;
mod record;
mod replay;
mod robot;
mod run;
mod scenario;
mod sensor;
mod simulation;
mod world;

pub use check::{Check, CheckResult, Measure, Measured, Standing, Verdict, When};
pub use clock::{Clock, Pacer};
pub use error::{Error, OutsideError, Result};
pub use record::{Header, Keep, Recorder};
pub use replay::{Comparison, Difference, Entry, Replay, What};
pub use robot::{Ackermann, BodyState, DiffDrive, Drive, Kinematic, Limits, Omni, Robot};
pub use run::Run;
pub use scenario::{
    At, Cue, RobotModel, RobotSpec, Scenario, SensorModel, SensorSpec, SolidSpec, WorldSpec,
};
pub use sensor::{Faults, Gps, Imu, Lidar2, OdometryNoise, Outage, WheelOdometry};
pub use sensor::{Scene, Sensor, SensorFrame, SensorId};
pub use simulation::{Collision, Report, Simulation};
pub use world::{RayHit, SolidId, Touch, World};

/// Runs the README's example as a test.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct Readme;
