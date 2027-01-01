//! A robot simulator that gives the same run on every platform, to the last
//! bit. So far robots on wheels drive in it, and carry sensors.
//!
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
//! - [`Error`] says why something was refused.
//!
//! Lengths are in metres and angles in radians. Z is up, and the floor is at
//! z = 0. The `serde` feature reads and writes what rays and robots met, where
//! robots are and the settings of their drives and sensors.

mod clock;
mod error;
mod fingerprint;
mod geom;
mod robot;
mod sensor;
mod simulation;
mod world;

pub use clock::{Clock, Pacer};
pub use error::{Error, Result};
pub use robot::{Ackermann, BodyState, DiffDrive, Drive, Kinematic, Limits, Omni, Robot};
pub use sensor::{Faults, Gps, Imu, Lidar2, OdometryNoise, Outage, WheelOdometry};
pub use sensor::{Scene, Sensor, SensorFrame, SensorId};
pub use simulation::{Collision, Report, Simulation};
pub use world::{RayHit, SolidId, Touch, World};

/// Runs the README's example as a test.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct Readme;
