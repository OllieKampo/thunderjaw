//! A robot simulator that gives the same run on every platform, to the last
//! bit. So far it has the world that robots will drive in.
//!
//! - A [`World`] holds solids on a flat floor. A ray that is cast into it
//!   gives a [`RayHit`], which names the solid by its [`SolidId`]. Planners
//!   ask it where a robot can go.
//! - A [`Robot`] takes orders and moves. One on wheels is a [`Kinematic`] with
//!   a [`Drive`]: a [`DiffDrive`], an [`Ackermann`] or an [`Omni`], or one of
//!   your own. It stops where it runs into something, which is a [`Touch`].
//! - A [`Clock`] counts the time in whole steps, and a [`Pacer`] says how many
//!   are due for somebody who watches.
//! - [`Error`] says why something was refused.
//!
//! Lengths are in metres and angles in radians. Z is up, and the floor is at
//! z = 0. The `serde` feature reads and writes what a ray met.

mod clock;
mod error;
mod fingerprint;
mod geom;
mod robot;
mod simulation;
mod world;

pub use clock::{Clock, Pacer};
pub use error::{Error, Result};
pub use robot::{Ackermann, BodyState, DiffDrive, Drive, Kinematic, Limits, Omni, Robot};
pub use simulation::{Collision, Report, Simulation};
pub use world::{RayHit, SolidId, Touch, World};

/// Runs the README's example as a test.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct Readme;
