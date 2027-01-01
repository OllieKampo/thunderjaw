//! The shared types every Thunderjaw crate builds on. Types only, no
//! algorithms.
//!
//! - [`Float`] is the number every type is generic over, `f32` or `f64`.
//! - [`Vector`], [`Matrix`], [`Point`] and [`Rotation`] are nalgebra's
//!   types, under the names the rest of Thunderjaw uses.
//! - [`wrap_angle`], [`angle_between`] and [`Angles`] keep angles in
//!   (-π, π], in radians.
//! - [`Transform3`] and [`Transform2`] say where one frame is in another,
//!   in space and in the plane.
//! - [`Twist3`] and [`Twist2`] are small motions of a frame, or velocities.
//! - [`Time`] and [`Duration`] count whole nanoseconds.
//! - [`Rng`] makes every random draw from a seed, and a [`Gaussian`] is a
//!   belief about several numbers, which can be drawn from.
//! - [`FrameId`] is a frame's name as a number. [`Stamped`] says when and in
//!   which frame a value was measured, and [`Framed`] which two frames a
//!   transform joins. `FrameTree` gives the step between any two frames.
//! - [`Odometry`] and [`VelocityCommand`] say how a robot moves and how it
//!   should. `Path` is where it should go.
//! - A [`Command`] is what a robot or the clock is told, by the app, a script
//!   or a program outside.
//! - [`ImuSample`], [`PositionFix`], [`Detection`], `LaserScan`, `DepthImage`
//!   and `PointCloud` are what its sensors give, and a [`TrackedObject`] is
//!   what a tracker makes of them. `JointState` and `JointCommand` are about
//!   its joints. Each has a `validate` that says what is wrong with a value.
//!   A `Reading` is one of any sensor.
//! - [`Occupancy`] is what planners ask a world or a map: whether a place or
//!   a way is free, and how far it is to the nearest obstacle. An
//!   `OccupancyCheck` tests whether the answers of a map fit together.
//! - A [`Solid`] is a simple [`Shape`] and where it is: a wall, or a part of
//!   a robot.
//! - [`Error`] says why something was refused.
//!
//! It builds without the standard library when the `std` feature is off,
//! and without an allocator when `alloc` is off too. The `serde` feature
//! reads and writes the types that hold data, and refuses what is not valid.
#![no_std]

#[cfg(feature = "alloc")]
extern crate alloc;
#[cfg(feature = "std")]
extern crate std;

mod angles;
mod data;
mod error;
mod frame;
mod math;
mod noise;
mod occupancy;
mod shape;
mod time;
mod transform;

pub use angles::{Angles, angle_between, wrap_angle};
pub use data::{Action, ClockCommand, Command, RobotId};
pub use data::{CameraIntrinsics, Detection, ImuNoise, ImuSample, PositionFix};
#[cfg(feature = "alloc")]
pub use data::{DepthImage, JointCommand, JointState, LaserScan, Path, PointCloud};
#[cfg(feature = "alloc")]
pub use data::{Measurement, Reading};
pub use data::{Odometry, TrackId, TrackedObject, VelocityCommand};
pub use error::{Error, Result};

/// What Thunderjaw's other crates check their numbers with, so that all of
/// them refuse the same mistake in the same words. It is no part of what this
/// crate promises, and may change with any release.
#[doc(hidden)]
pub mod checks {
    pub use crate::error::{above_zero, finite, possible, zero_or_more};
}
#[cfg(feature = "alloc")]
pub use frame::FrameTree;
pub use frame::{FrameId, Framed, Stamped};
pub use math::{Float, GRAVITY, Matrix, Point, Point2, Point3, Rotation, Vector, Vector2, Vector3};
/// The nalgebra that Thunderjaw's functions take their vectors and matrices
/// from, so that a user's own code has the same version.
#[doc(no_inline)]
pub use nalgebra;
pub use noise::{Gaussian, Rng};
#[cfg(feature = "alloc")]
pub use occupancy::{BrokenRule, OccupancyCheck, OccupancyReport, OccupancyRule};
pub use occupancy::{CellState, Occupancy};
pub use shape::{Shape, Solid};
pub use time::{Duration, Time};
pub use transform::{Transform2, Transform3, Twist2, Twist3};

/// Runs the README's example as a test.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct Readme;
