//! Shared types for every Thunderjaw crate. Types only, no algorithms.
#![no_std]
#[cfg(feature = "alloc")]
extern crate alloc;

mod angles;
mod data;
mod error;
mod frame;
mod grid;
mod math;
mod noise;
mod occupancy;
mod shape;
mod time;
mod transform;

pub use angles::Angles;
pub use data::*;
pub use error::{Error, Result};
pub use frame::{FrameId, Framed, Stamped};
#[cfg(feature = "alloc")]
pub use frame::FrameTree;
pub use grid::{Bounds, CellsBetween, Grid, cells_between};
pub use math::*;
pub use noise::{Gaussian, Rng, square_root};
pub use occupancy::{CellState, Occupancy};
pub use shape::{Shape, Solid, SolidId};
pub use time::{Duration, Time};
pub use transform::{Transform2, Transform3, Twist2, Twist3};
