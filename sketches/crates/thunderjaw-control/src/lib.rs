//! Controllers that hold a system where it should be, and trackers that keep a robot on its path.
#![no_std]
#[cfg(feature = "alloc")]
extern crate alloc;

#[cfg(feature = "alloc")]
pub mod dynamic;
mod error;
mod linear;
mod lqr;
mod pid;
mod riccati;
#[cfg(feature = "alloc")]
mod tracking;

pub use error::{Error, Result};
pub use linear::Linear;
pub use lqr::{Lqr, price};
pub use pid::{Pid, PidState};
#[cfg(feature = "alloc")]
pub use tracking::{Following, Place, PurePursuit, Stanley, Tracker};
