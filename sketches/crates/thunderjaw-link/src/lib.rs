//! Drives robots from another program: commands go in, and poses, readings and the truth come out.
//! It needs only core, so the driver of a real robot can speak it too. All numbers travel as `f64`.
//!
//! There is no password and nothing is encrypted. Listen on this machine only, which is the
//! default, or on a network where everyone may drive the robots.

mod error;
mod host;
#[cfg(feature = "mavlink")]
mod mavlink;
mod message;
#[cfg(feature = "sim")]
mod server;
mod session;
mod wire;

pub use error::{Error, Result};
pub use host::{Heard, Host, Rules};
#[cfg(feature = "mavlink")]
pub use mavlink::Bridge;
pub use message::{Ask, Hello, Readings, SCHEMA, Tell, Wants, Welcome};
#[cfg(feature = "sim")]
pub use server::Server;
pub use session::Session;
pub use wire::{LARGEST, Wire};

/// Where a `Host` listens and a `Session` looks if nobody says otherwise: this machine only.
pub const ADDRESS: &str = "127.0.0.1:7447";
