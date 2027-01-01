//! What the app's window runs behind it. Nothing here knows of a window, so
//! all of it is tested without one.
//!
//! - [`Run`] steps a scene by the real time that it is told has gone, takes
//!   [`Command`](thunderjaw_core::Command)s and gives a [`Frame`].
//! - [`Frame`] packs what is drawn and what is read into bytes, and the front
//!   end in `apps/ui` takes them apart again.
//! - [`Flow`] keeps frames from piling up in front of a slow window.
//!
//! The scene is a [`StandIn`] until the simulator takes its place.

mod flow;
mod frame;
mod pace;
mod run;
mod stand_in;

pub use flow::Flow;
pub use frame::Frame;
pub use pace::Pace;
pub use run::{Refused, Run};
pub use stand_in::StandIn;
