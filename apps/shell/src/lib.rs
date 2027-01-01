//! What the app's window runs behind it. Nothing here knows of a window, so
//! all of it is tested without one.
//!
//! - [`Run`] steps a scene by the real time that it is told has gone, takes
//!   [`Command`](thunderjaw_core::Command)s and gives a [`Frame`].
//! - [`Frame`] packs what is drawn and what is read into bytes, and the front
//!   end in `apps/ui` takes them apart again.
//! - [`Feed`] says which frame goes to the window and when, so that none pile
//!   up in front of a slow one.
//!
//! Until there is a simulator, [`StandIn`] is the scene, and [`Pace`] and what
//! [`Run`] does with the clock's commands stand in for the simulator's `Clock`
//! and `Pacer` (`docs/sim.md`), which another program than the app needs too.

mod feed;
mod flow;
mod frame;
mod pace;
mod run;
mod stand_in;

pub use feed::Feed;
pub use frame::Frame;
pub use pace::Pace;
pub use run::{Refused, Run};
pub use stand_in::StandIn;
