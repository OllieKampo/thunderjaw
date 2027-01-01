//! What the app's window runs behind it. Nothing here knows of a window, so
//! all of it is tested without one.
//!
//! - [`Live`] plays a scenario by the real time that it is told has gone,
//!   takes [`Command`](thunderjaw_core::Command)s for the clock and gives a
//!   [`Frame`]. The simulator makes the steps and says how many are due.
//! - [`Tape`] holds the log of the run, and makes a recording of it.
//! - [`Frame`] packs what is drawn and what is read into bytes, and the front
//!   end in `apps/ui` takes them apart again.
//! - [`Feed`] says which frame goes to the window and when, so that none pile
//!   up in front of a slow one.

mod feed;
mod flow;
mod frame;
mod live;
mod tape;

pub use feed::Feed;
pub use frame::Frame;
pub use live::Live;
pub use tape::Tape;
pub use thunderjaw_sim::Scenario;
