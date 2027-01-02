//! What the app's window runs behind it. Nothing here knows of a window, so
//! all of it is tested without one.
//!
//! - [`Live`] plays a scenario by the real time that it is told has gone,
//!   takes [`Command`](thunderjaw_core::Command)s for the clock and for the
//!   robots that a person drives, and gives a [`Frame`]. The simulator makes
//!   the steps and says how many are due.
//! - [`Change`] is what a person sets while it goes.
//! - [`Past`] plays a run back from its log, from any moment, and gives the same
//!   frames.
//! - [`Tape`] holds the log of the run, and makes a recording of it.
//! - [`Stage`] is what stands still meanwhile, and goes to the window first.
//!   It goes once more when something of it is new.
//! - [`Frame`] packs what is drawn and what is read at one moment into bytes,
//!   and the front end in `apps/ui` takes them apart again.
//! - [`Library`] lists what can be opened: the examples, a folder of the
//!   person's own, the recordings and what was opened last.
//! - [`Feed`] says which [`Message`] goes to the window and when, so that none
//!   pile up in front of a slow one.

mod ahead;
mod compare;
mod fact;
mod feed;
mod flow;
mod frame;
mod hand;
mod keys;
mod library;
mod live;
mod past;
mod plot;
mod setting;
mod stage;
mod tape;
mod watch;
mod written;

pub use compare::{Compared, Outcome};
pub use fact::Fact;
pub use feed::{Feed, Message, Show};
pub use frame::{Frame, Judged, Moving, Read, State, Values};
pub use keys::Keys;
pub use library::{
    Ending, File, Folder, Library, List, Listed, Lists, RECORDING, Recent, Recorded, SCENARIO,
    is_recording, save_scenario, since_1970,
};
pub use live::Live;
pub use past::{Jump, Mark, Past};
pub use plot::{Kind, Plot, Plotted, Spot};
pub use setting::{Change, Range};
pub use stage::{Condition, Decided, Driver, Line, Part, Recording, Robot, Sensor, Stage};
pub use tape::Tape;
pub use watch::{Event, Scan};
pub use written::Written;
