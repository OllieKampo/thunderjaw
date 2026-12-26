//! Follows many things that move at once, from detections that do not say which is which.
mod assign;
mod error;
mod models;
mod score;
mod track;
mod tracker;

pub use assign::{Assignment, Costs, Greedy, Hungarian};
pub use error::{Error, Result};
pub use models::TargetModel;
pub use score::Score;
pub use track::{Track, TrackStatus, Tracks};
pub use tracker::Tracker;
pub use thunderjaw_filters::gate;
