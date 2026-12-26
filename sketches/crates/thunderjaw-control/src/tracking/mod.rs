use crate::Result;
use thunderjaw_core::{Duration, Float, Transform3, VelocityCommand};

mod following;
mod pure_pursuit;
mod stanley;
pub use following::{Following, Place};
pub use pure_pursuit::PurePursuit;
pub use stanley::Stanley;

/// Keeps a robot on its path. The tracker holds settings only, and what changes on the way is in
/// `Following`. The path says how fast to go, so a tracker only steers.
pub trait Tracker<T: Float = f64>: Send + Sync {
    /// What to do for the next `dt`, for a robot at `pose`. At the end of the path it stops.
    fn step(&self, way: &mut Following<T>, pose: &Transform3<T>, dt: Duration) -> Result<VelocityCommand<T>>;
}
