use crate::{Scores, Setting};

/// Whatever goes wrong in your own code. `?` turns any error into one.
pub type Problem = Box<dyn std::error::Error + Send + Sync>;

/// Something to try settings on: a filter over recorded readings, a scenario, a gait. The same
/// setting and the same seed must give the same scores, and one run knows nothing of another.
pub trait Objective: Sync {
    /// `Err` is for mistakes, and stops the experiment. A run that went badly is a score.
    fn run(&self, setting: &Setting, seed: u64) -> Result<Scores, Problem>;
}

impl<F, S> Objective for F
where
    F: Fn(&Setting, u64) -> Result<S, Problem> + Sync,
    S: Into<Scores>,
{
    fn run(&self, setting: &Setting, seed: u64) -> Result<Scores, Problem> { self(setting, seed).map(Into::into) }
}
