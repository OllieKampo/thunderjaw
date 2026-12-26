use crate::objective::Problem;
use std::fmt;

pub type Result<T, E = Error> = std::result::Result<T, E>;

#[derive(Debug)]
#[non_exhaustive]
pub enum Error {
    /// The space cannot be searched as it is written.
    Space(String),
    /// A setting does not fit the space, or the type it was read into.
    Setting(String),
    /// A goal or a limit asks for a score that the objective does not give.
    NoSuchScore(String),
    /// This search cannot do that, such as weigh several goals.
    Search(String),
    /// The objective's own mistake, with what it was run on.
    Objective { setting: Box<crate::Setting>, seed: u64, problem: Problem },
    /// The record on disk belongs to another experiment.
    OtherExperiment,
    File(String),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Space(why) | Self::Setting(why) | Self::Search(why) | Self::File(why) => write!(f, "{why}"),
            Self::NoSuchScore(name) => write!(f, "the objective gives no score called {name:?}"),
            Self::Objective { setting, seed, problem } => write!(f, "{problem}, with seed {seed} and {setting}"),
            Self::OtherExperiment => write!(f, "the record belongs to another experiment"),
        }
    }
}
impl std::error::Error for Error {}
