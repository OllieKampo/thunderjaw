use std::fmt;

pub type Result<T, E = Error> = std::result::Result<T, E>;

/// Whatever goes wrong, the tracks are left as they were.
#[derive(Debug)]
#[non_exhaustive]
pub enum Error {
    /// The detections are older than the ones before them.
    Backwards,
    /// A setting of the tracker makes no sense.
    Setting(&'static str),
    /// The place or the covariance of this one, counted from 0, makes no sense.
    Detection(usize),
    /// The filter of a track could not go on.
    Filter(thunderjaw_filters::Error),
}

impl From<thunderjaw_filters::Error> for Error {
    fn from(error: thunderjaw_filters::Error) -> Self { Self::Filter(error) }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Backwards => write!(f, "the detections are older than the ones before them"),
            Self::Setting(what) => write!(f, "{what}"),
            Self::Detection(index) => write!(f, "detection {index} has no sound place and covariance"),
            Self::Filter(error) => write!(f, "{error}"),
        }
    }
}

impl std::error::Error for Error {}
