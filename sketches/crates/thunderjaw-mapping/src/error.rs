use std::fmt;

pub type Result<T, E = Error> = std::result::Result<T, E>;

/// Whatever goes wrong, the map has not changed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Error {
    /// A setting makes no sense, or a saved map does not.
    Setting(&'static str),
    /// This point, counted from 0, has no place in a map: it is too far off, or not a number.
    Point(usize),
    /// The sensor itself has none.
    Pose,
    /// The lists of a cloud do not have the same length.
    Cloud(thunderjaw_core::Error),
}

impl From<thunderjaw_core::Error> for Error {
    fn from(error: thunderjaw_core::Error) -> Self { Self::Cloud(error) }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Setting(what) => write!(f, "{what}"),
            Self::Point(index) => write!(f, "point {index} has no place in the map: it is too far off, or not a number"),
            Self::Pose => write!(f, "the sensor has no place in the map: its pose is too far off, or not a number"),
            Self::Cloud(error) => write!(f, "{error}"),
        }
    }
}

impl std::error::Error for Error {}

/// `check(size > 0, "…")?`
pub(crate) fn check(sound: bool, otherwise: &'static str) -> Result<()> {
    if sound { Ok(()) } else { Err(Error::Setting(otherwise)) }
}
