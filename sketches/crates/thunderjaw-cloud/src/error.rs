use std::fmt;

pub type Result<T, E = Error> = std::result::Result<T, E>;

/// Whatever goes wrong, nothing that was given has changed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Error {
    /// A setting makes no sense.
    Setting(&'static str),
    /// This point, counted from 0, has no place that is a number.
    Point(usize),
    /// The lists of a cloud do not have the same length.
    Cloud(thunderjaw_core::Error),
    /// Point-to-plane needs to know which way the surfaces of the fixed cloud face.
    NoNormals,
    /// The two clouds have no surface in common that is near enough to be the same.
    Apart,
}

impl From<thunderjaw_core::Error> for Error {
    fn from(error: thunderjaw_core::Error) -> Self { Self::Cloud(error) }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Setting(what) => write!(f, "{what}"),
            Self::Point(index) => write!(f, "point {index} has no place: a coordinate is not a number"),
            Self::Cloud(error) => write!(f, "{error}"),
            Self::NoNormals => write!(f, "the fixed cloud has no normals, which point-to-plane needs"),
            Self::Apart => write!(f, "too few points have a partner within the pairing distance"),
        }
    }
}

impl std::error::Error for Error {}

/// `check(size > 0, "…")?`
pub(crate) fn check(sound: bool, otherwise: &'static str) -> Result<()> {
    if sound { Ok(()) } else { Err(Error::Setting(otherwise)) }
}
