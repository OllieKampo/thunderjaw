use std::fmt;

pub type Result<T, E = Error> = std::result::Result<T, E>;

/// Whatever goes wrong, nothing has changed.
#[derive(Debug)]
#[non_exhaustive]
pub enum Error {
    /// A setting makes no sense.
    Setting(&'static str),
    /// An edge leads to a pose that is not in the graph, or from a pose to itself.
    Edge(usize),
    /// Nothing holds this pose in place: no chain of edges ties it to the first one, or they all
    /// leave one direction open.
    Loose(usize),
    /// A number is infinite, or none at all.
    NotFinite,
    Core(thunderjaw_core::Error),
    Cloud(thunderjaw_cloud::Error),
    Map(thunderjaw_mapping::Error),
    Filter(thunderjaw_filters::Error),
}

impl From<thunderjaw_core::Error> for Error {
    fn from(error: thunderjaw_core::Error) -> Self { Self::Core(error) }
}
impl From<thunderjaw_cloud::Error> for Error {
    fn from(error: thunderjaw_cloud::Error) -> Self { Self::Cloud(error) }
}
impl From<thunderjaw_mapping::Error> for Error {
    fn from(error: thunderjaw_mapping::Error) -> Self { Self::Map(error) }
}
impl From<thunderjaw_filters::Error> for Error {
    fn from(error: thunderjaw_filters::Error) -> Self { Self::Filter(error) }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Setting(what) => write!(f, "{what}"),
            Self::Edge(index) => write!(f, "edge {index} does not join two poses of the graph"),
            Self::Loose(pose) => write!(f, "the edges do not hold pose {pose} in place"),
            Self::NotFinite => write!(f, "a number is infinite, or not a number"),
            Self::Core(error) => write!(f, "{error}"),
            Self::Cloud(error) => write!(f, "{error}"),
            Self::Map(error) => write!(f, "{error}"),
            Self::Filter(error) => write!(f, "{error}"),
        }
    }
}

impl std::error::Error for Error {}

/// `check(size > 0, "…")?`
pub(crate) fn check(sound: bool, otherwise: &'static str) -> Result<()> {
    if sound { Ok(()) } else { Err(Error::Setting(otherwise)) }
}
