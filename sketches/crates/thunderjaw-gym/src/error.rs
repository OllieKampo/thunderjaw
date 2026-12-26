use std::fmt;

pub type Result<T, E = Error> = std::result::Result<T, E>;

#[derive(Debug)]
#[non_exhaustive]
pub enum Error {
    Sim(thunderjaw_sim::Error),
    Dynamics(thunderjaw_dynamics::Error),
    /// An array that does not have a number for everything.
    WrongSize { what: &'static str, given: usize, wanted: usize },
    /// An action that is not a number. No environment has moved.
    BadAction { env: usize },
    /// Settings that make no sense, in words.
    Settings(String),
    /// A file that does not hold a trained robot, in words.
    NotAPolicy(String),
    File(std::io::Error),
}

impl From<thunderjaw_sim::Error> for Error {
    fn from(error: thunderjaw_sim::Error) -> Self { Self::Sim(error) }
}
impl From<thunderjaw_dynamics::Error> for Error {
    fn from(error: thunderjaw_dynamics::Error) -> Self { Self::Dynamics(error) }
}
impl From<std::io::Error> for Error {
    fn from(error: std::io::Error) -> Self { Self::File(error) }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Sim(error) => write!(f, "{error}"),
            Self::Dynamics(error) => write!(f, "{error}"),
            Self::WrongSize { what, given, wanted } => write!(f, "expected {wanted} {what}, and not {given}"),
            Self::BadAction { env } => write!(f, "the action for environment {env} is not a number"),
            Self::Settings(what) | Self::NotAPolicy(what) => write!(f, "{what}"),
            Self::File(error) => write!(f, "{error}"),
        }
    }
}

impl std::error::Error for Error {}

pub(crate) fn fits(what: &'static str, given: usize, wanted: usize) -> Result<()> {
    if given == wanted { Ok(()) } else { Err(Error::WrongSize { what, given, wanted }) }
}
