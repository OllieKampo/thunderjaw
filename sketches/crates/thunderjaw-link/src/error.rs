use core::fmt;
use std::io;

pub type Result<T, E = Error> = core::result::Result<T, E>;

#[derive(Debug)]
#[non_exhaustive]
pub enum Error {
    /// The other end is no Thunderjaw, or something between the two spoils what they say.
    NotALink,
    /// Both ends must be of releases with the same messages.
    OtherSchema { ours: u16, theirs: u16 },
    /// A message that is longer than any may be.
    TooLong(usize),
    /// What the other end said to turn us away.
    Refused(String),
    NoSuchName(String),
    NoSuchRobot(u16),
    /// The message holds NaN, infinity, or a rotation that is none.
    NotFinite,
    /// Only a session that asked for the clock at the start can move it on.
    NotHoldingTheClock,
    /// The run has ended as it should.
    Over,
    /// The connection is gone.
    Lost(io::Error),
    #[cfg(feature = "sim")]
    Sim(thunderjaw_sim::Error),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NotALink => write!(f, "the other end does not speak Thunderjaw's link"),
            Self::OtherSchema { ours, theirs } => write!(f, "the other end speaks version {theirs} of the link and this one speaks {ours}: use the same release on both"),
            Self::TooLong(size) => write!(f, "a message of {size} bytes is longer than any may be"),
            Self::Refused(why) => write!(f, "{why}"),
            Self::NoSuchName(name) => write!(f, "nothing here is called {name}"),
            Self::NoSuchRobot(robot) => write!(f, "there is no robot {robot}"),
            Self::NotFinite => write!(f, "the message holds NaN, infinity, or a rotation that is none"),
            Self::NotHoldingTheClock => write!(f, "this session did not ask to hold the clock as it connected"),
            Self::Over => write!(f, "the run is over"),
            Self::Lost(error) => write!(f, "the connection is gone: {error}"),
            #[cfg(feature = "sim")]
            Self::Sim(error) => error.fmt(f),
        }
    }
}

impl core::error::Error for Error {}

impl From<io::Error> for Error {
    fn from(error: io::Error) -> Self { Self::Lost(error) }
}

#[cfg(feature = "sim")]
impl From<thunderjaw_sim::Error> for Error {
    fn from(error: thunderjaw_sim::Error) -> Self { Self::Sim(error) }
}
