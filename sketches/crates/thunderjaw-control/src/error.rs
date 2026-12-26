use core::fmt;

pub type Result<T, E = Error> = core::result::Result<T, E>;

/// Whatever goes wrong in a step, what the controller remembers is left as it was.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Error {
    /// A reading or a model gave NaN or infinity.
    NotFinite,
    /// The step goes back in time.
    Backwards,
    /// A price is not symmetric, or an effort costs nothing.
    BadPrice,
    /// No feedback at these prices brings the system to rest.
    CannotHold,
    /// A path needs two places or more, and a speed at each.
    NotDrivable,
    /// A matrix sized at run time has the wrong number of rows or columns.
    WrongSize,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::NotFinite => "a reading or a model gave NaN or infinity",
            Self::Backwards => "cannot step backwards in time",
            Self::BadPrice => "prices must be symmetric, and every effort must cost something",
            Self::CannotHold => "no feedback at these prices brings the system to rest",
            Self::NotDrivable => "a path needs two places or more, and a speed at each: SpeedLimits::along gives it speeds",
            Self::WrongSize => "a matrix or vector does not fit the others",
        })
    }
}

impl core::error::Error for Error {}
