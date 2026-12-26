use std::fmt;

pub type Result<T, E = Error> = std::result::Result<T, E>;

#[derive(Debug)]
#[non_exhaustive]
pub enum Error {
    /// A pose, a goal or a reading holds NaN or infinity.
    NotFinite,
    /// The step goes back in time.
    Backwards,
    /// The goal has a heading, and this robot cannot turn on the spot.
    CannotTurn,
    /// The whereabouts were started with other settings.
    OtherMotion,
    /// Pose fusion with an IMU has to see the robot stand still for half a second first.
    Moving,
    /// An order that is not for a robot that drives, such as one to its joints.
    CannotDo,
    /// Exploring needs a map that says what is unknown.
    NoMap,
    /// The tracker refused.
    Tracker(thunderjaw_control::Error),
    /// The filter refused.
    Filter(thunderjaw_filters::Error),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NotFinite => f.write_str("a pose, a goal or a reading holds NaN or infinity"),
            Self::Backwards => f.write_str("cannot step backwards in time"),
            Self::CannotTurn => f.write_str("the goal has a heading, and this robot cannot turn on the spot"),
            Self::OtherMotion => f.write_str("these whereabouts were started by another kind of pose fusion"),
            Self::Moving => f.write_str("the robot moved before it had stood still for half a second"),
            Self::CannotDo => f.write_str("a pilot cannot carry out this order"),
            Self::NoMap => f.write_str("exploring needs a map that says what is unknown"),
            Self::Tracker(error) => error.fmt(f),
            Self::Filter(error) => error.fmt(f),
        }
    }
}
impl std::error::Error for Error {}
impl From<thunderjaw_control::Error> for Error {
    fn from(error: thunderjaw_control::Error) -> Self { Self::Tracker(error) }
}
impl From<thunderjaw_filters::Error> for Error {
    fn from(error: thunderjaw_filters::Error) -> Self { Self::Filter(error) }
}
