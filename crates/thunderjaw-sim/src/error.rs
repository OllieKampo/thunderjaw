//! What can go wrong in this crate, in one type.

use crate::SolidId;
use std::fmt;
use thunderjaw_core::{Duration, Float, RobotId, Time};

/// What a function of this crate gives when it can fail.
pub type Result<T, E = Error> = std::result::Result<T, E>;

/// Why something was refused. As text, each says what was received and what
/// is valid.
///
/// ```
/// use thunderjaw_sim::Error;
///
/// let error = Error::NotABand { low: 1.0, high: 0.05 };
/// assert_eq!(
///     error.to_string(),
///     "a band is two finite heights with the lower one first, and these are 1 and 0.05"
/// );
/// ```
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum Error {
    /// A value of a shared type makes no sense, or a number is not finite.
    Core(thunderjaw_core::Error),
    /// A ray was given a direction without a length.
    NoDirection,
    /// A ray was given a range that is NaN or below zero.
    NotARange {
        /// What it is, in metres.
        range: f64,
    },
    /// Two heights are not finite, or the first is not below the second.
    NotABand {
        /// What was given for the lower one, in metres.
        low: f64,
        /// What was given for the higher one.
        high: f64,
    },
    /// A body was to go so far in one step that what it meets on the way is
    /// not looked for.
    TooFar {
        /// How far it was to go, in metres.
        far: f64,
        /// How far a body of its width may go.
        most: f64,
    },
    /// A step does not go forward in time.
    NotAStep {
        /// How long it is.
        step: Duration,
    },
    /// Something was told to do what it has no way to do.
    CannotObey {
        /// What was told, such as `a car`.
        who: &'static str,
        /// What it cannot do, such as `go sideways`.
        what: &'static str,
    },
    /// An order is for a robot that is not there.
    NoSuchRobot {
        /// The robot's place.
        robot: RobotId,
        /// How many there are.
        count: usize,
    },
    /// A robot starts where something solid is.
    StartsInside {
        /// What it is in. This is [`SolidId::GROUND`] for the floor.
        solid: SolidId,
    },
    /// A robot was added to as many as a [`RobotId`] can tell apart.
    TooManyRobots,
    /// A sensor is to read at a rate that is more than 5% off every rate that
    /// fits the step.
    NotARate {
        /// How many times a second.
        hz: f64,
        /// The nearest rate below it that fits.
        below: f64,
        /// The nearest one above. None if it is above one reading a step.
        above: Option<f64>,
    },
    /// A sensor of the whole robot was given a place on it.
    HasNoPlace,
    /// A sensor was mounted beside as many as a report can tell apart.
    TooManySensors,
    /// Something is to end at an earlier time than that at which it begins.
    EndsBeforeItBegins {
        /// When it is to begin.
        from: Time,
        /// When it is to end.
        to: Time,
    },
    /// A step failed before this one, so some robots moved and others did
    /// not.
    StoppedHalfway,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Core(error) => error.fmt(f),
            Self::NoDirection => write!(
                f,
                "the direction of a ray may have any length but zero, and this one's is zero"
            ),
            Self::NotARange { range } => write!(
                f,
                "a ray looks zero metres far or more, without an end too, and this one {range}"
            ),
            Self::NotABand { low, high } => write!(
                f,
                "a band is two finite heights with the lower one first, and these are {low} \
                 and {high}"
            ),
            Self::TooFar { far, most } => write!(
                f,
                "a body of this width may go up to {most} m in one step, and this one was to \
                 go {far} m"
            ),
            Self::NotAStep { step } => write!(
                f,
                "a step takes some time, one nanosecond or more, and not {} s",
                step.as_secs::<f64>()
            ),
            Self::CannotObey { who, what } => write!(f, "{who} cannot {what}"),
            Self::NoSuchRobot { robot, count } => write!(
                f,
                "there is no robot {}: there are {count}, counted from 0",
                robot.0
            ),
            Self::StartsInside {
                solid: SolidId::GROUND,
            } => write!(
                f,
                "a robot starts on the floor or above it, and this one reaches below it"
            ),
            Self::StartsInside { solid } => write!(
                f,
                "a robot starts where nothing is, and this one is in solid {}",
                solid.as_u32()
            ),
            Self::TooManyRobots => write!(f, "a simulation holds up to 65,536 robots"),
            Self::NotARate { hz, below, above } => {
                write!(
                    f,
                    "a sensor reads every so many whole steps, so at {below} Hz "
                )?;
                match above {
                    Some(above) => write!(f, "or {above} Hz, and {hz} Hz is not near to either"),
                    None => write!(f, "at the most, and {hz} Hz is more"),
                }
            }
            Self::HasNoPlace => write!(
                f,
                "this sensor is of the whole robot, so it is mounted with the identity and not \
                 at a place on it"
            ),
            Self::TooManySensors => write!(f, "a simulation holds up to 65,536 sensors"),
            Self::EndsBeforeItBegins { from, to } => {
                let seconds = |time: &Time| (*time - Time::ZERO).as_secs::<f64>();
                write!(
                    f,
                    "what begins at {} s ends at that time or later, and not at {} s",
                    seconds(from),
                    seconds(to)
                )
            }
            Self::StoppedHalfway => write!(
                f,
                "an earlier step failed half way, so this simulation cannot go on: make a new one"
            ),
        }
    }
}

impl std::error::Error for Error {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        // Its text is this error's own, so there is nothing behind it.
        None
    }
}

impl From<thunderjaw_core::Error> for Error {
    fn from(error: thunderjaw_core::Error) -> Self {
        Self::Core(error)
    }
}

/// Refuses NaN and infinity, and says where it was.
pub(crate) fn finite<T: Float>(part: &'static str, numbers: &[T]) -> Result<()> {
    match numbers.iter().position(|value| !value.is_finite()) {
        None => Ok(()),
        Some(place) => Err(Error::Core(thunderjaw_core::Error::NotFinite {
            part,
            place: place + 1,
            value: numbers[place].to_f64(),
        })),
    }
}

/// Refuses a finite number that cannot be where it is, and says where it was.
pub(crate) fn possible<T: Float>(
    part: &'static str,
    numbers: &[T],
    can_be: impl Fn(T) -> bool,
    valid: &'static str,
) -> Result<()> {
    let wrong = |&value: &T| value.is_finite() && !can_be(value);
    match numbers.iter().position(wrong) {
        None => Ok(()),
        Some(place) => Err(Error::Core(thunderjaw_core::Error::OutOfRange {
            part,
            place: place + 1,
            value: numbers[place].to_f64(),
            valid,
        })),
    }
}

/// Refuses a setting that is not finite, or not above zero.
pub(crate) fn above_zero<T: Float>(part: &'static str, number: T) -> Result<()> {
    finite(part, &[number])?;
    possible(part, &[number], |number| number > T::zero(), "above zero")
}

/// Refuses a setting that is not finite, or below zero.
pub(crate) fn zero_or_more<T: Float>(part: &'static str, number: T) -> Result<()> {
    finite(part, &[number])?;
    possible(
        part,
        &[number],
        |number| number >= T::zero(),
        "zero or more",
    )
}
