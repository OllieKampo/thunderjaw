//! What can go wrong in this crate, in one type.

use crate::SolidId;
use std::fmt;
use std::ops::Deref;
use std::path::PathBuf;
use std::sync::Arc;
use thunderjaw_core::{Duration, RobotId, Time};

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
    /// Faults are for a sensor that is not there.
    NoSuchSensor {
        /// The sensor's [`index`](crate::SensorId::index).
        sensor: u16,
        /// How many there are.
        count: usize,
    },
    /// A robot starts where something solid is.
    StartsInside {
        /// What it is in. This is [`SolidId::GROUND`] for the floor.
        solid: SolidId,
    },
    /// A robot, a sensor or a check was given a name that another one has.
    NameIsTaken {
        /// The name, which for a sensor is the whole one.
        name: String,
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
    /// A text is not a scenario. It is not TOML, it has a word that means
    /// nothing there or lacks one that it needs, or a number in it makes no
    /// sense.
    NotAScenario {
        /// The line that shows it, from 1 on, if there is one.
        line: Option<usize>,
        /// What is wrong, with the line itself if there is one.
        reason: String,
    },
    /// A file could not be read or written.
    File {
        /// Which one.
        path: PathBuf,
        /// What kind of trouble it was.
        kind: std::io::ErrorKind,
        /// What the system says of it.
        reason: String,
    },
    /// One part of a scenario makes no sense.
    In {
        /// Which part, such as ``robot `rover` ``.
        place: String,
        /// What is wrong with it.
        error: Box<Error>,
    },
    /// A robot or a sensor was asked for by a name that none has.
    NoSuchName {
        /// What it was to be, such as `robot`.
        kind: &'static str,
        /// The name that was asked for.
        name: String,
        /// The names that there are.
        known: Vec<String>,
    },
    /// A sensor was asked for readings of another type than it gives.
    GivesSomethingElse {
        /// Its name, with its robot's.
        sensor: String,
        /// What it gives.
        gives: &'static str,
        /// What it was asked for.
        asked: &'static str,
    },
    /// A run was to take no time.
    NoTimeToRun {
        /// How long it was to be.
        duration: Duration,
    },
    /// A run or a log was to start with a simulation that has made steps.
    HasBegun {
        /// The time in it.
        time: Time,
    },
    /// An order in a script is from before the start, or from after the last
    /// step begins.
    NeverActs {
        /// When it was to act.
        time: Duration,
        /// When the last step begins.
        last: Duration,
    },
    /// A check has no limit, so it could not fail.
    NoLimit,
    /// Nothing can be within the limits of a check.
    CannotBeMet {
        /// The least that it has to be, or that there can be.
        least: f64,
        /// The most that it may be.
        most: f64,
    },
    /// A run was to make a step after its end.
    IsOver,
    /// A robot on wheels was to start above the floor, or leaning.
    NotOnTheFloor {
        /// Which number of its start it is, such as `z`.
        part: &'static str,
        /// What it is.
        value: f64,
    },
    /// A log was to begin for a run that has one.
    IsRecorded,
    /// A log was given another step than the next one.
    NotTheNextStep {
        /// When that one ends.
        next: Time,
        /// The time that it was given.
        time: Time,
    },
    /// A robot or a sensor was added after a log began.
    JoinedLate {
        /// Its name.
        name: String,
    },
    /// A log could not be written.
    LogNotWritten {
        /// What kind of trouble it was.
        kind: std::io::ErrorKind,
        /// What the system says of it.
        reason: String,
    },
    /// A log could not be read.
    LogNotRead {
        /// What kind of trouble it was.
        kind: std::io::ErrorKind,
        /// What the system says of it.
        reason: String,
    },
    /// Something was to be read as a log and is none.
    NotALog,
    /// A log was cut off before the first thing that can be read.
    EndsTooSoon,
    /// A log was to be run again, and it does not say what was played.
    NoScenario,
    /// A log is in the format of another version.
    OtherLogFormat {
        /// The number of its format.
        format: u32,
        /// The one that this version reads.
        reads: u32,
        /// The version that wrote it, if it says so.
        written_by: Option<String>,
    },
    /// The numbers in a log are of another type than what was asked for.
    OtherNumbers {
        /// Theirs, such as `f32`.
        found: String,
        /// The other one.
        asked: &'static str,
    },
    /// A log was changed after it was written, by a fault of the disk or by
    /// somebody.
    Damaged {
        /// Where, such as `the part that begins at 3 s`.
        part: String,
    },
    /// A robot or a sensor of your own gave an error of its own. Make one with
    /// [`Error::outside`].
    Outside(OutsideError),
}

/// The error of a robot or a sensor that is not of this crate, as it is.
///
/// It lends the error inside, and `downcast_ref` gives that as its own type.
/// Two are equal only if one is a clone of the other, for nobody else knows
/// what makes such errors the same.
#[derive(Clone, Debug)]
pub struct OutsideError(Arc<dyn std::error::Error + Send + Sync>);

impl Deref for OutsideError {
    type Target = dyn std::error::Error + Send + Sync;

    fn deref(&self) -> &Self::Target {
        &*self.0
    }
}

impl PartialEq for OutsideError {
    fn eq(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.0, &other.0)
    }
}

impl Error {
    /// Lets the error of a robot or a sensor of your own through a step. The
    /// program that made the step gets it back as it is.
    ///
    /// ```
    /// use thunderjaw_sim::Error;
    ///
    /// let error = "a hand".parse::<f64>().map_err(Error::outside);
    /// let Err(Error::Outside(inside)) = error else {
    ///     panic!("it is no number");
    /// };
    /// assert_eq!(inside.to_string(), "invalid float literal");
    /// assert!(inside.downcast_ref::<std::num::ParseFloatError>().is_some());
    /// ```
    pub fn outside(error: impl Into<Box<dyn std::error::Error + Send + Sync>>) -> Self {
        Self::Outside(OutsideError(error.into().into()))
    }

    /// The same error, and where in a scenario it is.
    pub(crate) fn within(self, place: String) -> Self {
        let error = Box::new(self);
        Self::In { place, error }
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let seconds = |time: &Time| (*time - Time::ZERO).as_secs::<f64>();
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
            Self::NoSuchSensor { sensor, count } => write!(
                f,
                "there is no sensor {sensor}: there are {count}, counted from 0"
            ),
            Self::StartsInside {
                solid: SolidId::GROUND,
            } => write!(
                f,
                "a robot starts on the floor or above it, and this one reaches below it"
            ),
            Self::StartsInside { solid } => write!(
                f,
                "a robot starts where nothing is, and this one is in the solid with the id {}",
                solid.as_u32()
            ),
            Self::NameIsTaken { name } => write!(
                f,
                "a name stands for one thing alone, and `{name}` is taken"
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
            Self::EndsBeforeItBegins { from, to } => write!(
                f,
                "what begins at {} s ends at that time or later, and not at {} s",
                seconds(from),
                seconds(to)
            ),
            Self::StoppedHalfway => write!(
                f,
                "an earlier step failed half way, so this simulation cannot go on: make a new one"
            ),
            Self::NotAScenario { reason, .. } => f.write_str(reason),
            Self::File { path, reason, .. } => write!(f, "{}: {reason}", path.display()),
            Self::In { place, error } => write!(f, "{place}: {error}"),
            Self::NoSuchName { kind, name, known } => {
                write!(f, "there is no {kind} `{name}`")?;
                match &known[..] {
                    [] => write!(f, ", and no other one either"),
                    [only] => write!(f, ", only `{only}`"),
                    _ if known.len() <= 10 => write!(f, ", only `{}`", known.join("`, `")),
                    _ => write!(
                        f,
                        ", only `{}` and {} more",
                        known[..10].join("`, `"),
                        known.len() - 10
                    ),
                }
            }
            Self::GivesSomethingElse {
                sensor,
                gives,
                asked,
            } => write!(f, "the sensor `{sensor}` gives {gives}, and not {asked}"),
            Self::NoTimeToRun { duration } => write!(
                f,
                "a run takes some time, and not {} s",
                duration.as_secs::<f64>()
            ),
            Self::HasBegun { time } => write!(
                f,
                "a run and its log start before the first step, and this simulation is at {} s",
                seconds(time)
            ),
            Self::NeverActs { time, last } => write!(
                f,
                "an order acts on the first step that begins at its time or later, so from 0 s \
                 to {} s, and never at {} s",
                last.as_secs::<f64>(),
                time.as_secs::<f64>()
            ),
            Self::NoLimit => write!(
                f,
                "it needs a limit, `at_most` or `at_least` or both, and has none"
            ),
            Self::CannotBeMet { least, most } => write!(
                f,
                "it would have to be {least} or more and {most} or less, which nothing is"
            ),
            Self::IsOver => write!(f, "the run is over, so it makes no more steps"),
            Self::NotOnTheFloor { part, value } => write!(
                f,
                "a robot on wheels starts on the floor and upright, so the {part} of its start \
                 is zero, and not {value}"
            ),
            Self::IsRecorded => write!(f, "a run writes one log, and this one has one"),
            Self::NotTheNextStep { next, time } => write!(
                f,
                "a log takes in every step, and the next one ends at {} s, not at {} s",
                seconds(next),
                seconds(time)
            ),
            Self::JoinedLate { name } => write!(
                f,
                "a log names all robots and sensors as it begins, and `{name}` was added later"
            ),
            Self::LogNotWritten { reason, .. } => write!(f, "the log cannot be written: {reason}"),
            Self::LogNotRead { reason, .. } => write!(f, "the log cannot be read: {reason}"),
            Self::NotALog => write!(f, "this is no log, for it does not begin as one"),
            Self::EndsTooSoon => write!(
                f,
                "the log was cut off before its first step, so there is nothing to read"
            ),
            Self::NoScenario => write!(
                f,
                "the log has no scenario, so there is nothing to run again"
            ),
            Self::OtherLogFormat {
                format,
                reads,
                written_by,
            } => {
                write!(f, "the log has the format {format}, ")?;
                if let Some(version) = written_by {
                    write!(f, "of Thunderjaw {version}, ")?;
                }
                write!(f, "and this version reads {reads}")
            }
            Self::OtherNumbers { found, asked } => write!(
                f,
                "the numbers in the log are {found}, and it was to be read as {asked}"
            ),
            Self::Damaged { part } => write!(f, "the log was damaged in {part}"),
            Self::Outside(OutsideError(error)) => write!(f, "{error}"),
        }
    }
}

impl std::error::Error for Error {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        // The text of an error inside is this error's own, so what comes next
        // is what lies behind that one.
        match self {
            Self::Outside(error) => error.source(),
            Self::In { error, .. } => error.source(),
            _ => None,
        }
    }
}

impl From<thunderjaw_core::Error> for Error {
    fn from(error: thunderjaw_core::Error) -> Self {
        Self::Core(error)
    }
}

#[cfg(test)]
mod tests {
    use super::Error;
    use std::error::Error as _;
    use std::num::ParseFloatError;

    /// An error of somebody's own, with the one that led to it.
    #[derive(Debug)]
    struct NoSpeed(ParseFloatError);

    impl std::fmt::Display for NoSpeed {
        fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            write!(f, "the motor gives no speed")
        }
    }

    impl std::error::Error for NoSpeed {
        fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
            Some(&self.0)
        }
    }

    #[test]
    fn what_led_to_an_error_is_told_wherever_it_happened() {
        let behind = "a hand".parse::<f64>().expect_err("it is no number");
        let error = Error::outside(NoSpeed(behind)).within("the robot rover".to_owned());
        assert_eq!(
            error.to_string(),
            "the robot rover: the motor gives no speed"
        );
        let source = error.source().map(ToString::to_string);
        assert_eq!(source.as_deref(), Some("invalid float literal"));
        assert!(Error::EndsTooSoon.source().is_none());
    }
}
