//! What a robot and the clock are told to do, by whoever may tell them: the
//! app's controls, a scenario's script, or a program outside.

#[cfg(feature = "serde")]
use super::stored;
use crate::error::{finite, possible, zero_or_more};
use crate::{Duration, Float, Result, VelocityCommand};

/// Which robot: its place in the scenario, from 0 on.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct RobotId(pub u16);

/// Something to tell a robot or the clock.
///
/// The controls of the app, the script of a scenario and a program outside
/// all say what they want with this one type, so a person can do nothing in
/// the app that a script or a program cannot.
///
/// ```
/// use thunderjaw_core::{Action, ClockCommand, Command, RobotId, VelocityCommand};
///
/// let ahead = VelocityCommand { forward: 0.5, ..Default::default() };
/// let go = Command::Robot { robot: RobotId(0), action: Action::Velocity(ahead) };
/// assert!(go.validate().is_ok());
///
/// // Time cannot run backwards.
/// let back = Command::<f64>::Clock(ClockCommand::Speed(-1.0));
/// assert_eq!(
///     back.validate().unwrap_err().to_string(),
///     "number 1 of `speed` is -1, and must be above zero"
/// );
/// ```
///
/// Later releases add kinds of command, here and in the two types inside. A
/// `match` therefore needs an arm for the rest, which refuses a command that
/// it does not know.
// A log and a message hold the place of a kind in its list and not its name,
// so a new one goes at the end. `tests/data.rs` checks the places.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(bound = "", rename_all = "snake_case", deny_unknown_fields)
)]
#[non_exhaustive]
pub enum Command<T: Float = f64> {
    /// For one robot.
    Robot {
        /// Which one.
        robot: RobotId,
        /// What it should do.
        action: Action<T>,
    },
    /// For the clock, and so for everything there is.
    Clock(ClockCommand),
}

/// What one robot should do, until it is told something else.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(bound = "", rename_all = "snake_case")
)]
#[non_exhaustive]
pub enum Action<T: Float = f64> {
    /// Go this fast.
    Velocity(VelocityCommand<T>),
    /// Come to a halt, and give up whatever it was doing.
    Stop,
}

/// How a simulation's time should pass. A real robot has no such clock.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(rename_all = "snake_case", try_from = "stored::ClockCommand")
)]
#[non_exhaustive]
pub enum ClockCommand {
    /// Time stands still.
    Pause,
    /// Time passes again.
    Resume,
    /// Go this far ahead, also while time stands still. With the length of
    /// one step, it is a single step.
    Advance(Duration),
    /// How many seconds should pass in one real second: 1 is real time, and
    /// 0.5 is half as fast. It does not end a pause.
    Speed(f64),
}

impl<T: Float> Command<T> {
    /// The same command in another number type. What the clock is told has
    /// none.
    pub fn cast<U: Float>(&self) -> Command<U> {
        match self {
            Self::Robot { robot, action } => Command::Robot {
                robot: *robot,
                action: action.cast(),
            },
            Self::Clock(command) => Command::Clock(*command),
        }
    }

    /// Refuses what the [`Action`] or the [`ClockCommand`] in it refuses.
    /// Whether there is such a robot, the command cannot know.
    pub fn validate(&self) -> Result<()> {
        match self {
            Self::Robot { action, .. } => action.validate(),
            Self::Clock(command) => command.validate(),
        }
    }
}

impl<T: Float> Action<T> {
    /// The same action in another number type.
    pub fn cast<U: Float>(&self) -> Action<U> {
        match self {
            Self::Velocity(velocity) => Action::Velocity(velocity.cast()),
            Self::Stop => Action::Stop,
        }
    }

    /// Refuses a number that is not finite. Whether the robot can do it, the
    /// action cannot know.
    pub fn validate(&self) -> Result<()> {
        match self {
            Self::Velocity(velocity) => velocity.validate(),
            Self::Stop => Ok(()),
        }
    }
}

impl ClockCommand {
    /// Refuses to go back in time, and a speed that is not finite or not
    /// above zero. To stand still is to pause.
    pub fn validate(&self) -> Result<()> {
        match self {
            Self::Pause | Self::Resume => Ok(()),
            Self::Advance(by) => zero_or_more("advance", &[by.as_secs::<f64>()]),
            Self::Speed(speed) => {
                finite("speed", &[*speed])?;
                possible("speed", &[*speed], |speed| speed > 0.0, "above zero")
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Error;

    #[test]
    fn a_robot_is_told_only_finite_speeds() {
        fn check<T: Float>() {
            let tell = |forward| Command::Robot {
                robot: RobotId(2),
                action: Action::Velocity(VelocityCommand {
                    forward: T::lit(forward),
                    ..Default::default()
                }),
            };
            assert_eq!(tell(-0.5).validate(), Ok(()));
            for bad in [f64::NAN, f64::INFINITY] {
                match tell(bad).validate() {
                    Err(Error::NotFinite { part, place, .. }) => {
                        assert_eq!((part, place), ("forward", 1));
                    }
                    other => panic!("{other:?}"),
                }
            }
            assert_eq!(Action::<T>::Stop.validate(), Ok(()));
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn time_goes_forward_only() {
        let tell = |command| Command::<f64>::Clock(command).validate();
        let wrong = |part, value, valid| {
            Err(Error::OutOfRange {
                part,
                place: 1,
                value,
                valid,
            })
        };
        assert_eq!(tell(ClockCommand::Pause), Ok(()));
        assert_eq!(tell(ClockCommand::Resume), Ok(()));
        assert_eq!(tell(ClockCommand::Advance(Duration::ZERO)), Ok(()));
        let back = ClockCommand::Advance(Duration::from_nanos(-1));
        assert_eq!(tell(back), wrong("advance", -1e-9, "zero or more"));

        assert_eq!(tell(ClockCommand::Speed(1e-3)), Ok(()));
        for bad in [0.0, -0.0, -2.0] {
            let found = tell(ClockCommand::Speed(bad));
            assert_eq!(found, wrong("speed", bad, "above zero"));
        }
        for bad in [f64::NAN, f64::INFINITY] {
            let found = tell(ClockCommand::Speed(bad));
            assert!(matches!(found, Err(Error::NotFinite { .. })), "{found:?}");
        }
    }
}
