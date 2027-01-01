//! A scene that time passes in.

use core::fmt;

use crate::{Frame, Pace, StandIn};
use thunderjaw_core::{ClockCommand, Command, Duration, Error, Point3, Time};

/// A scene, its clock, and what the clock was told.
///
/// Real time goes in through [`pass`](Self::pass) and orders through
/// [`tell`](Self::tell), which the simulator and its clock take over. [`frame`](Self::frame) gives what there is to see.
#[derive(Clone, Debug)]
pub struct Run {
    scene: StandIn,
    origin: Point3<f64>,
    pace: Pace,
    step: u64,
    paused: bool,
    changed: bool,
}

/// Why a command was not carried out.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Refused {
    /// The command makes no sense, whoever gets it.
    Invalid(Error),
    /// It asks for a part of a step.
    PartOfAStep {
        /// How far it asked to go.
        asked: Duration,
        /// The length of a step.
        step: Duration,
    },
    /// It is for something that this scene does not have.
    Unknown,
}

impl fmt::Display for Refused {
    fn fmt(&self, to: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Invalid(error) => error.fmt(to),
            Self::PartOfAStep { asked, step } => write!(
                to,
                "time goes ahead by whole steps of {} s, and {} s is none",
                step.as_secs::<f64>(),
                asked.as_secs::<f64>()
            ),
            Self::Unknown => write!(
                to,
                "this scene can be paused, resumed and taken ahead, and nothing else yet"
            ),
        }
    }
}

impl core::error::Error for Refused {}

impl Run {
    /// A scene at its start, which goes on by steps of this length.
    ///
    /// # Panics
    ///
    /// If `step` is not longer than zero.
    pub fn new(scene: StandIn, step: Duration) -> Self {
        Self {
            origin: Frame::origin_near(&scene.middle()),
            scene,
            pace: Pace::new(step),
            step: 0,
            paused: false,
            changed: true,
        }
    }

    /// Notes that this much real time has gone, and makes the steps that are
    /// due. While time stands still, none are, nor are they made up for.
    pub fn pass(&mut self, gone: Duration) {
        if !self.paused {
            let due = self.pace.due(gone);
            self.ahead(due);
        }
    }

    /// Carries out a command, or says why not and changes nothing.
    pub fn tell(&mut self, command: &Command) -> Result<(), Refused> {
        command.validate().map_err(Refused::Invalid)?;
        let Command::Clock(command) = command else {
            return Err(Refused::Unknown);
        };
        match *command {
            ClockCommand::Pause => self.paused = true,
            ClockCommand::Resume => self.paused = false,
            ClockCommand::Advance(asked) => {
                let step = self.pace.step();
                let steps = asked.div_steps(step);
                if step * steps != asked {
                    return Err(Refused::PartOfAStep { asked, step });
                }
                self.ahead(steps.unsigned_abs());
            }
            _ => return Err(Refused::Unknown),
        }
        self.changed = true;
        Ok(())
    }

    /// Makes what there is to see new again, for a window that was opened
    /// anew and has not seen it.
    pub fn show_again(&mut self) {
        self.changed = true;
    }

    /// Whether there is anything new to see since the last frame.
    pub fn changed(&self) -> bool {
        self.changed
    }

    /// What there is to see now, as the frame of this number.
    pub fn frame(&mut self, number: u64) -> Frame<'_> {
        self.changed = false;
        let step_length = self.pace.step();
        // From the count and not by adding up, though in whole nanoseconds
        // both give the same.
        let time = Time::ZERO + step_length * self.step.cast_signed();
        Frame {
            number,
            step: self.step,
            time,
            step_length,
            paused: self.paused,
            origin: self.origin,
            markers: vec![self.scene.world_to_marker(time)],
            points: self.scene.points(),
        }
    }

    fn ahead(&mut self, steps: u64) {
        self.step += steps;
        self.changed |= steps > 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use thunderjaw_core::{Action, RobotId};

    const STEP: Duration = Duration::from_millis(2);

    fn run() -> Run {
        Run::new(StandIn::new(Point3::origin()), STEP)
    }

    fn clock(command: ClockCommand) -> Command {
        Command::Clock(command)
    }

    #[test]
    fn time_passes_as_real_time_does() {
        let mut run = run();
        assert_eq!(run.frame(1).step, 0);
        for _ in 0..60 {
            run.pass(Duration::from_hz(60));
        }
        let frame = run.frame(2);
        assert_eq!(frame.step, 500);
        assert_eq!(frame.time, Time::ZERO + Duration::from_secs(1.0));
        assert_eq!((frame.number, frame.paused), (2, false));
    }

    #[test]
    fn a_pause_holds_and_is_not_made_up_for() {
        let mut run = run();
        run.pass(Duration::from_millis(10));
        run.tell(&clock(ClockCommand::Pause)).unwrap();
        run.pass(Duration::from_secs(5.0));
        let held = run.frame(1);
        assert_eq!((held.step, held.paused), (5, true));
        run.tell(&clock(ClockCommand::Resume)).unwrap();
        run.pass(Duration::from_millis(4));
        let frame = run.frame(2);
        assert_eq!((frame.step, frame.paused), (7, false));
    }

    #[test]
    fn a_single_step_is_one_step_and_time_stands_still_after_it() {
        let mut run = run();
        run.tell(&clock(ClockCommand::Pause)).unwrap();
        run.tell(&clock(ClockCommand::Advance(STEP))).unwrap();
        run.pass(Duration::from_secs(1.0));
        let frame = run.frame(1);
        assert_eq!((frame.step, frame.time), (1, Time::ZERO + STEP));
        assert!(frame.paused);
    }

    #[test]
    fn there_is_something_new_only_after_a_step_or_an_order() {
        let mut run = run();
        assert!(run.changed(), "the first frame is new");
        run.frame(1);
        run.pass(Duration::from_millis(1));
        assert!(!run.changed());
        run.pass(Duration::from_millis(1));
        assert!(run.changed());
        run.frame(2);
        run.tell(&clock(ClockCommand::Pause)).unwrap();
        assert!(run.changed(), "the window must show that time stands still");
        run.frame(3);
        assert!(!run.changed());
        run.show_again();
        assert!(run.changed());
    }

    #[test]
    fn what_it_cannot_do_is_refused_and_changes_nothing() {
        let mut run = run();
        run.frame(1);
        let robot = RobotId(0);
        for (command, why) in [
            (
                clock(ClockCommand::Advance(Duration::from_millis(3))),
                "time goes ahead by whole steps of 0.002 s, and 0.003 s is none",
            ),
            (
                clock(ClockCommand::Advance(Duration::from_millis(-2))),
                "number 1 of `advance` is -0.002, and must be zero or more",
            ),
            (
                clock(ClockCommand::Speed(2.0)),
                "this scene can be paused, resumed and taken ahead, and nothing else yet",
            ),
            (
                Command::Robot {
                    robot,
                    action: Action::Stop,
                },
                "this scene can be paused, resumed and taken ahead, and nothing else yet",
            ),
        ] {
            assert_eq!(run.tell(&command).unwrap_err().to_string(), why);
            assert!(!run.changed());
            assert_eq!(run.frame(1).step, 0);
        }
    }
}
