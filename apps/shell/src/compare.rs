//! The same run once more, without the window.

use std::io::Cursor;
use std::thread::{self, JoinHandle};

use crate::{Tape, fact};
use serde::Serialize;
use thunderjaw_core::Time;
use thunderjaw_sim::{Replay, Result};

/// What came of running the run again from its log, without the window.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Compared {
    /// Whether it was the same.
    pub is: Outcome,
    /// Up to when they are the same, or when they part, in seconds since the
    /// start.
    pub time: f64,
    /// What is different then, or why they cannot be compared.
    pub why: Option<String>,
}

/// Whether two runs are the same.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Outcome {
    /// It is still being run again.
    Busy,
    /// They are as far as the log went. It is written once a second, so that
    /// of a run that still goes ends at its last whole one.
    Same,
    /// They are to the end.
    Whole,
    /// They are not.
    Different,
    /// The log cannot be run again.
    Failed,
}

/// The run again, on a thread of its own.
pub(crate) struct Again {
    /// None before it begins, and once it is done.
    work: Option<JoinHandle<Compared>>,
    found: Compared,
}

impl Again {
    /// Is to begin once the run is where the person has seen it already.
    pub(crate) fn later() -> Self {
        Self {
            work: None,
            found: Compared::new(Outcome::Busy, Time::ZERO, None),
        }
    }

    /// Runs what is on this tape so far.
    pub(crate) fn start(tape: &Tape) -> Self {
        let log = tape.bytes();
        Self {
            work: Some(thread::spawn(move || {
                rerun(log).unwrap_or_else(|error| {
                    Compared::new(Outcome::Failed, Time::ZERO, Some(error.to_string()))
                })
            })),
            ..Self::later()
        }
    }

    pub(crate) fn is_busy(&self) -> bool {
        self.found.is == Outcome::Busy
    }

    /// Whether it has yet to begin.
    pub(crate) fn is_to_come(&self) -> bool {
        self.is_busy() && self.work.is_none()
    }

    /// What is known so far.
    pub(crate) fn found(&self) -> &Compared {
        &self.found
    }

    /// Looks whether it is done, or waits until it is. Says whether that is
    /// news.
    pub(crate) fn look(&mut self, wait: bool) -> bool {
        let done = self.work.take_if(|work| wait || work.is_finished());
        let Some(work) = done else {
            return false;
        };
        self.found = work.join().expect("no step panics");
        true
    }
}

impl Compared {
    fn new(is: Outcome, time: Time, why: Option<String>) -> Self {
        let time = fact::seconds(time);
        Self { is, time, why }
    }
}

fn rerun(log: Vec<u8>) -> Result<Compared> {
    let found = Replay::<_>::open(Cursor::new(log))?.rerun()?;
    Ok(match found.difference {
        Some(parts) => {
            let why = Some(parts.what.to_string());
            Compared::new(Outcome::Different, parts.time, why)
        }
        None if found.was_cut_off && found.until == Time::ZERO => {
            let why = "its log has no step yet, for it is written once a second";
            Compared::new(Outcome::Failed, Time::ZERO, Some(why.to_owned()))
        }
        None if found.was_cut_off => Compared::new(Outcome::Same, found.until, None),
        None => Compared::new(Outcome::Whole, found.until, None),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use thunderjaw_core::Duration;
    use thunderjaw_sim::{Keep, RobotModel, Run, Scenario};

    fn compared(mut run: Run, steps: u64) -> Compared {
        let tape = Tape::default();
        run.record(tape.clone(), Keep::default()).unwrap();
        for _ in 0..steps {
            run.step().unwrap();
        }
        if run.is_over() {
            run.close_log().unwrap();
        }
        let mut again = Again::start(&tape);
        assert_eq!(again.found().is, Outcome::Busy);
        assert!(again.look(true) && !again.is_busy() && !again.look(true));
        again.found().clone()
    }

    fn route() -> Scenario {
        let text = include_str!("../../../scenarios/route.toml");
        let mut scenario = Scenario::from_toml(text).unwrap();
        scenario.script.truncate(1);
        scenario.duration = Duration::from_millis(3_000);
        scenario
    }

    #[test]
    fn a_run_is_the_same_as_far_as_its_log_goes() {
        let found = compared(Run::new(route()).unwrap(), 1_234);
        assert_eq!((found.is, found.time), (Outcome::Same, 2.0));
        let found = compared(Run::new(route()).unwrap(), 1_500);
        assert_eq!((found.is, found.time), (Outcome::Whole, 3.0));
    }

    #[test]
    fn nothing_can_be_said_before_the_log_has_a_step() {
        let found = compared(Run::new(route()).unwrap(), 100);
        assert_eq!(found.is, Outcome::Failed);
        assert!(found.why.unwrap().contains("no step yet"));
    }

    /// A log that says what was played, and has steps of something else.
    #[test]
    fn the_first_step_that_is_another_is_named() {
        let mut other = route();
        let RobotModel::DiffDrive(drive) = &mut other.robots[0].model else {
            unreachable!()
        };
        // It is told to go at 0.5 m/s, and gains 4 mm/s in each step. So the
        // 76th is the first in which it has to go slower.
        drive.limits.speed = 0.301;
        let simulation = other.build().unwrap();
        let run = Run::with_simulation(route(), simulation).unwrap();
        let found = compared(run, 1_000);
        assert_eq!((found.is, found.time), (Outcome::Different, 0.152));
        assert_eq!(found.why.unwrap(), "the robots move in another way");
    }
}
