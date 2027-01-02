//! The same run once more, without the window.

use std::path::Path;
use std::thread::{self, JoinHandle};

use crate::fact;
use serde::Serialize;
use thunderjaw_core::{Duration, Time};
use thunderjaw_sim::{Comparison, Result};

/// What came of running the run again from its log, without the window, or of
/// comparing it with another log.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Compared {
    /// The other log. None if the run was run again.
    pub with: Option<String>,
    /// Whether it was the same.
    pub is: Outcome,
    /// Up to when they are the same, or when they part, in seconds since the
    /// start.
    pub time: f64,
    /// The same as a number of steps. In a recording that is played back, it
    /// is the first moment from there on at which time can stand still.
    pub step: i64,
    /// What is different then, or why they cannot be compared.
    pub why: Option<String>,
    /// The sensors whose readings were not compared, because a program put
    /// them in or the log does not have the readings.
    pub left_out: Vec<String>,
}

/// Whether two runs are the same.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Outcome {
    /// It is still being run again.
    Busy,
    /// They are as far as the log goes, which is not to the end of the run.
    Same,
    /// They are to the end.
    Whole,
    /// They are not.
    Different,
    /// A log cannot be read, or not be run again.
    Failed,
}

/// The run again or another log beside it, on a thread of its own.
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
            found: Compared::busy(None),
        }
    }

    /// Compares by this work, which is of a run with steps of this length, and
    /// with this other log if there is one.
    pub(crate) fn start(
        with: Option<&Path>,
        step: Duration,
        work: impl FnOnce() -> Result<Comparison> + Send + 'static,
    ) -> Self {
        let busy = Compared::busy(with);
        let found = busy.clone();
        let work = move || match work() {
            Ok(comparison) => busy.is(&comparison, step),
            Err(error) => Compared {
                is: Outcome::Failed,
                why: Some(error.to_string()),
                ..busy
            },
        };
        Self {
            work: Some(thread::spawn(work)),
            found,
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
    fn busy(with: Option<&Path>) -> Self {
        Self {
            with: with.map(|path| path.display().to_string()),
            is: Outcome::Busy,
            time: 0.0,
            step: 0,
            why: None,
            left_out: Vec::new(),
        }
    }

    fn is(self, found: &Comparison, step: Duration) -> Self {
        let (is, time) = match found.difference {
            Some(parts) => (Outcome::Different, parts.time),
            None if found.was_cut_off => (Outcome::Same, found.until),
            None => (Outcome::Whole, found.until),
        };
        Self {
            is,
            time: fact::seconds(time),
            step: (time - Time::ZERO).div_steps(step),
            why: found.difference.map(|parts| parts.what.to_string()),
            left_out: found.left_out.clone(),
            ..self
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Tape;
    use crate::written::Origin;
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
        let log = Origin::Memory([tape.bytes(), run.log_rest()].concat().into());
        let step = run.simulation().clock().step();
        let mut again = Again::start(None, step, move || log.open()?.rerun());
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
    fn a_run_is_the_same_as_far_as_it_went() {
        for (steps, is, time) in [
            (0, Outcome::Same, 0.0),
            (1_234, Outcome::Same, 2.468),
            (1_500, Outcome::Whole, 3.0),
        ] {
            let found = compared(Run::new(route()).unwrap(), steps);
            assert_eq!((found.is, found.time), (is, time));
            assert_eq!((found.step, found.why), (steps as i64, None));
        }
    }

    #[test]
    fn a_log_that_is_gone_says_so() {
        let log = Origin::File("nowhere.tjlog".into());
        let path = Path::new("other.tjlog");
        let step = Duration::from_millis(2);
        let mut again = Again::start(Some(path), step, move || log.open()?.rerun());
        again.look(true);
        let Compared { with, is, why, .. } = again.found().clone();
        assert_eq!((with.as_deref(), is), (path.to_str(), Outcome::Failed));
        assert!(why.is_some());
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
        assert_eq!(found.step, 76);
        assert_eq!(found.why.unwrap(), "the robots move in another way");
    }
}
