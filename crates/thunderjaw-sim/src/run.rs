//! One run of a scenario, from its first step to its verdict.

use crate::check::{Judge, Standing, Verdict};
use crate::{Error, Keep, Recorder, Report, Result, Scenario, Simulation};
use std::collections::VecDeque;
use std::io::Write;
use thunderjaw_core::{Action, Duration, Float, RobotId, Time};

/// A [`Scenario`] that is played: the simulation, the script that tells its
/// robots what to do, and the checks that it has to pass.
///
/// ```
/// use thunderjaw_sim::{Run, Scenario};
///
/// // Two metres ahead at half a metre a second, and then a stop.
/// let scenario = Scenario::<f64>::from_toml(
///     r#"
///     format = 1
///     duration = 6.0
///
///     [[robots]]
///     name = "rover"
///     model = { diff_drive = {} }
///
///     [[script]]
///     time = 0.0
///     robot = "rover"
///     order = { velocity = { forward = 0.5 } }
///
///     [[script]]
///     time = 4.0
///     robot = "rover"
///     order = "stop"
///
///     [[pass]]
///     name = "gets there"
///     measure = { distance = { robot = "rover", to = [2.0, 0.0, 0.0] } }
///     at_most = 0.01
///
///     [[pass]]
///     name = "touches nothing"
///     measure = { collisions = { robot = "rover" } }
///     at_most = 0
///     "#,
/// )?;
/// let verdict = Run::new(scenario)?.finish()?;
/// assert!(verdict.passed(), "{verdict:?}");
/// # Ok::<(), thunderjaw_sim::Error>(())
/// ```
///
/// A program that drives the robots itself calls [`step`](Self::step), looks
/// at the report and [`send`](Self::send)s its orders, until the run
/// [`is_over`](Self::is_over).
pub struct Run<T: Float = f64> {
    scenario: Scenario<T>,
    simulation: Simulation<T>,
    /// The orders that are still to come, the next one first.
    script: VecDeque<(Time, RobotId, Action<T>)>,
    judge: Judge<T>,
    /// How many steps it takes in all.
    steps: i64,
    log: Option<Recorder<Box<dyn Write + Send>, T>>,
    /// What was noted before the first step, for a log that starts after it.
    first_notes: Vec<(String, T)>,
}

impl<T: Float> Run<T> {
    /// Builds the scenario and looks at all of it before the first step.
    ///
    /// Refused is what [`Scenario::build`] refuses, and with its place in the
    /// script or with its name:
    ///
    /// - a duration that is not above zero;
    /// - a robot that is not there, in the script or in a check;
    /// - an order that its robot has no way to carry out, and one that would
    ///   never act, because it is from before the start or the last step begins
    ///   before it;
    /// - a check without a limit, with one that is not finite, or with limits
    ///   that nothing can meet, such as a distance of at most -1;
    /// - two checks with the same name.
    pub fn new(scenario: Scenario<T>) -> Result<Self> {
        let simulation = scenario.build()?;
        Self::with_simulation(scenario, simulation)
    }

    /// The same with a simulation that [`Scenario::build`] gave, and that got
    /// something since which no file can hold: a robot or a sensor of your
    /// own, which the script and the checks can then name.
    ///
    /// One that has made a step is refused as well.
    pub fn with_simulation(scenario: Scenario<T>, simulation: Simulation<T>) -> Result<Self> {
        let (now, step) = (simulation.clock().now(), simulation.clock().step());
        if now != Time::ZERO {
            return Err(Error::HasBegun { time: now });
        }
        let duration = scenario.duration;
        if duration <= Duration::ZERO {
            return Err(Error::NoTimeToRun { duration });
        }
        // The last step is the first one that reaches the end.
        let whole = duration.div_steps(step);
        let steps = whole + i64::from(step * whole < duration);
        let last = step * (steps - 1);

        let mut script = Vec::with_capacity(scenario.script.len());
        for (place, cue) in (1..).zip(&scenario.script) {
            let look = || {
                let robot = simulation.find_robot(&cue.robot)?;
                if !(Duration::ZERO..=last).contains(&cue.time) {
                    let time = cue.time;
                    return Err(Error::NeverActs { time, last });
                }
                let told = simulation.robot(robot).expect("it was just found");
                told.check(&cue.order)?;
                Ok((Time::ZERO + cue.time, robot, cue.order))
            };
            let order = look().map_err(|error| error.within(format!("script entry {place}")))?;
            script.push(order);
        }
        // This keeps the order of those that have the same time.
        script.sort_by_key(|(time, ..)| *time);

        Ok(Self {
            judge: Judge::new(&scenario.pass, &simulation)?,
            script: script.into(),
            steps,
            simulation,
            scenario,
            log: None,
            first_notes: Vec::new(),
        })
    }

    /// Writes a log of the run from here on, to a file or to anything else
    /// that takes bytes. A file needs no buffer round it, as
    /// [`Recorder`] says.
    ///
    /// The log has the scenario in it, so it is enough to run all of it again.
    /// That is why it has to begin before the first step.
    /// [`close_log`](Self::close_log) closes it.
    pub fn record(&mut self, to: impl Write + Send + 'static, keep: Keep) -> Result<()> {
        if self.log.is_some() {
            return Err(Error::IsRecorded);
        }
        let to: Box<dyn Write + Send> = Box::new(to);
        let mut log = Recorder::new(to, keep, &self.simulation, Some(&self.scenario))?;
        for (name, value) in &self.first_notes {
            log.note(name, *value);
        }
        self.log = Some(log);
        Ok(())
    }

    /// Writes what is left of the log and closes it, with the verdict if the
    /// run [`is_over`](Self::is_over). If it is not, the log says that the run
    /// was stopped. Without a log there is nothing to do.
    ///
    /// A run that is dropped does this too, and then nobody hears of an error.
    pub fn close_log(&mut self) -> Result<()> {
        let Some(log) = self.log.take() else {
            return Ok(());
        };
        let verdict = self.is_over().then(|| self.verdict());
        log.finish(verdict.as_ref()).map(drop)
    }

    /// What the log has of the run since it was last written to, which is up to
    /// a second. These bytes, put behind all that was written, make a log that
    /// goes as far as the run and counts as one that was cut off. So a run that
    /// still goes on can be looked back at. The log itself stays as it is.
    ///
    /// Empty without a log, and after it is closed.
    pub fn log_rest(&self) -> Vec<u8> {
        self.log.as_ref().map(Recorder::rest).unwrap_or_default()
    }

    /// Gives out the orders of the script that are due, moves everything by
    /// one step, measures for the checks and writes the log.
    ///
    /// An order is due in the first step that begins at its time or later. It
    /// comes after what was sent since the last step, so of two for one robot
    /// the script's counts.
    ///
    /// A step after the end is refused. So is what [`Simulation::step`]
    /// refuses. If the log cannot be written, the step was made all the same,
    /// and the run can go on without its log.
    pub fn step(&mut self) -> Result<&Report<T>> {
        if self.is_over() {
            return Err(Error::IsOver);
        }
        let now = self.simulation.clock().now();
        while let Some(&(time, robot, order)) = self.script.front() {
            if time > now {
                break;
            }
            self.simulation.send(robot, order)?;
            self.script.pop_front();
        }
        self.simulation.step()?;
        self.judge.look(&self.simulation);
        if let Some(log) = &mut self.log {
            log.step(&self.simulation)
                .inspect_err(|_| self.log = None)?;
        }
        Ok(self.simulation.report())
    }

    /// Makes a step that a log has, with the orders that are in it in place of
    /// the script's. Says whether those of the script are among them.
    pub(crate) fn repeat(&mut self, then: &Report<T>) -> Result<bool> {
        let now = self.simulation.clock().now();
        let due = self.script.partition_point(|(time, ..)| *time <= now);
        let due = self.script.drain(..due);
        // The script's come last.
        let due: Vec<_> = due.map(|(_, robot, order)| (robot, order)).collect();
        for (robot, order) in &then.orders {
            self.simulation.send(*robot, *order)?;
        }
        self.simulation.switch_faults(then.faults_on);
        self.simulation.step()?;
        self.judge.look(&self.simulation);
        Ok(then.orders.ends_with(&due))
    }

    /// How many steps the run takes in all. If the duration of the scenario is
    /// not a number of whole steps, the last one goes beyond it.
    pub fn total_steps(&self) -> i64 {
        self.steps
    }

    /// Whether all of them were made, and with that the duration of the
    /// scenario is over.
    pub fn is_over(&self) -> bool {
        self.simulation.clock().steps() >= self.steps
    }

    /// Makes all the steps that are left, with nobody but the script at the
    /// controls, and says how it went.
    pub fn finish(&mut self) -> Result<Verdict<T>> {
        while !self.is_over() {
            self.step()?;
        }
        Ok(self.verdict())
    }

    /// How the checks stand now. After the end, that is how they went.
    pub fn verdict(&self) -> Verdict<T> {
        self.judge.verdict()
    }

    /// How each check stands, in their order, for somebody who watches: whether
    /// it is decided already, or what is still to come can change it. After the
    /// end each one passed or failed.
    pub fn standings(&self) -> Vec<Standing> {
        if self.is_over() {
            let ends = |passed| match passed {
                true => Standing::Passed,
                false => Standing::Failed,
            };
            let results = self.verdict().results.into_iter();
            return results.map(|result| ends(result.passed)).collect();
        }
        self.judge.standings().collect()
    }

    /// How many orders of the script were given out so far. They go by their
    /// time, and those of one time by their place in the file.
    pub fn orders_given(&self) -> usize {
        self.scenario.script.len() - self.script.len()
    }

    /// Gives a robot an order from outside the script, as
    /// [`Simulation::send`] does.
    pub fn send(&mut self, robot: RobotId, order: Action<T>) -> Result<()> {
        self.simulation.send(robot, order)
    }

    /// Switches the faults of all the sensors off, or on again, as
    /// [`Simulation::switch_faults`] does.
    pub fn switch_faults(&mut self, on: bool) {
        self.simulation.switch_faults(on);
    }

    /// Gives a number for the checks that ask for it by this name, as what it
    /// is now. One that no check asks for is only for the log. It can also
    /// come after the end, if it says something of the whole run.
    pub fn note(&mut self, name: &str, value: T) {
        let now = self.simulation.clock().now();
        self.judge.note(name, value, now);
        if let Some(log) = &mut self.log {
            log.note(name, value);
        }
        if now == Time::ZERO {
            self.first_notes.push((name.to_owned(), value));
        }
    }

    /// What is being played.
    pub fn scenario(&self) -> &Scenario<T> {
        &self.scenario
    }

    /// Everything as it is now.
    pub fn simulation(&self) -> &Simulation<T> {
        &self.simulation
    }
}

impl<T: Float> Drop for Run<T> {
    fn drop(&mut self) {
        // There is nobody left to tell.
        _ = self.close_log();
    }
}
