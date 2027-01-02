//! A scenario that is played while somebody watches.

use std::io;
use std::path::{Path, PathBuf};

use crate::frame::{Judged, Moving, Read, State, Values};
use crate::watch::{self, Watch};
use crate::{Frame, Stage, Tape, ahead::Ahead, fact};
use thunderjaw_core::{ClockCommand, Command, Duration};
use thunderjaw_sim::{BodyState, Error, Keep, Pacer, Result, Run, Scenario};

/// A run of a scenario, at the pace of whoever watches it.
///
/// It is the simulator's own [`Run`], so it gives the log that the runner
/// gives, whatever the pace. That log is taken down from the first step, and
/// [`keep`](Self::keep) makes a recording of it at any time.
pub struct Live {
    stage: Stage,
    pub(crate) ahead: Ahead,
    run: Run,
    watch: Watch,
    tape: Tape,
    pacer: Pacer,
    /// Why a step could not be made, after which there is no other.
    problem: Option<String>,
    changed: bool,
}

impl Live {
    /// The speeds that a person can pick from, as seconds of the run in one
    /// real second.
    pub const SPEEDS: [f64; 7] = [0.1, 0.25, 0.5, 1.0, 2.0, 5.0, 10.0];

    /// A scenario before its first step. Its recordings go by this name.
    ///
    /// Refused is what [`Run::new`] refuses.
    pub fn new(name: &str, scenario: Scenario) -> Result<Self> {
        let (run, tape) = start(scenario)?;
        Ok(Self {
            stage: Stage::new(name, &run)?,
            ahead: Ahead::start(run.scenario())?,
            watch: Watch::new(&run)?,
            run,
            tape,
            pacer: Pacer::new(),
            problem: None,
            changed: true,
        })
    }

    /// The scenario in this file, by the file's name. What is wrong with it is
    /// told with its path.
    pub fn open(path: &Path) -> Result<Self> {
        let name = path.file_stem().unwrap_or_default().to_string_lossy();
        // What this refuses has the path already.
        let scenario = Scenario::load(path)?;
        Self::new(&name, scenario).map_err(|error| Error::In {
            place: path.display().to_string(),
            error: Box::new(error),
        })
    }

    /// The scenario behind the gate of release 0.2.0, for a window that was
    /// given no file, until it can open one.
    pub fn built_in() -> Result<Self> {
        let text = include_str!("../../../scenarios/route.toml");
        Self::new("route", Scenario::from_toml(text)?)
    }

    /// Notes that this much real time has gone, and makes the steps that are
    /// due.
    pub fn pass(&mut self, gone: Duration) {
        if self.has_ended() {
            return;
        }
        let due = self.pacer.steps(gone, self.run.simulation().clock());
        for _ in 0..due {
            self.step();
            if self.has_ended() {
                return;
            }
        }
    }

    fn step(&mut self) {
        self.changed = true;
        let mut made = self.run.step().map(drop);
        if made.is_ok() {
            self.watch.look(&self.run);
        }
        if made.is_err() || self.run.is_over() {
            // A run that failed has a log too, up to there.
            made = made.and(self.run.close_log());
            self.tape.close();
        }
        self.problem = made.err().map(|error| error.to_string());
    }

    /// Carries out a command, or says why not and changes nothing.
    pub fn tell(&mut self, command: &Command) -> Result<()> {
        command.validate()?;
        match command {
            Command::Clock(command) => self.pacer.command(*command)?,
            _ => {
                let (who, what) = ("the window", "drive a robot yet");
                return Err(Error::CannotObey { who, what });
            }
        }
        self.changed = true;
        Ok(())
    }

    /// Plays the scenario from its start again, at the same speed, and paused
    /// if it was. What was kept of the run so far is a recording of a run that
    /// was stopped.
    pub fn start_again(&mut self) -> Result<()> {
        let (run, tape) = start(self.run.scenario().clone())?;
        let watch = Watch::new(&run)?;
        let mut pacer = Pacer::new();
        pacer.command(ClockCommand::Speed(self.pacer.speed()))?;
        if self.pacer.is_paused() && !self.has_ended() {
            pacer.command(ClockCommand::Pause)?;
        }
        self.close();
        (self.run, self.watch, self.tape, self.pacer) = (run, watch, tape, pacer);
        self.problem = None;
        self.changed = true;
        Ok(())
    }

    /// Keeps the recording of this run in a file in this folder: all that was,
    /// and all that is still to come. Gives the file.
    pub fn keep(&mut self, folder: &Path) -> io::Result<PathBuf> {
        self.changed = true;
        self.tape.keep(folder, &self.stage.name)
    }

    /// Ends the log where the run is now. The app does so before it ends, or
    /// the last second would be missing from a recording.
    pub fn close(&mut self) {
        if let Err(error) = self.run.close_log() {
            self.problem = Some(error.to_string());
        }
        self.tape.close();
    }

    /// Whether no step comes any more: the scenario's time is over, or one
    /// failed.
    pub fn has_ended(&self) -> bool {
        self.run.is_over() || self.problem.is_some()
    }

    /// What went wrong, for the person to read: a step that failed, or a
    /// recording that cannot be written.
    pub fn problem(&self) -> Option<String> {
        self.problem.clone().or_else(|| self.tape.problem())
    }

    /// The run itself.
    pub fn run(&self) -> &Run {
        &self.run
    }

    /// The log of this run.
    pub fn tape(&self) -> &Tape {
        &self.tape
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

    /// Puts the scripted route into the [`stage`](Self::stage) as soon as it is
    /// found, and then says once that the stage is another one. It is looked
    /// for beside the run, for with many robots it can take a while.
    pub fn find_route(&mut self) -> bool {
        self.take_route(false)
    }

    /// The same, but waits until the route is found.
    pub fn wait_for_route(&mut self) -> bool {
        self.take_route(true)
    }

    fn take_route(&mut self, wait: bool) -> bool {
        let found = self.ahead.take(wait);
        if let Some(ways) = &found {
            self.stage.goes(ways);
        }
        found.is_some()
    }

    /// What stands still, for a window that has not seen it.
    pub fn stage(&self) -> &Stage {
        &self.stage
    }

    /// What there is to see now, as the frame of this number.
    pub fn frame(&mut self, number: u64) -> Frame<'_> {
        self.changed = false;
        self.watch.see();
        let (simulation, watch) = (self.run.simulation(), &self.watch);
        let sensors = watch.sensors.iter().map(|sensor| {
            let (_, reading) = sensor.last.as_ref()?;
            Some(Read {
                time: fact::seconds(reading.time),
                facts: fact::reading(&reading.value),
            })
        });
        let values = Values {
            number,
            step: simulation.clock().steps().unsigned_abs(),
            time: fact::seconds(simulation.clock().now()),
            speed: self.pacer.speed(),
            state: self.state(),
            robots: self.robots(),
            sensors: sensors.collect(),
            checks: self.checks(),
            given: self.run.orders_given(),
            events: watch.events.iter().cloned().collect(),
            recording: self.tape.kept_in().map(|path| path.display().to_string()),
            problem: self.problem(),
        };
        Frame {
            values,
            origin: self.stage.origin.into(),
            robots: watch::poses(&self.run).collect(),
            paths: (watch.robots.iter())
                .map(|robot| robot.trail.points())
                .collect(),
            scans: (watch.sensors.iter())
                .filter_map(|sensor| sensor.seen.as_ref())
                .collect(),
        }
    }

    fn state(&self) -> State {
        if self.problem.is_some() && !self.run.is_over() {
            State::Broken
        } else if !self.run.is_over() {
            match self.pacer.is_paused() {
                true => State::Paused,
                false => State::Running,
            }
        } else if self.stage.checks.is_empty() {
            State::Over
        } else {
            match self.run.verdict().passed() {
                true => State::Passed,
                false => State::Failed,
            }
        }
    }

    fn robots(&self) -> Vec<Moving> {
        let simulation = self.run.simulation();
        let robots = simulation.robots().zip(&self.watch.robots);
        let robots = robots.filter_map(|((id, _), driven)| {
            let BodyState { pose, twist, .. } = simulation.robot(id)?.state();
            let (since, order) = driven.told.clone().unzip();
            Some(Moving {
                place: pose.translation.into(),
                yaw: pose.to_planar().angle,
                speed: twist.linear.norm(),
                turn: twist.angular.z,
                order,
                since: since.map_or(0.0, fact::seconds),
                collisions: driven.collisions,
            })
        });
        robots.collect()
    }

    fn checks(&self) -> Vec<Judged> {
        let results = self.run.verdict().results.into_iter();
        let standings = self.run.standings();
        let judged = results.zip(standings).map(|(result, is)| Judged {
            is,
            value: result.decided_by.map(|measured| measured.value),
            answer: self.run.is_over().then(|| result.reason()),
        });
        judged.collect()
    }
}

/// A run before its first step, and the tape that takes its log.
fn start(scenario: Scenario) -> Result<(Run, Tape)> {
    let (mut run, tape) = (Run::new(scenario)?, Tape::default());
    run.record(tape.clone(), Keep::default())?;
    Ok((run, tape))
}
