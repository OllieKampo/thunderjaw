//! A scenario that is played while somebody watches.

use std::io;
use std::path::{Path, PathBuf};

use crate::{Frame, Tape};
use thunderjaw_core::nalgebra;
use thunderjaw_core::{ClockCommand, Command, Duration, Float, Point3, Solid, Vector3};
use thunderjaw_sim::{Error, Keep, Pacer, Result, Run, Scenario};

/// A run of a scenario, at the pace of whoever watches it.
///
/// It is the simulator's own [`Run`], so it gives the log that the runner
/// gives, whatever the pace. That log is taken down from the first step, and
/// [`keep`](Self::keep) makes a recording of it at any time.
pub struct Live {
    name: String,
    scenario: Scenario,
    run: Run,
    tape: Tape,
    pacer: Pacer,
    origin: Point3<f64>,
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
        let (run, tape) = start(&scenario)?;
        let [from, to] = reach(&run);
        let origin = Frame::origin_near(&nalgebra::center(&from, &to));
        Ok(Self {
            name: name.to_owned(),
            scenario,
            run,
            tape,
            pacer: Pacer::new(),
            origin,
            problem: None,
            changed: true,
        })
    }

    /// The scenario in this file, by the file's name.
    pub fn open(path: &Path) -> Result<Self> {
        let name = path.file_stem().unwrap_or_default().to_string_lossy();
        Self::new(&name, Scenario::load(path)?)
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
        let (run, tape) = start(&self.scenario)?;
        let mut pacer = Pacer::new();
        pacer.command(ClockCommand::Speed(self.pacer.speed()))?;
        if self.pacer.is_paused() && !self.has_ended() {
            pacer.command(ClockCommand::Pause)?;
        }
        self.close();
        (self.run, self.tape, self.pacer) = (run, tape, pacer);
        self.problem = None;
        self.changed = true;
        Ok(())
    }

    /// Keeps the recording of this run in a file in this folder: all that was,
    /// and all that is still to come. Gives the file.
    pub fn keep(&mut self, folder: &Path) -> io::Result<PathBuf> {
        self.changed = true;
        self.tape.keep(folder, &self.name)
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

    /// What there is to see now, as the frame of this number.
    pub fn frame(&mut self, number: u64) -> Frame<'_> {
        self.changed = false;
        let simulation = self.run.simulation();
        let clock = simulation.clock();
        let robots = simulation.robots();
        let robots = robots.filter_map(|(id, _)| simulation.robot(id));
        Frame {
            number,
            step: clock.steps().unsigned_abs(),
            time: clock.now(),
            step_length: clock.step(),
            paused: self.pacer.is_paused() || self.has_ended(),
            origin: self.origin,
            markers: robots.map(|robot| robot.state().pose).collect(),
            points: &[],
        }
    }
}

/// A run before its first step, and the tape that takes its log.
fn start(scenario: &Scenario) -> Result<(Run, Tape)> {
    let (mut run, tape) = (Run::new(scenario.clone())?, Tape::default());
    run.record(tape.clone(), Keep::default())?;
    Ok((run, tape))
}

/// The corners of the box that holds every solid, and every robot where it is
/// now.
fn reach(run: &Run) -> [Point3<f64>; 2] {
    let simulation = run.simulation();
    let robots = simulation.robots();
    let robots = robots.filter_map(|(id, _)| simulation.robot(id));
    let bodies = robots.flat_map(|robot| {
        let pose = robot.state().pose;
        robot.body().iter().map(move |part| Solid {
            at: pose * part.at,
            ..*part
        })
    });
    let solids = simulation.world().solids().map(|(_, solid)| *solid);
    let corners = solids.chain(bodies).map(|solid| {
        let axes = [Vector3::x(), Vector3::y(), Vector3::z()];
        let half = Vector3::from(axes.map(|axis| solid.extent(&axis)));
        let middle = Point3::from(solid.at.translation);
        [middle - half, middle + half]
    });
    corners
        .reduce(|[from, to], [other, end]| {
            [
                from.coords.zip_map(&other.coords, Float::smaller).into(),
                to.coords.zip_map(&end.coords, Float::larger).into(),
            ]
        })
        .unwrap_or_default()
}
