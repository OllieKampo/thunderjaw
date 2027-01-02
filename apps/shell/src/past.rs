//! A run that is over, or a part of one, played back from its log.

use std::collections::VecDeque;
use std::path::Path;

use crate::ahead::Ways;
use crate::compare::{Again, Compared};
use crate::frame::{State, Values};
use crate::hand::Hands;
use crate::library::{WITHOUT_A_SCENARIO, ending};
use crate::stage::{Decided, Recording};
use crate::watch::{self, Event, Watch};
use crate::written::{Log, Origin, Written};
use crate::{Frame, Show, Stage, fact, plot};
use serde::{Deserialize, Serialize};
use thunderjaw_core::{ClockCommand, Duration, Point3, RobotId, Time};
use thunderjaw_sim::{BodyState, Clock, Entry, Error, Pacer, Result, Run, Scenario};

/// A run that is played back from its log, at the pace of whoever watches it
/// and from any moment.
///
/// It gives the stage and the frames that [`Live`](crate::Live) gives, worked
/// out by the same code from the same reports. Nothing is simulated, so it
/// shows what the log holds and not what this version would do.
///
/// A log has where the robots were every 20 ms, and not for every step. While
/// time passes, each robot goes in a straight line from one of these places to
/// the next. Time only stands still where the log has them, so whatever can be
/// read at leisure is from the log. A scan that was taken in between is drawn
/// from a place on that line.
pub struct Past {
    origin: Origin,
    log: Log,
    scenario: Scenario,
    stage: Stage,
    now: Moment,
    /// The steps that were read and come next. The last of them has the
    /// places.
    ahead: VecDeque<Entry>,
    /// What was there at some moments, from the start on and equally far
    /// apart. To go anywhere, one is taken and read on from.
    copies: Vec<Moment>,
    /// What was seen of it all.
    whole: Moment,
    /// After how many steps time can stand still: at the start, and wherever
    /// the log has the places. That includes the end.
    stops: Vec<i64>,
    pacer: Pacer,
    plotted: Option<usize>,
    has_new_stage: bool,
    again: Option<Again>,
    problem: Option<String>,
    changed: bool,
}

/// What was seen of the run up to a moment.
#[derive(Clone)]
struct Moment {
    clock: Clock,
    watch: Watch,
}

/// Something that happened in a recording, for its timeline.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Mark {
    /// When, in seconds since the start.
    pub time: f64,
    /// After how many steps time can stand still for the first time with this
    /// behind it.
    pub step: i64,
    /// To which robot, by its place in the list.
    pub robot: usize,
    /// What, in words. Of several it is the last.
    pub what: String,
    /// How many there were, one after the other. In a long recording some are
    /// too close together to be told apart.
    pub count: usize,
}

/// Where a person wants to go in a recording.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Jump {
    /// To the moment after so many steps, or to the next one at which time can
    /// stand still.
    To(i64),
    /// By so many of these moments, and back if it is below zero. Time stands
    /// still then.
    By(i64),
}

/// How many copies there are at the most. Each has all that a frame needs, and
/// between two of them lies so little that it is read while a person drags the
/// timeline: 4 ms for a recording of an hour.
const COPIES: i64 = 256;

/// How many marks of a kind a robot has at the most. A timeline is some 1,000
/// pixels wide.
const MARKS: f64 = 1_000.0;

impl Past {
    /// Reads all of a run that was written down, which takes 0.1 to 0.2 s for
    /// ten minutes. Then it stands at its start and time passes, or still at
    /// its end if the run is one that somebody was watching.
    ///
    /// Refused is a log that cannot be read to its end, and one that a program
    /// made without a scenario, for it does not have what the robots look
    /// like.
    pub fn new(written: Written) -> Result<Self> {
        let Written {
            name,
            origin,
            goes_on,
            is_watched,
        } = written;
        let file = origin.file().map(|path| path.display().to_string());
        let about = |error: Error| match &file {
            Some(file) => Error::In {
                place: file.clone(),
                error: Box::new(error),
            },
            None => error,
        };
        let mut past = Self::before(&name, origin).map_err(about)?;
        past.read(file.clone(), goes_on).map_err(about)?;
        if is_watched {
            past.pause();
        } else {
            past.go_to(0).map_err(about)?;
        }
        Ok(past)
    }

    /// Opens the log, and stands before its first step.
    fn before(name: &str, origin: Origin) -> Result<Self> {
        let log = origin.open()?;
        let header = log.header();
        let scenario = header.scenario.clone();
        let scenario = scenario.ok_or_else(|| Error::outside(WITHOUT_A_SCENARIO))?;
        let run = Run::new(scenario.clone())?;
        for name in &header.robots {
            // Nobody knows what one looks like that a program put in.
            run.simulation().find_robot(name)?;
        }
        let now = Moment {
            clock: Clock::new(header.step)?,
            watch: Watch::new(&run)?,
        };
        Ok(Self {
            stage: Stage::new(name, [&scenario; 2], &Hands::default(), &run)?,
            whole: now.clone(),
            copies: vec![now.clone()],
            stops: vec![0],
            ahead: VecDeque::new(),
            pacer: Pacer::new(),
            plotted: None,
            has_new_stage: false,
            again: None,
            problem: None,
            changed: true,
            origin,
            log,
            scenario,
            now,
        })
    }

    /// Goes through all of it once, and takes down what is asked of it later.
    fn read(&mut self, file: Option<String>, goes_on: bool) -> Result<()> {
        let length = self.log.ends() - Time::ZERO;
        let between_copies = (length.div_steps(self.now.clock.step()) / COPIES).max(1);
        let between_marks = length.as_secs::<f64>() / MARKS;
        let (mut orders, mut collisions) = (Vec::new(), Vec::new());
        let mut places = vec![Vec::new(); self.now.watch.robots.len()];
        let mut before: Vec<Point3<f64>> = Vec::new();
        loop {
            before.clear();
            let states = self.now.watch.states.iter();
            before.extend(states.map(|state| Point3::from(state.pose.translation)));
            let Some(Entry { report, .. }) = self.step()? else {
                break;
            };
            let clock = &self.now.clock;
            let step = clock.steps();
            for event in watch::orders(clock, &report) {
                let robot = event.robot;
                if mark(&mut orders, event, step, between_marks) {
                    places[robot].push(before[robot]);
                }
            }
            for event in watch::collisions(&self.scenario, &report) {
                mark(&mut collisions, event, step, between_marks);
            }
            if self.stands() {
                self.stops.push(step);
                if step >= between_copies * self.copies.len() as i64 {
                    self.copies.push(self.now.clone());
                }
            }
        }
        let trails = self.now.watch.robots.iter();
        self.stage.goes(&Ways {
            trails: trails.map(|robot| robot.trail.clone()).collect(),
            marks: places,
        });
        // Time may not stand still in the step that a mark is of.
        for mark in orders.iter_mut().chain(&mut collisions) {
            mark.step = stop_from(&self.stops, mark.step);
        }
        let (steps, length) = (self.now.clock.steps(), self.now.clock.now() - Time::ZERO);
        let results = self.log.verdict().into_iter();
        let results = results.flat_map(|verdict| &verdict.results);
        let results = results.map(|result| {
            let time = result.decided_by.map(|by| by.time - Time::ZERO);
            Decided {
                passed: result.passed,
                reason: result.reason(),
                time: time.map(Duration::as_secs),
                step: time.map(|time| {
                    let step = time.div_steps(self.now.clock.step());
                    stop_from(&self.stops, step)
                }),
            }
        });
        let header = self.log.header();
        self.stage.recording = Some(Recording {
            file,
            thunderjaw: header.thunderjaw.clone(),
            built_for: header.built_for.clone(),
            steps,
            length: length.as_secs(),
            times: plot::moments(length.as_secs()),
            is: ending(&self.log, goes_on).0,
            results: results.collect(),
            orders,
            collisions,
            plots: Vec::new(),
            lines: Vec::new(),
        });
        self.whole = self.now.clone();
        Ok(())
    }

    /// Goes on by one step, and gives it. None at the end.
    fn step(&mut self) -> Result<Option<Entry>> {
        if self.ahead.is_empty() {
            loop {
                let Some(entry) = self.log.step()? else {
                    // A log that was cut off as it was being closed has up to
                    // 20 ms more, and not where the robots came to.
                    self.ahead.clear();
                    break;
                };
                let has_places = entry.truth.is_some();
                self.ahead.push_back(entry);
                if has_places {
                    break;
                }
            }
        }
        let Some(entry) = self.ahead.pop_front() else {
            return Ok(None);
        };
        let Moment { clock, watch } = &mut self.now;
        if let Some(there) = &entry.truth {
            watch.states.clone_from(there);
        } else if let Some(there) = self.ahead.back().and_then(|entry| entry.truth.as_ref()) {
            let part = 1.0 / (self.ahead.len() + 1) as f64;
            for (state, there) in watch.states.iter_mut().zip(there) {
                *state = between(state, there, part);
            }
        }
        clock.tick();
        watch.take(&self.scenario, clock, &entry.report, entry.truth.is_some());
        self.changed = true;
        Ok(Some(entry))
    }

    /// Whether time can stand still here.
    fn stands(&self) -> bool {
        self.ahead.is_empty()
    }

    fn is_at_the_end(&self) -> bool {
        self.stops.last() == Some(&self.now.clock.steps())
    }

    /// Goes on by one step, if it can.
    fn go_on(&mut self) -> bool {
        let made = self.step();
        let went = matches!(made, Ok(Some(_)));
        if let Err(error) = made {
            self.fail(&error);
        }
        went
    }

    /// Goes to the moment after so many steps.
    fn go_to(&mut self, step: i64) -> Result<()> {
        let now = self.now.clock.steps();
        let copy = self
            .copies
            .partition_point(|copy| copy.clock.steps() <= step);
        let copy = &self.copies[copy.saturating_sub(1)];
        // A log is read a second at a time, so what is nearer is read on to.
        let is_far = copy.clock.now() - self.now.clock.now() > Duration::from_millis(1_000);
        if step < now || is_far || self.problem.is_some() {
            self.now = copy.clone();
            self.ahead.clear();
            // The step that ends right here is behind it.
            let next = self.now.clock.now() + Duration::from_nanos(1);
            self.log.seek(next)?;
        }
        self.problem = None;
        self.changed = true;
        while self.now.clock.steps() < step && self.step()?.is_some() {}
        Ok(())
    }

    fn fail(&mut self, error: &Error) {
        self.problem = Some(error.to_string());
        self.changed = true;
    }

    /// Goes to another moment. Time passes from there on if it did before.
    pub fn jump(&mut self, jump: Jump) {
        let first_from = |step| self.stops.partition_point(|stop| *stop < step) as i64;
        let at = match jump {
            Jump::To(step) => first_from(step),
            Jump::By(count) => first_from(self.now.clock.steps()).saturating_add(count),
        };
        let last = self.stops.len() - 1;
        let at = usize::try_from(at).unwrap_or(0).min(last);
        if matches!(jump, Jump::By(_)) {
            self.pause();
        }
        if let Err(error) = self.go_to(self.stops[at]) {
            self.fail(&error);
        }
    }

    fn pause(&mut self) {
        let paused = self.pacer.command(ClockCommand::Pause);
        paused.expect("any pacer can be paused");
        self.changed = true;
    }

    /// Does what the clock is told. If time is to pass at the end, it does so
    /// from the start.
    pub fn pace(&mut self, command: ClockCommand) -> Result<()> {
        self.pacer.command(command)?;
        self.changed = true;
        if self.pacer.is_paused() {
            self.come_to_stand();
        } else if self.is_at_the_end() {
            self.jump(Jump::To(0));
        }
        Ok(())
    }

    fn come_to_stand(&mut self) {
        while !self.stands() && self.go_on() {}
    }

    /// Runs the run once more from its log, without the window, and compares
    /// every step. The frames say what comes of it. Nothing happens while one
    /// comparison still goes on.
    pub fn compare(&mut self) {
        let log = self.origin.clone();
        self.compare_by(None, move || log.open()?.rerun());
    }

    /// Compares every step with that of another log. The frames say what comes
    /// of it.
    pub fn compare_with(&mut self, path: &Path) {
        let (log, other) = (self.origin.clone(), Origin::File(path.to_owned()));
        self.compare_by(Some(path), move || log.open()?.compare(&mut other.open()?));
    }

    fn compare_by(
        &mut self,
        with: Option<&Path>,
        work: impl FnOnce() -> Result<thunderjaw_sim::Comparison> + Send + 'static,
    ) {
        if !self.again.as_ref().is_some_and(Again::is_busy) {
            self.again = Some(Again::start(with, self.now.clock.step(), work));
            self.changed = true;
        }
    }

    /// Waits until that is done. Says whether it was still to come.
    pub fn wait_for_comparison(&mut self) -> bool {
        self.look_again(true)
    }

    fn look_again(&mut self, wait: bool) -> bool {
        let is_news = self.again.as_mut().is_some_and(|again| again.look(wait));
        self.changed |= is_news;
        is_news
    }
}

impl Show for Past {
    const NONE: &str = "no recording is open";

    fn stage(&self) -> &Stage {
        &self.stage
    }

    fn has_new_stage(&mut self) -> bool {
        std::mem::take(&mut self.has_new_stage)
    }

    fn frame(&mut self, number: u64) -> Frame<'_> {
        self.changed = false;
        let Moment { clock, watch } = &mut self.now;
        watch.see();
        // Another log can go on behind the end of this one.
        let compared = self.again.as_ref().map(|again| {
            let found = again.found().clone();
            let step = stop_from(&self.stops, found.step);
            Compared { step, ..found }
        });
        let values = Values {
            number,
            step: clock.steps().unsigned_abs(),
            time: fact::seconds(clock.now()),
            speed: self.pacer.speed(),
            state: match (&self.problem, self.pacer.is_paused()) {
                (Some(_), _) => State::Broken,
                (None, true) => State::Paused,
                (None, false) => State::Running,
            },
            robots: watch.moving(),
            sensors: watch.readings(),
            // A log has only how they stood at the end.
            checks: Vec::new(),
            given: 0,
            events: watch.events.iter().cloned().collect(),
            recording: None,
            // They stand still, so the stage has them.
            plots: Vec::new(),
            compared,
            problem: self.problem.clone(),
        };
        Frame::new(values, &self.stage, watch, Vec::new())
    }

    fn changed(&self) -> bool {
        self.changed
    }

    fn show_again(&mut self) {
        self.changed = true;
    }

    fn plot(&mut self, robot: Option<RobotId>) -> Result<()> {
        let count = self.now.watch.robots.len();
        let plotted = robot.map(|robot| match usize::from(robot.0) {
            at if at < count => Ok(at),
            _ => Err(Error::NoSuchRobot { robot, count }),
        });
        let plotted = plotted.transpose()?;
        if plotted != self.plotted {
            self.plotted = plotted;
            let Moment { watch, clock } = &self.whole;
            let plots = plotted.map(|robot| plot::plots(watch, &self.stage, robot, clock));
            if let Some(recording) = &mut self.stage.recording {
                (recording.plots, recording.lines) = plots.unwrap_or_default();
            }
            self.has_new_stage = true;
        }
        Ok(())
    }

    fn pass(&mut self, gone: Duration) {
        self.wait(gone);
        let due = self.pacer.steps(gone, &self.now.clock);
        if self.problem.is_some() {
            return;
        }
        for _ in 0..due {
            if !self.go_on() {
                break;
            }
        }
        if self.is_at_the_end() && !self.pacer.is_paused() {
            // It has to be told to start again.
            self.pause();
        } else if self.pacer.is_paused() {
            self.come_to_stand();
        }
    }

    fn wait(&mut self, _gone: Duration) {
        self.look_again(false);
    }
}

/// The first of these moments after so many steps or later, or the last one.
fn stop_from(stops: &[i64], step: i64) -> i64 {
    let at = stops.partition_point(|stop| *stop < step);
    stops[at.min(stops.len() - 1)]
}

/// Takes down what happened in this step. Says whether it is a mark of its own,
/// and not too close to the one before.
fn mark(marks: &mut Vec<Mark>, event: Event, step: i64, apart: f64) -> bool {
    let Event { time, robot, what } = event;
    let mut before = marks.iter_mut().rev().filter(|mark| mark.robot == robot);
    if let Some(mark) = before.next()
        && time - mark.time < apart
    {
        (mark.what, mark.count) = (what, mark.count + 1);
        return false;
    }
    marks.push(Mark {
        time,
        step,
        robot,
        what,
        count: 1,
    });
    true
}

/// How a robot is this part of the way from one place to another.
fn between(from: &BodyState, to: &BodyState, part: f64) -> BodyState {
    let mut state = *from;
    state.pose = from.pose.interpolate(&to.pose, part);
    state.twist.linear = from.twist.linear.lerp(&to.twist.linear, part);
    state.twist.angular = from.twist.angular.lerp(&to.twist.angular, part);
    state
}
