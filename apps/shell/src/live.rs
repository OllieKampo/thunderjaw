//! A scenario that is played while somebody watches.

use std::io;
use std::path::{Path, PathBuf};

use crate::ahead::{Ahead, Ways};
use crate::compare::Again;
use crate::frame::{Judged, Moving, Read, State, Values};
use crate::watch::{self, Watch};
use crate::{Change, Driver, Frame, Stage, Tape, fact, hand::Hands, plot};
use thunderjaw_core::{ClockCommand, Command, Duration, RobotId};
use thunderjaw_sim::{BodyState, Error, Keep, Pacer, Result, Run, Scenario};

/// A run of a scenario, at the pace of whoever watches it.
///
/// It is the simulator's own [`Run`], so it gives the log that the runner
/// gives, whatever the pace. That log is taken down from the first step, and
/// [`keep`](Self::keep) makes a recording of it at any time.
///
/// What is on the screen always follows from one scenario and the orders that
/// were given by hand. So whatever changes the scenario on the way starts the
/// run again: a person who [takes a robot over](Self::hand_over) from the
/// script, or [sets something](Self::change). It then
/// [catches up](Self::catch_up) to the same moment.
pub struct Live {
    stage: Stage,
    /// Whether the stage is another one than the window last got.
    is_new_stage: bool,
    pub(crate) ahead: Ahead,
    /// Where the script takes the robots, as it was last found.
    ways: Option<Ways>,
    /// What is played, with all of its script. That of the run has only the
    /// lines that count.
    scenario: Scenario,
    /// The same as it was in its file, before anybody set anything.
    file: Scenario,
    hands: Hands,
    run: Run,
    watch: Watch,
    tape: Tape,
    /// The same run without the window, if the person asked for it.
    again: Option<Again>,
    /// The robot whose plots the window shows.
    plotted: Option<usize>,
    pacer: Pacer,
    /// How many steps the person has seen, which is where a run that was
    /// started again has to come to.
    seen: i64,
    /// For how much real time it has been on its way there.
    behind_for: Duration,
    /// Why a step could not be made, after which there is no other.
    problem: Option<String>,
    changed: bool,
}

impl Live {
    /// The speeds that a person can pick from, as seconds of the run in one
    /// real second.
    pub const SPEEDS: [f64; 7] = [0.1, 0.25, 0.5, 1.0, 2.0, 5.0, 10.0];

    /// How long the last picture stays while a run catches up. After that the
    /// window shows how far it is.
    const PATIENCE: Duration = Duration::from_millis(300);

    /// A scenario before its first step. Its recordings go by this name.
    ///
    /// Refused is what [`Run::new`] refuses.
    pub fn new(name: &str, scenario: Scenario) -> Result<Self> {
        let (run, tape) = start(scenario.clone())?;
        let hands = Hands::default();
        Ok(Self {
            stage: Stage::new(name, [&scenario; 2], &hands, &run)?,
            is_new_stage: false,
            ahead: Ahead::start(&scenario)?,
            ways: None,
            watch: Watch::new(&run)?,
            file: scenario.clone(),
            scenario,
            hands,
            run,
            tape,
            again: None,
            plotted: None,
            pacer: Pacer::new(),
            seen: 0,
            behind_for: Duration::ZERO,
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

    /// Notes that this much real time has gone, and makes the steps that are
    /// due. None are while the run [catches up](Self::catch_up).
    pub fn pass(&mut self, gone: Duration) {
        self.wait(gone);
        if self.has_ended() || self.is_behind() {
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

    /// Notes that this much real time has gone while the run waits where it is,
    /// and so makes no step.
    pub fn wait(&mut self, gone: Duration) {
        self.look_again(false);
        if self.is_behind() {
            self.behind_for += gone;
        }
    }

    /// Goes on to the end as fast as the computer can, whatever the pace is.
    /// It [catches up](Self::catch_up) to there, as if the person had seen it.
    pub fn play_to_end(&mut self) {
        let duration = self.scenario.duration;
        let step = self.run.simulation().clock().step();
        let whole = duration.div_steps(step);
        // The last step is the first one that reaches the end.
        self.seen = whole + i64::from(step * whole < duration);
        self.behind_for = Duration::ZERO;
        self.changed = true;
    }

    /// Makes up to so many steps towards the moment that the person has seen
    /// already, if the run was started again since. Says whether there are
    /// more to make. Whoever calls it does so again and again, and decides how
    /// long the window can wait in between.
    pub fn catch_up(&mut self, steps: u32) -> bool {
        for _ in 0..steps {
            if !self.is_behind() {
                break;
            }
            self.step();
        }
        let is_behind = self.is_behind();
        if !is_behind && self.again.as_ref().is_some_and(Again::is_to_come) {
            self.again = Some(Again::start(&self.tape));
        }
        is_behind
    }

    fn is_behind(&self) -> bool {
        self.run.simulation().clock().steps() < self.seen && !self.has_ended()
    }

    fn step(&mut self) {
        self.changed = true;
        let now = self.run.simulation().clock().steps();
        // The script's orders come after these, and so count for more. But it
        // has none for a robot that a person drives.
        let mut orders = self.hands.orders_at(now);
        let given = orders.try_for_each(|(robot, order)| self.run.send(robot, order));
        drop(orders);
        let mut made = given.and_then(|()| self.run.step().map(drop));
        self.seen = self.seen.max(self.run.simulation().clock().steps());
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

    /// Carries out a command, or says why not and changes nothing. A robot
    /// obeys only a person who [drives](Self::hand_over) it.
    pub fn tell(&mut self, command: &Command) -> Result<()> {
        command.validate()?;
        match command {
            Command::Clock(command) => self.pacer.command(*command)?,
            Command::Robot { robot, action } => {
                let at = self.find(*robot)?;
                if let Some(told) = self.run.simulation().robot(*robot) {
                    told.check(action)?;
                }
                if !self.hands.drive(at) {
                    let (who, what) = ("the window", "drive a robot that the script drives");
                    return Err(Error::CannotObey { who, what });
                }
                self.hands.order(*robot, self.seen, *action);
            }
            _ => {
                let (who, what) = ("this version's window", "pass on a command of this kind");
                return Err(Error::CannotObey { who, what });
            }
        }
        self.changed = true;
        Ok(())
    }

    /// Lets a person drive this robot from now on, or the script.
    ///
    /// The lines of the script that come while a person drives are left out,
    /// for they would count for more. A robot that changes hands stops, until
    /// it is told to go.
    pub fn hand_over(&mut self, robot: RobotId, to: Driver) -> Result<()> {
        self.find(robot)?;
        let mut hands = self.hands.clone();
        match to {
            Driver::Person => hands.take(robot, self.seen),
            Driver::Script => hands.give_back(robot, self.seen),
        }
        self.play_on(self.scenario.clone(), hands)
    }

    /// Sets something from now on, as if it had been so from the start, with
    /// the same orders by hand. A run that is over goes on if it is made
    /// longer.
    pub fn change(&mut self, change: &Change) -> Result<()> {
        let scenario = change.make(&self.scenario, &self.file)?;
        self.play_on(scenario, self.hands.clone())
    }

    /// The place of this robot in the scenario.
    fn find(&self, robot: RobotId) -> Result<usize> {
        let (at, count) = (usize::from(robot.0), self.scenario.robots.len());
        match at < count {
            true => Ok(at),
            false => Err(Error::NoSuchRobot { robot, count }),
        }
    }

    /// Plays this scenario from now on, as if it had been this one from the
    /// start. If nothing changes before now or after, the run just goes on.
    ///
    /// If the run so far was recorded, so is the new one, in a file of its
    /// own. Whoever presses **Record** and then drives would otherwise lose
    /// that.
    fn play_on(&mut self, scenario: Scenario, hands: Hands) -> Result<()> {
        let cut = hands.cut(&scenario);
        let goes_another_way = self.ahead.is_of_another(&scenario);
        let ahead = goes_another_way.then(|| Ahead::start(&scenario));
        let ahead = ahead.transpose()?;
        if cut != *self.run.scenario() {
            let (run, tape) = start(cut)?;
            if let Some(folder) = self.tape.kept_in().as_deref().and_then(Path::parent) {
                let kept = tape.keep(folder, &self.stage.name);
                kept.map_err(Error::outside)?;
            }
            self.change_to(run, tape)?;
        }
        if let Some(ahead) = ahead {
            // The way that was found last stays in the picture until then.
            self.ahead = ahead;
        }
        (self.scenario, self.hands) = (scenario, hands);
        self.renew_stage()
    }

    /// Plays the scenario from its start again, at the same speed, and paused
    /// if it was. Who drives stays, and what they did is forgotten. What was
    /// kept of the run so far is a recording of a run that was stopped.
    pub fn start_again(&mut self) -> Result<()> {
        let mut hands = self.hands.clone();
        hands.begin_again();
        let (run, tape) = start(hands.cut(&self.scenario))?;
        let mut pacer = Pacer::new();
        pacer.command(ClockCommand::Speed(self.pacer.speed()))?;
        if self.pacer.is_paused() && !self.has_ended() {
            pacer.command(ClockCommand::Pause)?;
        }
        self.change_to(run, tape)?;
        (self.hands, self.pacer, self.seen) = (hands, pacer, 0);
        self.renew_stage()
    }

    /// Puts another run in the place of this one, which ends here.
    fn change_to(&mut self, run: Run, tape: Tape) -> Result<()> {
        let watch = Watch::new(&run)?;
        self.close();
        (self.run, self.watch, self.tape) = (run, watch, tape);
        (self.problem, self.behind_for) = (None, Duration::ZERO);
        // It would be about another run.
        self.again = None;
        self.changed = true;
        Ok(())
    }

    /// Looks again at what stands still, after something of it was changed.
    fn renew_stage(&mut self) -> Result<()> {
        let scenarios = [&self.scenario, &self.file];
        let mut stage = Stage::new(&self.stage.name, scenarios, &self.hands, &self.run)?;
        if let Some(ways) = &self.ways {
            stage.goes(ways);
        }
        self.is_new_stage |= stage != self.stage;
        self.stage = stage;
        Ok(())
    }

    /// Keeps the recording of this run in a file in this folder: all that was,
    /// and all that is still to come. Gives the file.
    pub fn keep(&mut self, folder: &Path) -> io::Result<PathBuf> {
        self.changed = true;
        self.tape.keep(folder, &self.stage.name)
    }

    /// Whether the other is of the same scenario, by the same name.
    pub(crate) fn is_of_the_same_file(&self, other: &Self) -> bool {
        self.stage.name == other.stage.name && self.file == other.file
    }

    /// The scenario that gives this run by itself: the one that is played, with
    /// every order by hand as a line of its script. A robot that a person
    /// drives now stops here, and would otherwise never do.
    pub fn as_scenario(&self) -> Scenario {
        self.hands.written_into(&self.scenario, self.seen)
    }

    /// The same as the text of a file, which says at its top where it is from.
    pub fn as_file(&self) -> Result<String> {
        let scenario = self.as_scenario();
        // A name can have any character, and a comment ends with its line.
        let name = self.stage.name.replace(char::is_control, " ");
        let about = match scenario == self.file {
            true => format!("The same as `{name}`, saved in the app."),
            false => format!("`{name}` as it was set and driven by hand in the app."),
        };
        Ok(format!("# {about}\n{}", scenario.to_toml()?))
    }

    /// Has the plots of this robot in each frame from now on, or none.
    pub fn plot(&mut self, robot: Option<RobotId>) -> Result<()> {
        let plotted = robot.map(|robot| self.find(robot)).transpose()?;
        self.changed |= plotted != self.plotted;
        self.plotted = plotted;
        Ok(())
    }

    /// Runs the run so far once more from its log, beside this one and without
    /// the window, and compares every step. The frames say what comes of it.
    /// Nothing happens if that is still going on. A run that still catches up
    /// is there first, for its log does not have yet what the person has seen.
    pub fn compare(&mut self) {
        if !self.again.as_ref().is_some_and(Again::is_busy) {
            self.again = Some(if self.is_behind() {
                Again::later()
            } else {
                Again::start(&self.tape)
            });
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

    /// Ends the log at the moment that the person saw last, also if the run
    /// was started again and is not there yet. The app does so before it ends,
    /// or this would be missing from a recording.
    pub fn end(&mut self) {
        while self.catch_up(u32::MAX) {}
        self.close();
    }

    /// Ends the log where the run is now.
    fn close(&mut self) {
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
    ///
    /// While the run catches up there is not, or a robot would jump back to
    /// its start for a moment after every change. If it takes long, the window
    /// shows how far it is.
    pub fn changed(&self) -> bool {
        self.changed && (!self.is_behind() || self.behind_for > Self::PATIENCE)
    }

    /// Whether the [`stage`](Self::stage) is another one since this was last
    /// asked: something of it was changed, or the scripted route was found. It
    /// is looked for beside the run, for with many robots it can take a while.
    pub fn has_new_stage(&mut self) -> bool {
        self.take_route(false);
        std::mem::take(&mut self.is_new_stage)
    }

    /// Waits until the scripted route is found. Says whether it was still to
    /// come.
    pub fn wait_for_route(&mut self) -> bool {
        self.take_route(true)
    }

    fn take_route(&mut self, wait: bool) -> bool {
        let Some(ways) = self.ahead.take(wait) else {
            return false;
        };
        self.stage.goes(&ways);
        self.ways = Some(ways);
        self.is_new_stage = true;
        true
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
        let clock = simulation.clock();
        let plotted = self.plotted.map(|robot| {
            let sensors = self.stage.sensors.iter().zip(&watch.sensors);
            let sensors = sensors.filter(|(about, _)| about.robot == robot);
            let sensors = sensors.map(|(about, sensor)| (&*about.name, sensor));
            plot::plots(&watch.robots[robot], sensors, clock.step(), clock.now())
        });
        let (plots, lines) = plotted.unwrap_or_default();
        let values = Values {
            number,
            step: clock.steps().unsigned_abs(),
            time: fact::seconds(clock.now()),
            speed: self.pacer.speed(),
            state: self.state(),
            robots: self.robots(),
            sensors: sensors.collect(),
            checks: self.checks(),
            given: self.lines_gone(),
            events: watch.events.iter().cloned().collect(),
            recording: self.tape.kept_in().map(|path| path.display().to_string()),
            plots,
            compared: self.again.as_ref().map(|again| again.found().clone()),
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
            lines,
        }
    }

    /// How many lines of the whole script are behind the run, those that were
    /// left out included.
    fn lines_gone(&self) -> usize {
        let counts = self.stage.script.iter().enumerate();
        let mut counts = counts.filter(|(_, line)| !line.left_out);
        let last = self.run.orders_given().checked_sub(1);
        last.and_then(|last| counts.nth(last))
            .map_or(0, |(line, _)| line + 1)
    }

    fn state(&self) -> State {
        if self.is_behind() {
            State::Behind
        } else if self.problem.is_some() && !self.run.is_over() {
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
