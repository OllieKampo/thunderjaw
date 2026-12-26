use crate::check::Judge;
use crate::{Error, Keep, Order, Report, Result, Scenario, Shove, Simulation, Solid, Verdict};
use std::collections::VecDeque;
use std::io::Write;
use thunderjaw_core::{Action, Duration, Float, RobotId, Time};

/// One scenario on its way to a verdict. The app, the headless runner and Python all step this,
/// so all three do the same things in the same order and write the same log.
pub struct Run<T: Float = f64> {
    simulation: Simulation<T>,
    scenario: Scenario<T>,
    script: VecDeque<(Time, RobotId, Order<T>)>, // what is still to come, soonest first
    judge: Judge<T>,
}

impl<T: Float> Run<T> {
    pub fn new(scenario: Scenario<T>) -> Result<Self> {
        let simulation = scenario.build()?;
        let cue = |cue: &crate::Cue<T>| {
            Ok((Time::ZERO + cue.time, simulation.find_robot(&cue.robot)?, cue.order.clone()))
        };
        let mut script = scenario.script.iter().map(cue).collect::<Result<VecDeque<_>>>()?;
        script.make_contiguous().sort_by_key(|(time, ..)| *time); // stable: ties keep their order
        let judge = Judge::new(&scenario.pass, &simulation)?;
        Ok(Self { simulation, scenario, script, judge })
    }

    /// Keeps a log. It holds the scenario too, so the log alone is enough to run it all again.
    pub fn record(&mut self, to: impl Write + Send + 'static, keep: Keep) -> Result<()> {
        self.simulation.record_as(to, keep, Some(self.scenario.clone()))
    }

    pub fn done(&self) -> bool {
        self.simulation.clock().now() >= Time::ZERO + self.scenario.duration
    }

    /// Gives out the cues that are due, moves one step, and looks at every check.
    pub fn step(&mut self) -> Result<&Report<T>> {
        let now = self.simulation.clock().now();
        while self.script.front().is_some_and(|(time, ..)| *time <= now) {
            let (_, robot, order) = self.script.pop_front().unwrap();
            let action = match order.split() {
                Ok(action) => action,
                Err(shove) => { self.simulation.push(robot, shove)?; continue }
            };
            match self.simulation.send(robot, action.clone()) {
                // The program's own navigator or control loop finds it in the report.
                Err(Error::NeedsNavigator | Error::NeedsLoop) => self.simulation.ask(robot, action),
                other => other?,
            }
        }
        self.simulation.step()?;
        self.judge.look(&self.simulation);
        Ok(self.simulation.report())
    }

    /// An order from outside the script: from a controller, or a person at the keys. It goes in
    /// the log with the rest.
    pub fn send(&mut self, robot: RobotId, action: Action<T>) -> Result<()> {
        self.simulation.send(robot, action)
    }

    /// An order that only the program can carry out, such as the speed at which a robot on legs
    /// should walk. It comes back in the next report, and is in the log.
    pub fn ask(&mut self, robot: RobotId, action: Action<T>) { self.simulation.ask(robot, action) }

    /// The same for a push.
    pub fn push(&mut self, robot: RobotId, shove: Shove<T>) -> Result<()> { self.simulation.push(robot, shove) }

    /// The same for something that was not there before, such as a wall that a viewer draws.
    pub fn put(&mut self, solid: Solid<T>) -> Result<()> { self.simulation.put(solid) }

    /// A number of the program's own, for the log and for a check that asks for it by name.
    pub fn note(&mut self, name: &str, value: T) -> Result<()> {
        self.judge.note(name, value, self.simulation.clock().now());
        self.simulation.note(name, value)
    }

    /// Several steps at once, and all that happened in them.
    pub fn advance(&mut self, time: Duration) -> Result<Report<T>> {
        let clock = self.simulation.clock();
        let mut all = Report { time: clock.now(), ..Default::default() };
        for _ in 0..time.div_steps(clock.step()) {
            self.step()?;
            self.simulation.hand_over(&mut all);
        }
        Ok(all)
    }

    /// The rest of the run, with nobody but the script at the controls.
    pub fn finish(&mut self) -> Result<Verdict<T>> {
        while !self.done() {
            match self.step()?.asked.first() {
                None => {}
                Some((_, Action::Velocity(_))) => return Err(Error::NeedsLoop),
                Some(_) => return Err(Error::NeedsNavigator),
            }
        }
        self.verdict()
    }

    /// Ends the log, and says how every check went.
    pub fn verdict(&mut self) -> Result<Verdict<T>> {
        self.simulation.stop_recording()?;
        Ok(self.judge.verdict())
    }

    pub(crate) fn hand_over(&mut self, to: &mut Report<T>) { self.simulation.hand_over(to) }

    pub fn simulation(&self) -> &Simulation<T> { &self.simulation }
    /// For what a file cannot hold, such as a sensor of your own. Before the log begins.
    pub fn simulation_mut(&mut self) -> &mut Simulation<T> { &mut self.simulation }
}
