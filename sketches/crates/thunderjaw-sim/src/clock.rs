use crate::{Error, Result};
use thunderjaw_core::{ClockCommand, Duration, Time};

/// Simulation time, counted in whole steps so that it never drifts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Clock {
    step: Duration,
    steps: i64,
}

impl Clock {
    pub fn new(step: Duration) -> Self {
        assert!(step > Duration::ZERO, "a step must move time forward");
        Self { step, steps: 0 }
    }

    pub fn now(&self) -> Time { Time::ZERO + self.step * self.steps }
    pub fn step(&self) -> Duration { self.step }
    pub fn steps(&self) -> i64 { self.steps }
    pub(crate) fn tick(&mut self) { self.steps += 1; }

    /// How many steps lie between two readings of a sensor: 10 Hz on a 1 ms step gives 100.
    /// A rate that does not divide the step rate moves to the nearest one that does. One that
    /// would move by more than 5% is refused, as 200 Hz is on a 2 ms step.
    pub fn steps_between(&self, hz: f64) -> Result<i64> {
        let steps = 1e9 / (hz * self.step.as_nanos() as f64);
        let whole = steps.round().max(1.0);
        if (steps / whole - 1.0).abs() > 0.05 {
            let rate = |steps: f64| 1e9 / (steps.max(1.0) * self.step.as_nanos() as f64);
            return Err(Error::RateDoesNotFit { hz, fits: [rate(steps.ceil()), rate(steps.floor())] });
        }
        Ok(whole as i64)
    }

    /// Counted from the step a sensor was mounted on.
    pub fn is_due(&self, since: i64, steps_between: i64) -> bool {
        (self.steps - since) % steps_between == 0
    }
}

/// Turns real time into whole steps, for the app and for `link`. The caller measures the real
/// time and passes it in, because no crate reads the wall clock.
#[derive(Clone, Copy, Debug)]
pub struct Pacer {
    pub speed: f64, // times real time
    pub paused: bool,
    owed: Duration,
}

impl Default for Pacer {
    fn default() -> Self { Self { speed: 1.0, paused: false, owed: Duration::ZERO } }
}

impl Pacer {
    pub fn command(&mut self, command: ClockCommand) {
        match command {
            ClockCommand::Pause => self.paused = true,
            ClockCommand::Resume => self.paused = false,
            ClockCommand::Speed(speed) => self.speed = f64::from(speed),
            ClockCommand::Advance(by) => self.owed = self.owed + by, // works while paused
        }
    }

    /// How many steps to run now. What is left over waits for the next call.
    pub fn steps(&mut self, elapsed: Duration, step: Duration) -> i64 {
        if !self.paused {
            let real = elapsed.as_nanos() as f64 * self.speed;
            self.owed = self.owed + Duration::from_nanos(real.round() as i64);
        }
        let steps = self.owed.div_steps(step);
        self.owed = self.owed - step * steps;
        steps
    }
}
