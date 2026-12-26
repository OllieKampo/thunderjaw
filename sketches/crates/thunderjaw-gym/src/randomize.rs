use crate::{Error, Result};
use serde::{Deserialize, Serialize};
use thunderjaw_core::{Duration, Float, Rng};
use thunderjaw_dynamics::{Inertia, Machine};

/// What differs from one attempt to the next, so that a policy cannot rely on any one number. Each
/// is drawn evenly between two ends when an attempt begins. Tobin et al. (2017), Peng et al. (2018).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Randomizer {
    /// How well the ground grips.
    pub friction: [f64; 2],
    /// How many times as heavy each link is, each drawn by itself.
    pub mass: [f64; 2],
    /// What is strapped on its back, kg.
    pub load: [f64; 2],
    /// How many times as strong each motor is, each drawn by itself. Its gains go along.
    pub strength: [f64; 2],
    /// How long an order takes to reach the motors.
    pub delay: [Duration; 2],
    /// Someone bumps into it now and then.
    pub push: Pushing,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Pushing {
    /// How long it is left alone in between.
    pub every: [Duration; 2],
    /// What the push would add to its speed if nothing held it, m/s, in any direction along the
    /// ground. A heavier robot is pushed harder. With two zeros nobody pushes.
    pub speed: [f64; 2],
    pub time: Duration,
}

impl Default for Pushing {
    fn default() -> Self { Self { every: [5.0, 10.0].map(Duration::from_secs), speed: [0.0, 0.5], time: Duration::from_millis(100) } }
}

impl Default for Randomizer {
    fn default() -> Self {
        Self { friction: [0.4, 1.0], mass: [0.9, 1.1], load: [0.0, 0.0], strength: [0.9, 1.1], delay: [Duration::ZERO, Duration::from_millis(8)], push: Pushing::default() }
    }
}

pub(crate) fn between(rng: &mut Rng, [low, high]: [f64; 2]) -> f64 { low + (high - low) * rng.uniform::<f64>() }
pub(crate) fn moment(rng: &mut Rng, [low, high]: [Duration; 2]) -> Duration { low + Duration::from_secs(rng.uniform::<f64>() * (high - low).as_secs::<f64>()) }

impl Randomizer {
    /// The same robot on the same ground every time.
    pub fn none() -> Self {
        Self { friction: [0.8; 2], mass: [1.0; 2], load: [0.0; 2], strength: [1.0; 2], delay: [Duration::ZERO; 2], push: Pushing { speed: [0.0; 2], ..Pushing::default() } }
    }

    pub(crate) fn check(&self) -> Result<()> {
        let sound = |[low, high]: [f64; 2], least: f64| low >= least && high >= low && high.is_finite();
        let wrong = |what: &str| Err(Error::Settings(format!("the range of the {what} has to go from a small number to a larger one")));
        if !sound(self.friction, 0.0) { return wrong("friction") }
        if !(sound(self.mass, 0.0) && self.mass[0] > 0.0) { return wrong("mass") }
        if !sound(self.load, 0.0) { return wrong("load") }
        if !sound(self.strength, 0.0) { return wrong("strength") }
        if self.delay[0] < Duration::ZERO || self.delay[1] < self.delay[0] { return wrong("delay") }
        let Pushing { every, speed, time } = self.push;
        if every[0] < Duration::ZERO || every[1] < every[0] || time <= Duration::ZERO || !sound(speed, 0.0) { return wrong("pushes") }
        Ok(())
    }

    /// Makes `machine` another version of `usual`.
    pub fn draw<T: Float>(&self, usual: &Machine<T>, machine: &mut Machine<T>, rng: &mut Rng) -> Result<()> {
        let mut done = Ok(());
        machine.change(|body| {
            let links = usual.body().links().len();
            for link in (0..links).map(Some).chain([None]) {
                let Inertia { mass, center, moment } = usual.body().inertia(link);
                let times = T::lit(between(rng, self.mass));
                let mut inertia = Inertia { mass: mass * times, center, moment: moment * times };
                if link.is_none() { inertia.mass += T::lit(between(rng, self.load)) }
                done = std::mem::replace(&mut done, Ok(())).and(body.set_inertia(link, inertia));
            }
        });
        done?;
        let delay = moment(rng, self.delay);
        for (motor, usual) in machine.motors.iter_mut().zip(&usual.motors) {
            let times = T::lit(between(rng, self.strength));
            *motor = *usual;
            motor.gains = usual.gains.map(|mut gains| { gains.stiffness *= times; gains.damping *= times; gains });
            // One that gives whatever is asked goes on doing that.
            if usual.peak < T::max_value().expect("a float has one") { (motor.peak *= times, motor.stall *= times); }
            motor.delay = usual.delay + delay;
        }
        Ok(())
    }
}
