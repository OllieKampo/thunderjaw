//! What can go wrong between a sensor and whoever listens to it.

use crate::Result;
use std::collections::VecDeque;
use thunderjaw_core::checks::{finite, possible, zero_or_more};
use thunderjaw_core::{Duration, Float, Reading, Rng, Stamped, Time};

/// How late the readings of a sensor come, and how many never do.
///
/// Without faults, a reading is in the report of the step it was taken in. A
/// late one is in that of the first step at or after its arrival, and still
/// has the time at which it was taken. Of what is lost, no report says a word,
/// just as nobody would tell a real robot.
///
/// The readings of one sensor never overtake each other. So if the jitter is
/// longer than the time between two of them, some wait for the one before, and
/// they are later on average than the delay and half the jitter. None is later
/// than the delay and the whole of it.
///
/// What a late scan or fix says is about where the robot was then.
/// [`Simulation::frames`](crate::Simulation::frames) knows only where it is
/// now, so a robot that moves has to remember its own way.
///
/// ```
/// use thunderjaw_core::{Duration, Solid, Time, Transform2, Transform3};
/// use thunderjaw_sim::{DiffDrive, Faults, Gps, Kinematic, Simulation, World};
///
/// let mut simulation = Simulation::new(World::new(), Duration::from_millis(5), 1)?;
/// let body = Solid::block([0.4, 0.3, 0.2], 0.0, 0.0, 0.0);
/// let rover = Kinematic::new(DiffDrive::default(), body, Transform2::identity())?;
/// let rover = simulation.add_robot("rover", rover)?;
/// let gps = simulation.mount(rover, "gps", Transform3::identity(), 1.0, Gps::default())?;
///
/// // Each fix takes 120 to 200 ms, and one in ten is lost.
/// let faults = Faults {
///     delay: Duration::from_millis(120),
///     jitter: Duration::from_millis(80),
///     loss: 0.1,
/// };
/// simulation.set_faults(gps, faults)?;
///
/// let mut count = 0;
/// for _ in 0..200_000 {
///     let report = simulation.step()?;
///     for fix in report.readings_of(gps) {
///         let late = report.time - fix.time;
///         assert!(Duration::from_millis(120) <= late && late <= Duration::from_millis(200));
///         count += 1;
///     }
/// }
/// // Of 1,000.
/// assert!((870..930).contains(&count));
/// # Ok::<(), thunderjaw_sim::Error>(())
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(bound = "", deny_unknown_fields)
)]
pub struct Faults<T: Float = f64> {
    /// How long every reading takes, at the least.
    pub delay: Duration,
    /// How much longer one can take. Each takes a part of it, spread evenly
    /// from nothing to all of it.
    pub jitter: Duration,
    /// The chance that a reading never arrives, from 0 to 1. Each is lost or
    /// not by itself. A bad link loses several in a row, which this does not.
    pub loss: T,
}

impl<T: Float> Faults<T> {
    pub(crate) fn validate(&self) -> Result<()> {
        zero_or_more("delay", &[self.delay.as_secs::<f64>()])?;
        zero_or_more("jitter", &[self.jitter.as_secs::<f64>()])?;
        finite("loss", &[self.loss])?;
        let a_chance = |loss| (T::zero()..=T::one()).contains(&loss);
        Ok(possible("loss", &[self.loss], a_chance, "from 0 to 1")?)
    }
}

/// The way from one sensor to whoever listens to it.
pub(crate) struct Delivery<T: Float> {
    pub(crate) faults: Faults<T>,
    /// Apart from the sensor's noise, which so stays as it is without faults.
    draws: Rng,
    /// What is on its way, in the order in which it was taken. Each has the
    /// time at which it arrives, if those before it have by then.
    under_way: VecDeque<(Time, Stamped<Reading<T>>)>,
}

impl<T: Float> Delivery<T> {
    /// Without faults, and with the draws for them from this stream.
    pub(crate) fn new(draws: Rng) -> Self {
        Self {
            faults: Faults::default(),
            draws,
            under_way: VecDeque::new(),
        }
    }

    /// Sends off what was just read, if anything was, and hands over all that
    /// has arrived by now, the oldest first.
    pub(crate) fn pass_on(
        &mut self,
        reading: Option<Stamped<Reading<T>>>,
        now: Time,
        are_faults_on: bool,
        mut hand_over: impl FnMut(Stamped<Reading<T>>),
    ) {
        if let Some(reading) = reading
            && let Some(arrival) = self.arrival(reading.time, are_faults_on)
        {
            // Most sensors have no faults, and need no queue.
            if arrival <= now && self.under_way.is_empty() {
                return hand_over(reading);
            }
            self.under_way.push_back((arrival, reading));
        }
        // It stops at the first one that has not arrived, so that one holds up
        // all that were taken later.
        while let Some((arrival, _)) = self.under_way.front()
            && *arrival <= now
            && let Some((_, reading)) = self.under_way.pop_front()
        {
            hand_over(reading);
        }
    }

    /// When a reading taken at this time arrives, if none holds it up. None if
    /// it never does.
    fn arrival(&mut self, taken: Time, are_faults_on: bool) -> Option<Time> {
        // Both are drawn for every reading, whatever is set and also when
        // nothing is. So whether one is lost goes by its number and the loss,
        // and not by the other settings or by those before.
        let part = self.draws.uniform::<f64>();
        let is_lost = self.draws.happens(self.faults.loss);
        if !are_faults_on {
            return Some(taken);
        }
        let jitter = Duration::from_secs(part * self.faults.jitter.as_secs::<f64>());
        (!is_lost).then(|| taken + self.faults.delay + jitter)
    }
}
