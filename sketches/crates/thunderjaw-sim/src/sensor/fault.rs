use serde::{Deserialize, Serialize};
use super::{Scene, Sensor};
use crate::Result;
use std::any::TypeId;
use std::collections::BTreeMap;
use std::collections::btree_map::OccupiedEntry;
use thunderjaw_core::{Duration, Float, FrameId, Reading, Rng, RobotId, Stamped, Time, Transform3};

/// What can go wrong between any sensor and whoever listens to it. All zero unless it is set.
/// Faults inside a sensor, such as a drifting GPS, are settings of that sensor.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", default, deny_unknown_fields)]
pub struct Faults<T: Float = f64> {
    pub delay: Duration,
    pub jitter: Duration, // added to the delay, evenly spread from nothing to this
    pub loss: T,          // the chance that a reading never arrives
}

/// Readings on their way. The order is the arrival time, then the sensor, then a count, so two
/// that arrive together are always handed over in the same order.
pub(crate) type Post<T> = BTreeMap<(Time, u16, u64), Stamped<Reading<T>>>;

/// A sensor on its robot, with everything that belongs to it.
pub(crate) struct Mounted<T: Float> {
    pub name: String,  // `rover/lidar`
    pub gives: TypeId, // the type of its readings
    pub sensor: Box<dyn AnySensor<T>>,
    pub robot: RobotId,
    pub body_to_sensor: Transform3<T>,
    pub frame: FrameId,     // of its readings
    pub steps_between: i64,
    pub since: i64, // the step it was mounted on
    pub faults: Faults<T>,
    pub noise: Rng,
    pub fault_draws: Rng,
    pub taken: u64,
    pub last_arrival: Time,
}

impl<T: Float> Mounted<T> {
    /// Takes a reading and sends it off.
    pub fn read(&mut self, index: u16, scene: &Scene<'_, T>, faults_on: bool, post: &mut Post<T>) -> Result<()> {
        let draws = faults_on.then_some(&mut self.fault_draws);
        let Some(value) = self.sensor.read(scene, &mut self.noise, draws)? else { return Ok(()) };
        let mut arrival = scene.time;
        if faults_on {
            // Both drawn every time, so one setting does not change what the other does.
            let late = self.fault_draws.uniform::<f64>() * self.faults.jitter.as_secs::<f64>();
            if self.fault_draws.happens(self.faults.loss) {
                return Ok(());
            }
            arrival = arrival + self.faults.delay + Duration::from_secs(late);
        }
        // One sensor's readings never overtake each other, as on a cable.
        self.last_arrival = self.last_arrival.max(arrival);
        self.taken += 1;
        let stamped = Stamped { time: scene.time, frame: self.frame, value };
        post.insert((self.last_arrival, index, self.taken), stamped);
        Ok(())
    }
}

/// The next reading that has arrived by now.
pub(crate) fn arrived<T: Float>(post: &mut Post<T>, now: Time) -> Option<(u16, Stamped<Reading<T>>)> {
    let first = post.first_entry().filter(|entry| entry.key().0 <= now)?;
    Some((first.key().1, OccupiedEntry::remove(first)))
}

/// Any sensor, whatever it gives. This is what lets one list hold them all.
pub(crate) trait AnySensor<T: Float>: Send {
    fn read(&mut self, scene: &Scene<'_, T>, noise: &mut Rng, faults: Option<&mut Rng>) -> Result<Option<Reading<T>>>;
}

/// A sensor and what it remembers.
pub(crate) struct Running<S, M>(pub S, pub M);

impl<T: Float, S: Sensor<T>> AnySensor<T> for Running<S, S::State> {
    fn read(&mut self, scene: &Scene<'_, T>, noise: &mut Rng, faults: Option<&mut Rng>) -> Result<Option<Reading<T>>> {
        Ok(self.0.sense(&mut self.1, scene, noise, faults)?.map(Into::into))
    }
}
