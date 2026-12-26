use serde::{Deserialize, Serialize};
use super::{Scene, Sensor, SensorFrame};
use crate::Result;
use thunderjaw_core::{Duration, Float, Matrix, Point3, PositionFix, Rng, Time, Vector3};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", default, deny_unknown_fields)]
pub struct Gps<T: Float = f64> {
    pub level_noise: T,  // m, on x and on y
    pub height_noise: T, // m
    pub outages: Vec<Outage<T>>,
    pub drift: Option<GpsDrift<T>>, // a fault
}

/// Where or when there is no fix.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", rename_all = "snake_case", deny_unknown_fields)]
pub enum Outage<T: Float = f64> {
    During { from: Time, to: Time },
    /// Inside a box, given by two opposite corners.
    Inside { low: Point3<T>, high: Point3<T> },
}

/// An error that moves slowly and sometimes jumps. The receiver does not know about it, so the
/// covariance it reports is too small, which is what makes this a fault and not noise.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", deny_unknown_fields)]
pub struct GpsDrift<T: Float = f64> {
    pub size: T,          // m, its usual size
    pub memory: Duration, // how long an error lasts
    pub jump: T,          // m
    pub jump_every: Duration, // on average
}

impl<T: Float> Default for Gps<T> {
    fn default() -> Self {
        Self { level_noise: T::lit(1.0), height_noise: T::lit(2.0), ..Self::perfect() }
    }
}

impl<T: Float> Gps<T> {
    pub fn perfect() -> Self {
        let (level_noise, height_noise) = (T::zero(), T::zero());
        Self { level_noise, height_noise, outages: vec![], drift: None }
    }
}

impl<T: Float> Outage<T> {
    fn covers(&self, time: Time, place: &Point3<T>) -> bool {
        match self {
            Self::During { from, to } => (*from..*to).contains(&time),
            Self::Inside { low, high } => place >= low && place <= high,
        }
    }
}

impl<T: Float> Sensor<T> for Gps<T> {
    type Output = PositionFix<T>;
    type State = Vector3<T>; // the drift now, in metres

    fn frame(&self) -> SensorFrame { SensorFrame::World }

    fn sense(
        &self,
        offset: &mut Vector3<T>,
        scene: &Scene<'_, T>,
        noise: &mut Rng,
        faults: Option<&mut Rng>,
    ) -> Result<Option<PositionFix<T>>> {
        let truth = Point3::from(scene.pose().translation);
        let deviation = Vector3::new(self.level_noise, self.level_noise, self.height_noise);
        let error = deviation.map(|d| noise.gaussian(T::zero(), d));
        if let (Some(drift), Some(faults)) = (&self.drift, faults) {
            // Fades with time and is topped up, so its usual size stays the same at any rate.
            let dt = scene.interval.as_secs::<T>();
            let keep = (-dt / drift.memory.as_secs::<T>()).exp();
            let fresh = drift.size * (T::one() - keep * keep).sqrt();
            let jump = faults.happens(dt / drift.jump_every.as_secs::<T>());
            for axis in 0..2 {
                offset[axis] = offset[axis] * keep + faults.gaussian(T::zero(), fresh);
                if jump {
                    offset[axis] += faults.gaussian(T::zero(), drift.jump);
                }
            }
        } else {
            *offset = Vector3::zeros();
        }
        if self.outages.iter().any(|outage| outage.covers(scene.time, &truth)) {
            return Ok(None);
        }
        Ok(Some(PositionFix {
            position: truth + error + *offset,
            covariance: Matrix::from_diagonal(&deviation.map(|d| d * d)),
        }))
    }
}
