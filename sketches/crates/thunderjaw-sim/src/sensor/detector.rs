use serde::{Deserialize, Serialize};
use super::{Scene, Sensor, View};
use crate::Result;
use thunderjaw_core::{Detection, Float, Matrix, Point3, Rng, Vector3};

/// Sees targets and movers, misses some, and sees some that are not there. Arrives in 0.3.0.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", default, deny_unknown_fields)]
pub struct Detector<T: Float = f64> {
    pub view: View<T>,
    pub detects: T,      // the chance of seeing a target that is in view
    pub false_alarms: T, // in one reading, on average
    pub noise: T,        // m, on each axis
}

impl<T: Float> Default for Detector<T> {
    fn default() -> Self {
        let l = T::lit;
        let view = View { range: l(20.0), width: T::two_pi() };
        Self { view, detects: l(0.9), false_alarms: l(2.0), noise: l(0.1) }
    }
}

impl<T: Float> Detector<T> {
    /// False alarms per square metre, which the trackers ask for.
    pub fn clutter(&self) -> T { self.false_alarms / self.view.area() }
}

impl<T: Float> Sensor<T> for Detector<T> {
    type Output = Vec<Detection<T>>;
    type State = ();

    fn sense(
        &self,
        _: &mut (),
        scene: &Scene<'_, T>,
        noise: &mut Rng,
        _: Option<&mut Rng>,
    ) -> Result<Option<Vec<Detection<T>>>> {
        let mut seen = Vec::new();
        let targets = scene.targets.iter().map(|target| &target.position);
        for position in targets.chain(scene.movers.iter().map(|mover| &mover.position)) {
            let found = noise.happens(self.detects);
            seen.extend(scene.look(&self.view, position).filter(|_| found));
        }
        for _ in 0..noise.poisson(self.false_alarms) {
            // The root spreads them evenly over the area. Without it they crowd the middle.
            let range = self.view.range * noise.uniform::<T>().sqrt();
            let bearing = self.view.width * (noise.uniform::<T>() - T::lit(0.5));
            let (sin, cos) = bearing.sin_cos();
            seen.push(Point3::new(range * cos, range * sin, T::zero()));
        }
        // Shuffled, because a fixed order would tell a tracker which detection is which.
        noise.shuffle(&mut seen);
        let covariance = Matrix::from_diagonal_element(self.noise * self.noise);
        let mut spread = |p| p + Vector3::from_fn(|_, _| noise.gaussian(T::zero(), self.noise));
        Ok(Some(seen.into_iter().map(|p| Detection { position: spread(p), covariance }).collect()))
    }
}
