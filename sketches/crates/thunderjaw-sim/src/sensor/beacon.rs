use serde::{Deserialize, Serialize};
use super::{Scene, Sensor, View};
use crate::Result;
use thunderjaw_core::{Float, RangeBearing, Rng, wrap_angle};

/// Hears landmarks at known places, each by its number. Arrives in 0.3.0.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", default, deny_unknown_fields)]
pub struct BeaconReceiver<T: Float = f64> {
    pub view: View<T>,
    pub range_noise: T,   // m
    pub bearing_noise: T, // rad
}

impl<T: Float> Default for BeaconReceiver<T> {
    fn default() -> Self {
        let l = T::lit;
        let view = View { range: l(10.0), width: T::two_pi() };
        Self { view, range_noise: l(0.1), bearing_noise: l(0.03) }
    }
}

impl<T: Float> Sensor<T> for BeaconReceiver<T> {
    type Output = Vec<RangeBearing<T>>;
    type State = ();

    fn sense(
        &self,
        _: &mut (),
        scene: &Scene<'_, T>,
        noise: &mut Rng,
        _: Option<&mut Rng>,
    ) -> Result<Option<Vec<RangeBearing<T>>>> {
        let heard = scene.landmarks.iter().enumerate().filter_map(|(i, landmark)| {
            let errors = [self.range_noise, self.bearing_noise].map(|d| noise.gaussian(T::zero(), d));
            let place = scene.look(&self.view, landmark)?;
            Some(RangeBearing {
                landmark: i as u32,
                range: (place.coords.xy().norm() + errors[0]).max(T::zero()), // along the floor
                bearing: wrap_angle(place.y.atan2(place.x) + errors[1]),
                range_deviation: self.range_noise,
                bearing_deviation: self.bearing_noise,
            })
        });
        Ok(Some(heard.collect()))
    }
}
