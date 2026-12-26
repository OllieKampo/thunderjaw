use super::{Following, Tracker};
use crate::Result;
use thunderjaw_core::{Duration, Float, Transform3, VelocityCommand, angle_between};

/// Turns a car's front wheels along the path, and towards it by how far the front axle is off.
/// Hoffmann, Tomlin, Montemerlo and Thrun (2007), here with the rear axle on the path, since that
/// is where a car's pose is.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct Stanley<T: Float = f64> {
    pub wheel_base: T, // m, front axle to rear axle
    pub max_steer: T,  // rad
    /// How quickly it comes back to the path.
    pub gain: T, // 1/s
    /// Keeps it gentle when it is slow.
    pub soft: T, // m/s
    /// How long the car takes to do what it is told. Its speed is asked for that much earlier.
    pub delay: T, // s
}

impl<T: Float> Default for Stanley<T> {
    fn default() -> Self { Self { wheel_base: T::lit(0.5), max_steer: T::lit(0.6), gain: T::lit(2.0), soft: T::lit(0.3), delay: T::zero() } }
}

impl<T: Float> Tracker<T> for Stanley<T> {
    fn step(&self, way: &mut Following<T>, pose: &Transform3<T>, dt: Duration) -> Result<VelocityCommand<T>> {
        let place = way.locate(&pose.translation)?;
        let speed = way.speed_after(dt.as_secs::<T>() + self.delay);
        let facing = pose.to_planar().angle;

        // Where the front axle would be, and which way its wheels would point, with the rear axle
        // on the path.
        let ahead = |heading: T| nalgebra::Vector2::new(heading.cos(), heading.sin()) * self.wheel_base;
        let steered = place.heading + (self.wheel_base * place.bend).atan();
        let off = (place.point.xy() + ahead(place.heading)) - (pose.translation.xy() + ahead(facing));
        let left = off.y * steered.cos() - off.x * steered.sin(); // m, how far left the front axle should move

        let steer = angle_between(facing, steered) + (self.gain * left / (self.soft + speed)).atan();
        let steer = steer.clamp(-self.max_steer, self.max_steer);
        Ok(VelocityCommand { forward: speed, turn: speed * steer.tan() / self.wheel_base, ..Default::default() })
    }
}
