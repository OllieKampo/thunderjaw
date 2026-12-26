use super::{Following, Tracker};
use crate::Result;
use thunderjaw_core::{Duration, Float, Transform3, VelocityCommand, angle_between};

/// Steers along the circle that meets the path a little way ahead. Coulter (1992). On a path that
/// climbs it climbs too, so it also flies a quadrotor.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct PurePursuit<T: Float = f64> {
    /// How far ahead it looks, as the time it takes to get there.
    pub ahead: T, // s
    /// It looks at least this far.
    pub least: T, // m
    /// How fast a robot that can turn on the spot does so when its path is behind it. `None` for
    /// a car, which drives round instead.
    pub spin: Option<T>, // rad/s
    /// How long the robot takes to do what it is told. Its speed is asked for that much earlier.
    pub delay: T, // s
}

impl<T: Float> Default for PurePursuit<T> {
    fn default() -> Self { Self { ahead: T::lit(0.5), least: T::lit(0.2), spin: Some(T::lit(1.5)), delay: T::zero() } }
}

impl<T: Float> Tracker<T> for PurePursuit<T> {
    fn step(&self, way: &mut Following<T>, pose: &Transform3<T>, dt: Duration) -> Result<VelocityCommand<T>> {
        let place = way.locate(&pose.translation)?;
        let speed = way.speed_after(dt.as_secs::<T>() + self.delay);
        let aim = way.at(way.done() + (self.ahead * speed).max(self.least)).point - pose.translation;
        let (level, far) = (aim.xy().norm(), aim.norm());
        if speed == T::zero() || far == T::zero() { return Ok(VelocityCommand::default()) }
        let (mut forward, up) = (speed * level / far, speed * aim.z / far);

        let facing = pose.to_planar().angle;
        let aside = angle_between(facing, aim.y.atan2(aim.x));
        let (sin, cos) = aside.sin_cos();
        // The sharpest circle is the one to a place right beside the robot.
        let bend = if cos > T::zero() { sin } else { T::one().copysign(aside) } * T::lit(2.0) / level.max(self.least);
        let mut turn = forward * bend;
        if let Some(spin) = self.spin {
            // From 90° on it only turns. When it sets out, it is not only the place ahead that is
            // aside of it but its path as well, and all it drives until it has turned takes it off
            // that path. So there it only turns from 45° on, and is held back after that. All in
            // all that keeps it within 2 cm. Straight up, any way is right.
            let wrong = angle_between(facing, place.heading).abs().min(aside.abs());
            let share = (cos * T::lit(2.0).sqrt()).clamp(T::zero(), T::one());
            let spins = ((wrong - T::lit(0.1)) / T::lit(0.15)).clamp(T::one() - share, T::one());
            turn += (spin.copysign(aside) - turn) * spins * (level / far);
            let (sin, cos) = (wrong * T::lit(2.0)).sin_cos();
            forward = (forward * share).min(spin * T::lit(0.06) * cos.max(T::zero()) / sin.max(T::lit(1e-6)));
        }
        Ok(VelocityCommand { forward, sideways: T::zero(), up, turn })
    }
}
