use crate::{Error, Result};
use thunderjaw_core::{Duration, Float, wrap_angle};

/// Holds one number at a target: pushes by how far off it is, for how long it has been off, and
/// against how fast it moves. Åström and Murray (2008).
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct Pid<T: Float = f64> {
    pub p: T, // output for each unit off
    pub i: T, // and for each unit and second
    pub d: T, // against each unit per second
    /// The least and the most that the output may be.
    pub limits: [T; 2],
    /// Over how long the speed of the measurement is smoothed.
    pub smoothing: T, // s
    /// Whether the number is an angle, so that the short way round counts.
    pub angle: bool,
}

/// What a loop remembers from one step to the next.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PidState<T: Float = f64> {
    /// What has built up, in the units of the output, so gains can change while it runs.
    pub integral: T,
    speed: T, // of the measurement, smoothed
    last: Option<T>,
}

impl<T: Float> Default for Pid<T> {
    fn default() -> Self {
        Self { p: T::one(), i: T::zero(), d: T::zero(), limits: [-T::INFINITY, T::INFINITY], smoothing: T::zero(), angle: false }
    }
}

impl<T: Float> Pid<T> {
    pub fn step(&self, state: &mut PidState<T>, target: T, measured: T, dt: Duration) -> Result<T> {
        self.step_on(state, target, measured, T::zero(), dt)
    }

    /// The same on top of a push that is known to be needed, such as the one that carries a
    /// weight.
    pub fn step_on(&self, state: &mut PidState<T>, target: T, measured: T, known: T, dt: Duration) -> Result<T> {
        if dt < Duration::ZERO { return Err(Error::Backwards) }
        if !(target + measured + known).is_finite() { return Err(Error::NotFinite) }
        let dt = dt.as_secs::<T>();
        let short = |difference: T| if self.angle { wrap_angle(difference) } else { difference };
        let mut next = PidState { last: Some(measured), ..*state };
        // From the measurement and not from the error, so a new target gives no kick.
        if let Some(last) = state.last.filter(|_| dt > T::zero()) {
            let speed = short(measured - last) / dt;
            next.speed = speed + (state.speed - speed) * (-dt / self.smoothing).exp();
        }
        let off = short(target - measured);
        let more = self.i * off * dt;
        let wanted = known + self.p * off + state.integral + more - self.d * next.speed;
        let given = wanted.clamp(self.limits[0], self.limits[1]);
        // At a limit nothing builds up that would only push further past it.
        if (wanted - given) * more <= T::zero() { next.integral += more }
        *state = next;
        Ok(given)
    }
}
