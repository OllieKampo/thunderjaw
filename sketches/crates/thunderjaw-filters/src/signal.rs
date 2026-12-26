use crate::{Error, Result, equations};
use core::ops::{Add, Mul, Sub};
use thunderjaw_core::{Duration, Float, Vector, wrap_angle};

/// What a signal filter can smooth: a number, or a vector of them.
pub trait Signal<T: Float>: Copy + Add<Output = Self> + Sub<Output = Self> + Mul<T, Output = Self> {
    fn is_finite(&self) -> bool;
}
impl Signal<f32> for f32 {
    fn is_finite(&self) -> bool { f32::is_finite(*self) }
}
impl Signal<f64> for f64 {
    fn is_finite(&self) -> bool { f64::is_finite(*self) }
}
impl<T: Float, const N: usize> Signal<T> for Vector<T, N> {
    fn is_finite(&self) -> bool { equations::finite(self.as_slice()).is_ok() }
}

/// How much of the old value is left after a step, when it fades by 1/e in `time` seconds. Two
/// short steps fade as much as one long one.
fn left<T: Float>(dt: Duration, time: T) -> Result<T> {
    if dt < Duration::ZERO { Err(Error::Backwards) } else { Ok((-dt.as_secs::<T>() / time).exp()) }
}

/// Lets slow changes through and damps quick ones. First order.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", deny_unknown_fields))]
pub struct LowPass<T: Float = f64> {
    pub cutoff: T, // Hz. A wave this quick comes out 0.7 times as tall
}

impl<T: Float> LowPass<T> {
    /// `smooth` is what the filter remembers. It starts as `None`, and the first reading then
    /// goes through as it is.
    pub fn step<V: Signal<T>>(&self, smooth: &mut Option<V>, reading: V, dt: Duration) -> Result<V> {
        let left = left(dt, T::one() / (T::two_pi() * self.cutoff))?;
        if !reading.is_finite() {
            return Err(Error::NotFinite);
        }
        let next = smooth.map_or(reading, |old| reading + (old - reading) * left);
        *smooth = Some(next);
        Ok(next)
    }
}

/// Blends a rate that is good for a moment but drifts with a reading that is rough but never
/// drifts.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", deny_unknown_fields))]
pub struct Complementary<T: Float = f64> {
    /// Below this many seconds the rate decides, and above it the reading.
    pub crossover: T,
}

impl<T: Float> Complementary<T> {
    pub fn step<V: Signal<T>>(&self, value: &mut Option<V>, rate: V, reading: V, dt: Duration) -> Result<V> {
        let left = left(dt, self.crossover)?;
        if !(rate.is_finite() && reading.is_finite()) {
            return Err(Error::NotFinite);
        }
        let next = value.map_or(reading, |old| reading + (old + rate * dt.as_secs() - reading) * left);
        *value = Some(next);
        Ok(next)
    }

    /// The same for an angle, which takes the short way round.
    pub fn step_angle(&self, value: &mut Option<T>, rate: T, reading: T, dt: Duration) -> Result<T>
    where
        T: Signal<T>,
    {
        let near = value.map_or(reading, |old| old + wrap_angle(reading - old));
        let next = wrap_angle(self.step(value, rate, near, dt)?);
        *value = Some(next);
        Ok(next)
    }
}
