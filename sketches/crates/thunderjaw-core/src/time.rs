use crate::Float;
use core::ops::{Add, Mul, Sub};

/// An instant in simulation time: nanoseconds since the start.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Time(i64);

/// A signed length of time. Not `std::time::Duration`, which cannot be negative.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Duration(i64);

impl Time {
    pub const ZERO: Self = Self(0);
    pub const fn from_nanos(nanos: i64) -> Self { Self(nanos) }
    pub const fn as_nanos(self) -> i64 { self.0 }
}

impl Duration {
    pub const ZERO: Self = Self(0);
    pub const fn from_nanos(nanos: i64) -> Self { Self(nanos) }
    pub const fn from_millis(millis: i64) -> Self { Self(millis * 1_000_000) }
    /// The step of a loop, rounded to a whole nanosecond: 500 Hz gives exactly 2 ms.
    pub const fn from_hz(hz: u32) -> Self { Self(1_000_000_000 / hz as i64) }

    /// The nearest whole nanosecond, for a length that arrives as a number, as in Python.
    pub fn from_secs(secs: f64) -> Self { Self(nalgebra::ComplexField::round(secs * 1e9) as i64) }

    pub const fn as_nanos(self) -> i64 { self.0 }
    /// Seconds, for use inside an equation. Never add these up: add `Duration`s instead.
    pub fn as_secs<T: Float>(self) -> T { T::lit(self.0 as f64 * 1e-9) }
    /// How many whole steps fit, which is how a sensor's rate divides the clock.
    pub const fn div_steps(self, step: Self) -> i64 { self.0 / step.0 }
}

impl Add<Duration> for Time {
    type Output = Time;
    fn add(self, by: Duration) -> Time { Time(self.0.saturating_add(by.0)) }
}

impl Sub for Time {
    type Output = Duration;
    fn sub(self, earlier: Time) -> Duration { Duration(self.0.saturating_sub(earlier.0)) }
}

impl Add for Duration {
    type Output = Duration;
    fn add(self, more: Duration) -> Duration { Duration(self.0.saturating_add(more.0)) }
}

impl Sub for Duration {
    type Output = Duration;
    fn sub(self, less: Duration) -> Duration { Duration(self.0.saturating_sub(less.0)) }
}

impl Mul<i64> for Duration {
    type Output = Duration;
    fn mul(self, times: i64) -> Duration { Duration(self.0.saturating_mul(times)) }
}
// Also Time - Duration.

/// Seconds in a text file, where people read and write them, and whole nanoseconds in a log.
/// Seconds come back as the same nanosecond for anything shorter than a hundred days.
#[cfg(feature = "serde")]
mod stored {
    use super::{Duration, Time};
    use serde::{Deserialize, Deserializer, Serialize, Serializer};

    impl Serialize for Duration {
        fn serialize<S: Serializer>(&self, to: S) -> Result<S::Ok, S::Error> {
            if to.is_human_readable() { to.serialize_f64(self.0 as f64 / 1e9) } else { to.serialize_i64(self.0) }
        }
    }

    impl<'de> Deserialize<'de> for Duration {
        fn deserialize<D: Deserializer<'de>>(from: D) -> Result<Self, D::Error> {
            if from.is_human_readable() { f64::deserialize(from).map(Self::from_secs) } else { i64::deserialize(from).map(Self) }
        }
    }

    impl Serialize for Time {
        fn serialize<S: Serializer>(&self, to: S) -> Result<S::Ok, S::Error> { Duration(self.0).serialize(to) }
    }

    impl<'de> Deserialize<'de> for Time {
        fn deserialize<D: Deserializer<'de>>(from: D) -> Result<Self, D::Error> {
            Duration::deserialize(from).map(|since| Self(since.0))
        }
    }
}
