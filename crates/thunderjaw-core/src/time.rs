//! Instants and lengths of time in a simulation, as whole nanoseconds.
//!
//! A fixed step added a million times lands on exactly the same instant on
//! every machine, which seconds in floating point do not. An `i64` of
//! nanoseconds reaches 292 years either way. At that end a sum stays where
//! it is: it neither wraps round nor panics.

use crate::{Error, Float, Result};
use core::ops::{Add, AddAssign, Mul, Sub, SubAssign};
use nalgebra::ComplexField;

/// An instant in simulation time: whole nanoseconds since the start.
///
/// ```
/// use thunderjaw_core::{Duration, Time};
///
/// let step = Duration::from_hz(500);
/// let mut now = Time::ZERO;
/// for _ in 0..1_000_000 {
///     now += step;
/// }
/// // Exactly, where a million times 0.002 would only be close.
/// assert_eq!(now - Time::ZERO, Duration::from_secs(2000.0));
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Time(i64);

/// A length of time in whole nanoseconds, which may be negative, as the one
/// of the standard library may not.
///
/// ```
/// use thunderjaw_core::Duration;
///
/// // A lidar that turns ten times a second, on a clock of 2 ms.
/// let steps = Duration::from_hz(10).div_steps(Duration::from_millis(2));
/// assert_eq!(steps, 50);
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Duration(i64);

const NANOS_IN_A_SECOND: i64 = 1_000_000_000;

impl Time {
    /// The start of a simulation.
    pub const ZERO: Self = Self(0);

    /// The instant this many nanoseconds after the start.
    pub const fn from_nanos(nanos: i64) -> Self {
        Self(nanos)
    }

    /// Nanoseconds since the start.
    pub const fn as_nanos(self) -> i64 {
        self.0
    }
}

impl Duration {
    /// No time at all.
    pub const ZERO: Self = Self(0);

    /// This many nanoseconds.
    pub const fn from_nanos(nanos: i64) -> Self {
        Self(nanos)
    }

    /// This many milliseconds.
    pub const fn from_millis(millis: i64) -> Self {
        Self(millis.saturating_mul(1_000_000))
    }

    /// The step of something that happens this many times a second, to the
    /// nearest nanosecond: 500 Hz gives exactly 2 ms.
    ///
    /// # Panics
    ///
    /// If `hz` is zero, or more than a billion, whose step would round to
    /// nothing.
    pub const fn from_hz(hz: u32) -> Self {
        let hz = hz as i64;
        assert!(
            hz >= 1 && hz <= NANOS_IN_A_SECOND,
            "a rate must be from 1 Hz to 1 GHz"
        );
        Self((NANOS_IN_A_SECOND + hz / 2) / hz)
    }

    /// This many seconds, to the nearest nanosecond, for a length written in
    /// a program. For one that comes from outside, use
    /// [`try_from_secs`](Self::try_from_secs).
    ///
    /// # Panics
    ///
    /// If `secs` is not finite, or more than 292 years either way.
    #[track_caller]
    pub fn from_secs(secs: f64) -> Self {
        match Self::try_from_secs(secs) {
            Ok(length) => length,
            Err(error) => panic!("{error}"),
        }
    }

    /// This many seconds, to the nearest nanosecond. Refuses a number that is
    /// not finite, or more than 292 years either way.
    pub fn try_from_secs(secs: f64) -> Result<Self> {
        // The end of the range as it is written, which is a little beyond it.
        const LAST: f64 = i64::MAX as f64 / 1e9;
        if !(-LAST..=LAST).contains(&secs) {
            return Err(Error::NotATime { seconds: secs });
        }
        // The whole seconds and the rest are each exact, so the only error is
        // that of `secs` itself. `secs * 1e9` would add another as large,
        // which costs some lengths a nanosecond from 48 days on.
        let whole = secs as i64;
        let rest = ComplexField::round((secs - whole as f64) * 1e9) as i64;
        let nanos = whole.saturating_mul(NANOS_IN_A_SECOND);
        Ok(Self(nanos.saturating_add(rest)))
    }

    /// How many nanoseconds it is.
    pub const fn as_nanos(self) -> i64 {
        self.0
    }

    /// How many seconds it is, for use inside an equation.
    ///
    /// Add up lengths of time and not these numbers, whose roundings would
    /// add up too. A length under 97 days comes back from its seconds in
    /// `f64` to the nanosecond.
    pub fn as_secs<T: Float>(self) -> T {
        // Dividing gives the nearest number to the true one. Multiplying by
        // 1e-9 would not, for no `f64` is exactly 1e-9.
        T::lit(self.0 as f64 / 1e9)
    }

    /// How many whole steps fit in it, rounded down, which is how the rate
    /// of a sensor divides the clock.
    ///
    /// # Panics
    ///
    /// If `step` is not longer than zero.
    pub const fn div_steps(self, step: Self) -> i64 {
        assert!(step.0 > 0, "a step must be longer than zero");
        self.0.div_euclid(step.0)
    }
}

impl Add<Duration> for Time {
    type Output = Self;

    fn add(self, length: Duration) -> Self {
        Self(self.0.saturating_add(length.0))
    }
}

impl Sub<Duration> for Time {
    type Output = Self;

    fn sub(self, length: Duration) -> Self {
        Self(self.0.saturating_sub(length.0))
    }
}

/// How long after `earlier` this is.
impl Sub for Time {
    type Output = Duration;

    fn sub(self, earlier: Self) -> Duration {
        Duration(self.0.saturating_sub(earlier.0))
    }
}

impl Add for Duration {
    type Output = Self;

    fn add(self, more: Self) -> Self {
        Self(self.0.saturating_add(more.0))
    }
}

impl Sub for Duration {
    type Output = Self;

    fn sub(self, less: Self) -> Self {
        Self(self.0.saturating_sub(less.0))
    }
}

impl Mul<i64> for Duration {
    type Output = Self;

    fn mul(self, times: i64) -> Self {
        Self(self.0.saturating_mul(times))
    }
}

impl AddAssign<Duration> for Time {
    fn add_assign(&mut self, length: Duration) {
        *self = *self + length;
    }
}

impl SubAssign<Duration> for Time {
    fn sub_assign(&mut self, length: Duration) {
        *self = *self - length;
    }
}

impl AddAssign for Duration {
    fn add_assign(&mut self, more: Self) {
        *self = *self + more;
    }
}

impl SubAssign for Duration {
    fn sub_assign(&mut self, less: Self) {
        *self = *self - less;
    }
}

/// Seconds in a text file, where people read and write them, and whole
/// nanoseconds in a binary one.
#[cfg(feature = "serde")]
mod stored {
    use super::{Duration, Time};
    use serde::{Deserialize, Deserializer, Serialize, Serializer, de::Error};

    impl Serialize for Duration {
        fn serialize<S: Serializer>(&self, to: S) -> Result<S::Ok, S::Error> {
            if to.is_human_readable() {
                to.serialize_f64(self.as_secs())
            } else {
                to.serialize_i64(self.0)
            }
        }
    }

    impl<'de> Deserialize<'de> for Duration {
        fn deserialize<D: Deserializer<'de>>(from: D) -> Result<Self, D::Error> {
            if from.is_human_readable() {
                Self::try_from_secs(f64::deserialize(from)?).map_err(D::Error::custom)
            } else {
                i64::deserialize(from).map(Self)
            }
        }
    }

    impl Serialize for Time {
        fn serialize<S: Serializer>(&self, to: S) -> Result<S::Ok, S::Error> {
            Duration(self.0).serialize(to)
        }
    }

    impl<'de> Deserialize<'de> for Time {
        fn deserialize<D: Deserializer<'de>>(from: D) -> Result<Self, D::Error> {
            Duration::deserialize(from).map(|since| Self(since.0))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 2^23 seconds, which is 97 days. From here on two neighbouring `f64`
    /// are more than a nanosecond apart.
    const DAYS_97: i64 = (1 << 23) * NANOS_IN_A_SECOND;

    #[test]
    fn a_million_steps_land_on_the_instant() {
        let step = Duration::from_millis(2);
        let (mut now, mut left) = (Time::ZERO, Duration::from_secs(2000.0));
        for _ in 0..1_000_000 {
            now += step;
            left -= step;
        }
        assert_eq!(now, Time::from_nanos(2_000_000_000_000));
        assert_eq!(left, Duration::ZERO);
        assert_eq!((now - Time::ZERO).div_steps(step), 1_000_000);
    }

    #[test]
    fn a_rate_gives_the_nearest_nanosecond() {
        assert_eq!(Duration::from_hz(500), Duration::from_millis(2));
        for hz in 1..100_000 {
            let nanos = Duration::from_hz(hz).as_nanos();
            // Twice the distance to the true step, in units of 1/hz.
            let off = 2 * (nanos * i64::from(hz) - NANOS_IN_A_SECOND);
            assert!(off.abs() <= i64::from(hz), "{hz} Hz gave {nanos} ns");
        }
    }

    #[test]
    fn a_length_under_97_days_comes_back_from_its_seconds() {
        let comes_back = |nanos: i64| {
            for length in [Duration(nanos), Duration(-nanos)] {
                assert_eq!(Duration::from_secs(length.as_secs()), length);
            }
        };
        for nanos in (0..1000).chain(DAYS_97 - 1000..DAYS_97) {
            comes_back(nanos);
        }
        // Spread over the range by the golden ratio, which repeats nothing.
        for i in 0..200_000_u64 {
            let spread = i.wrapping_mul(0x9e37_79b9_7f4a_7c15);
            comes_back((spread % DAYS_97 as u64) as i64);
        }
    }

    #[test]
    fn seconds_are_the_nearest_number() {
        fn check<T: Float>() {
            for (millis, secs) in [(2, 0.002), (-7, -0.007), (1001, 1.001), (0, 0.0)] {
                assert_eq!(Duration::from_millis(millis).as_secs::<T>(), T::lit(secs));
            }
        }
        check::<f32>();
        check::<f64>();
        // Half a nanosecond goes to the one further from zero.
        for (secs, nanos) in [(0.4e-9, 0), (0.6e-9, 1), (-0.6e-9, -1), (0.5e-9, 1)] {
            assert_eq!(Duration::from_secs(secs).as_nanos(), nanos);
        }
    }

    #[test]
    fn what_is_no_time_is_refused() {
        // The number that the end of the range is written as, and the next.
        let last = 9_223_372_036.854_776_f64;
        assert_eq!(Duration::try_from_secs(last), Ok(Duration(i64::MAX)));
        assert_eq!(Duration::try_from_secs(-last), Ok(Duration(i64::MIN)));
        for secs in [last.next_up(), 1e300, f64::INFINITY] {
            for secs in [secs, -secs] {
                let refused = Duration::try_from_secs(secs);
                assert_eq!(refused, Err(Error::NotATime { seconds: secs }));
            }
        }
        assert!(Duration::try_from_secs(f64::NAN).is_err());
    }

    #[test]
    #[should_panic = "NaN"]
    fn a_length_in_a_program_must_be_one() {
        Duration::from_secs(f64::NAN);
    }

    #[test]
    #[should_panic = "from 1 Hz to 1 GHz"]
    fn a_rate_of_zero_has_no_step() {
        Duration::from_hz(0);
    }

    #[test]
    #[should_panic = "from 1 Hz to 1 GHz"]
    fn a_rate_whose_step_is_nothing_is_none() {
        assert_eq!(Duration::from_hz(1_000_000_000), Duration(1));
        Duration::from_hz(1_000_000_001);
    }

    #[test]
    #[should_panic = "longer than zero"]
    fn a_step_has_a_length() {
        Duration::from_millis(1).div_steps(Duration::ZERO);
    }

    #[test]
    fn steps_are_rounded_down_before_the_start_too() {
        let step = Duration::from_millis(2);
        for (nanos, steps) in [(3_999_999, 1), (4_000_000, 2), (-1, -1), (-2_000_001, -2)] {
            assert_eq!(Duration(nanos).div_steps(step), steps);
        }
        assert_eq!(Duration(i64::MIN).div_steps(Duration(1)), i64::MIN);
    }

    #[test]
    fn a_sum_stays_at_the_end_of_the_range() {
        let (first, last) = (Duration(i64::MIN), Duration(i64::MAX));
        let one = Duration(1);
        assert_eq!((last + one, first - one), (last, first));
        assert_eq!((last * 2, first * 2, first * -1), (last, first, last));
        assert_eq!(Duration::from_millis(i64::MAX), last);
        assert_eq!(Duration::from_millis(i64::MIN), first);
        assert_eq!(Time(i64::MAX) + one, Time(i64::MAX));
        assert_eq!(Time(i64::MIN) - one, Time(i64::MIN));
        assert_eq!(Time(i64::MAX) - Time(-1), last);
        assert_eq!(Time(i64::MIN) - Time(1), first);
    }

    #[test]
    fn the_operators_agree() {
        let (now, length) = (Time(5_000), Duration(700));
        assert_eq!((now + length) - now, length);
        assert_eq!((now - length) + length, now);
        assert_eq!(length * 3, length + length + length);
        let (mut later, mut longer) = (now, length);
        later -= length;
        longer += length;
        assert_eq!((later, longer), (Time(4_300), Duration(1_400)));
    }
}
