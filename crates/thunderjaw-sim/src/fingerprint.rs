//! One number for the state of a whole simulation, or for a part of a log.

use crate::BodyState;
use thunderjaw_core::{Float, Time};

/// The hash FNV-1a with 64 bits, as RFC 9923 gives it in sections 2 and 5.
///
/// Two states that differ in one number never have the same one, as long as
/// the numbers differ in a single byte, and hardly ever otherwise.
pub(crate) struct Fingerprint(u64);

impl Fingerprint {
    pub(crate) fn new() -> Self {
        Self(0xcbf2_9ce4_8422_2325)
    }

    pub(crate) fn bytes(&mut self, bytes: &[u8]) {
        for byte in bytes {
            self.0 = (self.0 ^ u64::from(*byte)).wrapping_mul(0x100_0000_01b3);
        }
    }

    pub(crate) fn time(&mut self, time: Time) {
        self.bytes(&time.as_nanos().to_le_bytes());
    }

    /// Takes in the 16 numbers of a state: the rotation as x, y, z and w, the
    /// place, the velocity, the turn, and the acceleration.
    pub(crate) fn state<T: Float>(&mut self, state: &BodyState<T>) {
        let (pose, twist) = (&state.pose, &state.twist);
        let numbers = (pose.rotation.coords.iter())
            .chain(pose.translation.iter())
            .chain(twist.linear.iter())
            .chain(twist.angular.iter())
            .chain(state.acceleration.iter());
        self.numbers(numbers);
    }

    /// Takes in numbers one after the other, each as an `f64` with its lowest
    /// byte first.
    pub(crate) fn numbers<'a, T: Float>(&mut self, numbers: impl IntoIterator<Item = &'a T>) {
        for number in numbers {
            self.bytes(&bits(*number).to_le_bytes());
        }
    }

    pub(crate) fn number(&self) -> u64 {
        self.0
    }
}

/// The bits of a number as an `f64`. Every NaN has the same ones here, for
/// they may differ between platforms.
pub(crate) fn bits<T: Float>(number: T) -> u64 {
    match number.to_f64() {
        number if number.is_nan() => f64::NAN.to_bits(),
        number => number.to_bits(),
    }
}

#[cfg(test)]
mod tests {
    use super::Fingerprint;
    use crate::BodyState;
    use thunderjaw_core::{Float, Time, Transform3};

    #[test]
    fn it_is_the_published_hash() {
        let empty = Fingerprint::new().number();
        assert_eq!(empty, 0xcbf2_9ce4_8422_2325);
        // By a second program, in Python, which also gives the value that is
        // published for `foobar`, 0x85944171f73967e8.
        let mut letters = Fingerprint::new();
        letters.bytes(b"thunderj");
        assert_eq!(letters.number(), 0x2029_e088_26d7_6521);
        let mut time = Fingerprint::new();
        time.time(Time::from_nanos(1));
        assert_eq!(time.number(), 0x89cd_3129_1d2a_efa4);
    }

    fn of<T: Float>(state: &BodyState<T>) -> u64 {
        let mut fingerprint = Fingerprint::new();
        fingerprint.state(state);
        fingerprint.number()
    }

    fn one_bit_shows<T: Float>() {
        let place = [0.1, 0.2, 0.3].map(T::lit);
        let from = Transform3::from_translation(place[0], place[1], place[2]);
        let state = BodyState::<T>::at_rest(from);
        let mut seen = vec![of(&state)];
        let little = T::lit(1.0 / (1_u64 << T::BITS) as f64);
        for number in 0..16 {
            let mut other = state;
            let changed = match number {
                0..4 => &mut other.pose.rotation.as_mut_unchecked().coords[number],
                4..7 => &mut other.pose.translation[number - 4],
                7..10 => &mut other.twist.linear[number - 7],
                10..13 => &mut other.twist.angular[number - 10],
                _ => &mut other.acceleration[number - 13],
            };
            *changed = if *changed == T::zero() {
                little
            } else {
                *changed * (T::one() + (little + little))
            };
            assert_ne!(other, state);
            seen.push(of(&other));
        }
        let all = seen.len();
        seen.sort_unstable();
        seen.dedup();
        assert_eq!(seen.len(), all, "each of the 16 numbers counts");
    }

    #[test]
    fn a_change_in_the_last_digit_of_any_number_shows() {
        one_bit_shows::<f32>();
        one_bit_shows::<f64>();
    }
}
