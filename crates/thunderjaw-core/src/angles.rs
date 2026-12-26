//! Angles in radians: wrapping one, the turn between two, and which numbers
//! of a vector are angles.

use crate::Float;

/// The same direction as an angle within (-π, π], in radians.
///
/// An angle that is already there comes back as it was, to the last bit. One
/// that is not finite gives NaN, since it points nowhere.
///
/// ```
/// use std::f64::consts::{FRAC_PI_2, PI};
/// use thunderjaw_core::wrap_angle;
///
/// assert_eq!(wrap_angle(PI + FRAC_PI_2), -FRAC_PI_2);
/// assert_eq!(wrap_angle(-PI), PI);
/// ```
pub fn wrap_angle<T: Float>(angle: T) -> T {
    let (half_turn, turn) = (T::pi(), T::two_pi());
    // Nothing here is rounded, so the result cannot end up outside. A
    // remainder is always a number that the type holds, and so is the
    // difference of two numbers within a factor of two of each other.
    // Taking away a rounded count of turns would be off by the rounding.
    let left = angle % turn;
    if left > half_turn {
        left - turn
    } else if left <= -half_turn {
        left + turn
    } else {
        left
    }
}

/// The shortest turn that takes one direction to another, in radians within
/// (-π, π]. It is positive when the turn is anticlockwise, seen from above.
///
/// Two directions exactly opposite are half a turn apart either way, and
/// the answer is then π.
///
/// ```
/// use thunderjaw_core::angle_between;
///
/// // From just left of straight back to just right of it.
/// let turn: f64 = angle_between(3.0, -3.0);
/// assert!((turn - 0.283185).abs() < 1e-6);
/// ```
pub fn angle_between<T: Float>(from: T, to: T) -> T {
    wrap_angle(to - from)
}

/// Which numbers of a vector are angles.
///
/// A filter or a controller that takes the difference of two vectors must
/// take the difference of two angles the short way round. This says for
/// which numbers that is.
///
/// ```
/// use std::f64::consts::PI;
/// use thunderjaw_core::Angles;
///
/// // A pose in the plane: x, y and the heading.
/// const POSE: Angles = Angles::at(&[2]);
///
/// let mut pose = [40.0, 7.0, 2.5 * PI];
/// POSE.wrap(&mut pose);
/// assert_eq!(pose, [40.0, 7.0, 0.5 * PI]);
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct Angles(u64);

impl Angles {
    /// No number is an angle, as for a position or a velocity.
    pub const NONE: Self = Self(0);

    /// The numbers at these places are angles, counted from zero.
    ///
    /// # Panics
    ///
    /// If a place is 64 or more. For a constant, that is an error when
    /// compiling:
    ///
    /// ```compile_fail,E0080
    /// const TOO_FAR: thunderjaw_core::Angles = thunderjaw_core::Angles::at(&[64]);
    /// println!("{TOO_FAR:?}");
    /// ```
    pub const fn at(places: &[usize]) -> Self {
        let mut mask = 0;
        let mut i = 0;
        // A constant function cannot use `for` yet.
        while i < places.len() {
            assert!(
                places[i] < u64::BITS as usize,
                "an angle must be one of the first 64 numbers of a vector"
            );
            mask |= 1 << places[i];
            i += 1;
        }
        Self(mask)
    }

    /// Whether the number at this place is an angle.
    pub const fn contains(self, place: usize) -> bool {
        place < u64::BITS as usize && self.0 >> place & 1 == 1
    }

    /// The places of the angles, in order.
    pub fn places(self) -> impl Iterator<Item = usize> {
        let mut left = self.0;
        core::iter::from_fn(move || {
            let place = left.trailing_zeros() as usize;
            left &= left.checked_sub(1)?; // drops the lowest place, if any is left
            Some(place)
        })
    }

    /// Wraps each angle of a vector into (-π, π], and leaves its other
    /// numbers alone. A place past the end of the vector is passed over.
    pub fn wrap<T: Float>(self, vector: &mut [T]) {
        for place in self.places() {
            if let Some(angle) = vector.get_mut(place) {
                *angle = wrap_angle(*angle);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The number this many steps further from zero, each to the next
    /// number that the type holds.
    fn further_f32(from: f32, steps: i32) -> f32 {
        f32::from_bits(from.to_bits().wrapping_add_signed(steps))
    }
    fn further_f64(from: f64, steps: i32) -> f64 {
        f64::from_bits(from.to_bits().wrapping_add_signed(steps.into()))
    }

    #[test]
    fn a_wrapped_angle_is_never_outside() {
        // Beside an odd number of half turns, a rounding of any kind can
        // push the result over the edge.
        fn check<T: Float>(further: fn(T, i32) -> T) {
            for turns in -1000..=1000 {
                let half_turns = T::pi() * T::lit(f64::from(2 * turns + 1));
                for steps in -6..=6 {
                    let angle = further(half_turns, steps);
                    let wrapped = wrap_angle(angle);
                    assert!(
                        wrapped > -T::pi() && wrapped <= T::pi(),
                        "{angle} gave {wrapped}"
                    );
                }
            }
        }
        check(further_f32);
        check(further_f64);
    }

    #[test]
    fn an_angle_inside_comes_back_as_it_was() {
        fn check<T: Float>(just_inside: T) {
            for angle in [T::pi(), just_inside, T::lit(-1e-30), T::zero(), T::one()] {
                assert_eq!(wrap_angle(angle), angle);
            }
            assert_eq!(wrap_angle(-T::pi()), T::pi());
        }
        check(-further_f32(core::f32::consts::PI, -1));
        check(-further_f64(core::f64::consts::PI, -1));
    }

    #[test]
    fn whole_turns_make_no_difference() {
        fn check<T: Float>() {
            for turns in -1000..=1000 {
                for tenths in -31..=31 {
                    let angle = T::lit(f64::from(tenths) * 0.1);
                    let turned = angle + T::two_pi() * T::lit(f64::from(turns));
                    // The turns are rounded once and the sum once.
                    let rounding = T::default_epsilon() * (turned.abs() + T::pi());
                    let off = (wrap_angle(turned) - angle).abs();
                    assert!(off <= rounding, "{angle} and {turns} turns: {off} off");
                }
            }
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn a_direction_that_is_not_finite_stays_not_finite() {
        fn check<T: Float>() {
            for angle in [T::INFINITY, -T::INFINITY, T::zero() / T::zero()] {
                assert!(!wrap_angle(angle).is_finite());
            }
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn the_turn_between_two_directions_is_the_short_one() {
        fn check<T: Float>() {
            let quarter = T::frac_pi_2();
            let near = |turn: T, wanted: T| (turn - wanted).abs() < T::lit(1e-6);
            // Anticlockwise is positive, whichever way the angles are written.
            assert!(near(angle_between(T::zero(), quarter), quarter));
            assert!(near(angle_between(quarter, T::zero()), -quarter));
            assert!(near(
                angle_between(T::lit(3.0), T::lit(-3.0)),
                T::lit(0.283_185_3)
            ));
            assert!(near(
                angle_between(T::lit(-3.0), T::lit(3.0)),
                T::lit(-0.283_185_3)
            ));
            assert_eq!(angle_between(T::pi(), T::zero()), T::pi());
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn only_the_named_places_are_wrapped() {
        fn check<T: Float>() {
            let four = T::lit(4.0);
            let wrapped = four - T::two_pi();
            let mut vector = [four; 5];
            Angles::at(&[1, 3]).wrap(&mut vector);
            assert_eq!(vector, [four, wrapped, four, wrapped, four]);
            Angles::NONE.wrap(&mut vector);
            assert_eq!(vector, [four, wrapped, four, wrapped, four]);
            // The last place it can name, on a vector that is long enough
            // and on one that is not.
            let mut long = [four; 65];
            Angles::at(&[63]).wrap(&mut long);
            assert_eq!(long[62..], [four, wrapped, four]);
            Angles::at(&[63]).wrap(&mut long[..63]);
            assert_eq!(long[..63], [four; 63]);
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn places_come_back_in_order() {
        let angles = Angles::at(&[63, 2, 0, 2]);
        assert!(angles.places().eq([0, 2, 63]));
        assert!(Angles::NONE.places().eq([]));
        assert!(angles.contains(2) && !angles.contains(1) && !angles.contains(64));
        assert_eq!(Angles::at(&[]), Angles::NONE);
    }

    #[test]
    #[should_panic(expected = "one of the first 64 numbers")]
    fn a_place_past_the_last_is_refused() {
        let place = core::hint::black_box(64);
        let _ = Angles::at(&[place]);
    }
}
