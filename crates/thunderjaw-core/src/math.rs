//! The number every type is generic over, and names for nalgebra's types.

use nalgebra::RealField;
pub use nalgebra::{
    Point, Point2, Point3, SMatrix as Matrix, SVector as Vector, UnitQuaternion as Rotation,
    Vector2, Vector3,
};

/// How fast things fall, in m/s².
///
/// There is one constant, so the simulator, the filters and the dynamics
/// cannot disagree about it. In an equation, write `T::lit(GRAVITY)`.
pub const GRAVITY: f64 = 9.81;

/// The number that every Thunderjaw type and algorithm is generic over:
/// [`f32`] or [`f64`], and nothing else.
///
/// `f64` is the default type, so most code never names it. An algorithm
/// stays in one type from start to end, and a value changes type only where
/// something calls a `cast`.
///
/// Its functions, such as `sin` and `sqrt`, come from nalgebra's
/// [`RealField`] and give the same result on every platform. The same call
/// on a plain `f64` goes to the platform's own library, which does not.
/// The exceptions are `max` and `min`, which may return either of the two
/// zeros: use [`larger`](Self::larger) and [`smaller`](Self::smaller).
///
/// ```
/// use thunderjaw_core::Float;
///
/// /// How far something falls in this many seconds, in metres.
/// fn fallen<T: Float>(seconds: T) -> T {
///     T::lit(0.5) * T::lit(thunderjaw_core::GRAVITY) * seconds * seconds
/// }
///
/// assert_eq!(fallen(2.0_f64), 19.62);
/// assert_eq!(fallen(2.0_f32), 19.62);
/// ```
///
/// No other type can implement it, so it can gain a method without breaking
/// anyone:
///
/// ```compile_fail,E0277
/// use thunderjaw_core::{Float, nalgebra::RealField};
///
/// struct Mine<T>(T);
///
/// // Even a number that has all that a `Float` builds on is refused.
/// impl<T> Float for Mine<T>
/// where
///     Self: RealField + Copy + Default,
/// {
///     const INFINITY: Self = panic!();
///     const BITS: u32 = 31;
///     fn lit(_: f64) -> Self {
///         panic!()
///     }
///     fn to_f64(self) -> f64 {
///         panic!()
///     }
/// }
/// ```
pub trait Float: RealField + Copy + Default + private::Sealed {
    /// Infinity, which a range sensor reports where it hit nothing.
    const INFINITY: Self;

    /// How many binary digits the type holds: 24 or 53.
    const BITS: u32;

    /// A constant written in the source, such as `T::lit(0.5)`, rounded to
    /// the nearest number that the type holds.
    fn lit(value: f64) -> Self;

    /// The same number as an `f64`, which holds every `f32` exactly.
    fn to_f64(self) -> f64;

    /// The larger of two numbers, the same on every platform.
    ///
    /// Zero counts as larger than minus zero, where `max` may return either.
    /// If one of the two is NaN, this is the other one. These are the rules
    /// of `maximumNumber` in IEEE 754-2019.
    fn larger(self, other: Self) -> Self {
        let first = self > other || (self == other && self.is_sign_positive());
        if first || other.to_f64().is_nan() {
            self
        } else {
            other
        }
    }

    /// The smaller of two numbers, the same on every platform.
    ///
    /// Minus zero counts as smaller than zero, where `min` may return
    /// either. If one of the two is NaN, this is the other one. These are
    /// the rules of `minimumNumber` in IEEE 754-2019.
    fn smaller(self, other: Self) -> Self {
        let first = self < other || (self == other && self.is_sign_negative());
        if first || other.to_f64().is_nan() {
            self
        } else {
            other
        }
    }
}

impl Float for f32 {
    const INFINITY: Self = f32::INFINITY;
    const BITS: u32 = f32::MANTISSA_DIGITS;

    fn lit(value: f64) -> Self {
        value as f32
    }

    fn to_f64(self) -> f64 {
        f64::from(self)
    }
}

impl Float for f64 {
    const INFINITY: Self = f64::INFINITY;
    const BITS: u32 = f64::MANTISSA_DIGITS;

    fn lit(value: f64) -> Self {
        value
    }

    fn to_f64(self) -> f64 {
        self
    }
}

mod private {
    /// Outside this crate nothing can name it, so nothing can implement it.
    #[cfg(not(feature = "serde"))]
    pub trait Sealed {}
    /// The same, and with `serde` on it also says that every number can be
    /// read and written, so that no signature has to ask for it.
    #[cfg(feature = "serde")]
    pub trait Sealed: serde::Serialize + serde::de::DeserializeOwned {}
    impl Sealed for f32 {}
    impl Sealed for f64 {}
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_constant_is_rounded_to_the_nearest_number() {
        // This is just above a third, and nearer than the f32 below it.
        assert_eq!(f32::lit(1.0 / 3.0).to_bits(), 0x3eaa_aaab);
        assert_eq!(f32::lit(0.1), 0.1_f32);
        assert_eq!(f64::lit(0.1), 0.1_f64);
    }

    #[test]
    fn every_f32_comes_back_from_f64() {
        for value in [0.1, -1e-45, f32::MAX, f32::MIN_POSITIVE, f32::INFINITY] {
            assert_eq!(f32::lit(value.to_f64()), value);
        }
        assert!(f32::lit(f32::NAN.to_f64()).is_nan());
    }

    #[test]
    fn infinity_is_over_every_number() {
        fn check<T: Float>(largest: T) {
            assert!(T::INFINITY > largest && !T::INFINITY.is_finite());
        }
        check(f32::MAX);
        check(f64::MAX);
    }

    #[test]
    fn the_larger_and_the_smaller_are_the_same_whichever_comes_first() {
        fn check<T: Float>() {
            let (zero, nan) = (T::zero(), T::zero() / T::zero());
            // The smaller of each pair comes first.
            let pairs = [
                (-zero, zero),
                (-T::one(), -zero),
                (T::lit(0.1), T::lit(0.2)),
                (-T::INFINITY, T::INFINITY),
            ];
            // As bits, because the two zeros are equal as numbers.
            let bits = |value: T| value.to_f64().to_bits();
            for (low, high) in pairs {
                for (a, b) in [(low, high), (high, low)] {
                    assert_eq!(bits(a.larger(b)), bits(high), "of {a} and {b}");
                    assert_eq!(bits(a.smaller(b)), bits(low), "of {a} and {b}");
                }
                for (a, b) in [(low, nan), (nan, low)] {
                    assert_eq!(bits(a.larger(b)), bits(low), "of {a} and {b}");
                    assert_eq!(bits(a.smaller(b)), bits(low), "of {a} and {b}");
                }
            }
            assert!(nan.larger(nan).to_f64().is_nan());
            assert!(nan.smaller(nan).to_f64().is_nan());
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn the_digits_are_those_of_the_type() {
        // From two to the power of the digits on, whole numbers have gaps.
        fn check<T: Float>() {
            let most = T::lit((1_u64 << T::BITS) as f64);
            assert!(most - T::one() != most, "a digit too many");
            assert!(most + T::one() == most, "a digit too few");
        }
        check::<f32>();
        check::<f64>();
    }
}
