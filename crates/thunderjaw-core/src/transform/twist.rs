//! Small motions and velocities, in the plane and in space.

#[cfg(feature = "serde")]
use super::stored;
use crate::error::finite;
use crate::{Float, Result, Vector, Vector2, Vector3};
use core::ops::Mul;

/// A motion in the plane, or a velocity: how far a frame moves along its own
/// axes, and how far it turns meanwhile.
///
/// As a motion it is in metres and radians. As a velocity it is in m/s and
/// rad/s, and times a number of seconds it is a motion.
/// [`Transform2::exp`](crate::Transform2::exp) says where a motion ends.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(bound = "", try_from = "stored::Twist2<T>")
)]
pub struct Twist2<T: Float = f64> {
    /// The straight part, along the frame's own x and y.
    pub linear: Vector2<T>,
    /// The turn, positive anticlockwise. A motion may turn more than once
    /// around, so it is not wrapped.
    pub angular: T,
}

/// A motion in space, or a velocity: how far a frame moves along its own
/// axes, and how far it turns about them meanwhile.
///
/// As a motion it is in metres and radians. As a velocity it is in m/s and
/// rad/s, and times a number of seconds it is a motion:
///
/// ```
/// use std::f64::consts::FRAC_PI_2;
/// use thunderjaw_core::{Transform3, Twist3};
///
/// // A rover drives at 0.5 m/s and turns left, a quarter turn in 10 s. It
/// // keeps to a circle, and ends as far ahead as it is to the left.
/// let velocity = Twist3::planar(0.5, 0.0, FRAC_PI_2 / 10.0);
/// let start = Transform3::identity();
/// let end = start.plus(&(velocity * 10.0));
///
/// let radius = 0.5 * 10.0 / FRAC_PI_2;
/// assert!((end.translation.x - radius).abs() < 1e-12);
/// assert!((end.translation.y - radius).abs() < 1e-12);
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(bound = "", try_from = "stored::Twist3<T>")
)]
pub struct Twist3<T: Float = f64> {
    /// The straight part, along the frame's own axes.
    pub linear: Vector3<T>,
    /// The turn: the axis it is about, as long as the turn is large.
    pub angular: Vector3<T>,
}

impl<T: Float> Twist2<T> {
    /// No motion, or standing still.
    pub fn zero() -> Self {
        Self::default()
    }

    /// The three numbers x, y and turn, as covariances order them.
    pub fn to_vector(self) -> Vector<T, 3> {
        Vector::<T, 3>::new(self.linear.x, self.linear.y, self.angular)
    }

    /// The twist with these three numbers: x, y and turn.
    pub fn from_vector(numbers: &Vector<T, 3>) -> Self {
        Self {
            linear: numbers.xy(),
            angular: numbers.z,
        }
    }

    /// The same twist in another number type.
    pub fn cast<U: Float>(&self) -> Twist2<U> {
        Twist2::from_vector(&self.to_vector().map(|value| U::lit(value.to_f64())))
    }

    /// Whether every number in it is finite.
    pub fn is_finite(&self) -> bool {
        self.to_vector().iter().all(|value| value.is_finite())
    }
}

impl<T: Float> Twist3<T> {
    /// Refuses NaN and infinity, and says where it was.
    pub(crate) fn check_finite(&self) -> Result<()> {
        finite("linear", self.linear.as_slice())?;
        finite("angular", self.angular.as_slice())
    }

    /// No motion, or standing still.
    pub fn zero() -> Self {
        Self::default()
    }

    /// A motion along the floor, which is all that a robot on wheels has.
    pub fn planar(forward: T, sideways: T, turn: T) -> Self {
        let zero = T::zero();
        Self {
            linear: Vector3::new(forward, sideways, zero),
            angular: Vector3::new(zero, zero, turn),
        }
    }

    /// The six numbers x, y and z, then the turns about x, y and z, as
    /// covariances order them.
    pub fn to_vector(self) -> Vector<T, 6> {
        let (v, w) = (self.linear, self.angular);
        Vector::<T, 6>::new(v.x, v.y, v.z, w.x, w.y, w.z)
    }

    /// The twist with these six numbers, in the order of
    /// [`to_vector`](Self::to_vector).
    pub fn from_vector(numbers: &Vector<T, 6>) -> Self {
        Self {
            linear: numbers.fixed_rows::<3>(0).into(),
            angular: numbers.fixed_rows::<3>(3).into(),
        }
    }

    /// The same twist in another number type.
    pub fn cast<U: Float>(&self) -> Twist3<U> {
        Twist3::from_vector(&self.to_vector().map(|value| U::lit(value.to_f64())))
    }

    /// Whether every number in it is finite.
    pub fn is_finite(&self) -> bool {
        self.to_vector().iter().all(|value| value.is_finite())
    }
}

/// A velocity held for this many seconds is a motion. A motion times a
/// share is that share of it.
impl<T: Float> Mul<T> for Twist2<T> {
    type Output = Self;

    fn mul(self, times: T) -> Self {
        Self {
            linear: self.linear * times,
            angular: self.angular * times,
        }
    }
}

/// A velocity held for this many seconds is a motion. A motion times a
/// share is that share of it.
impl<T: Float> Mul<T> for Twist3<T> {
    type Output = Self;

    fn mul(self, times: T) -> Self {
        Self {
            linear: self.linear * times,
            angular: self.angular * times,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_straight_part_comes_first() {
        fn check<T: Float>() {
            let l = T::lit;
            let six = Vector::<T, 6>::from_fn(|i, _| l(i as f64 + 1.0));
            let twist = Twist3::from_vector(&six);
            assert_eq!(twist.linear, Vector3::new(l(1.0), l(2.0), l(3.0)));
            assert_eq!(twist.angular, Vector3::new(l(4.0), l(5.0), l(6.0)));
            assert_eq!(twist.to_vector(), six);

            let three = six.fixed_rows::<3>(0).into();
            let twist = Twist2::from_vector(&three);
            assert_eq!(twist.linear, Vector2::new(l(1.0), l(2.0)));
            assert_eq!((twist.angular, twist.to_vector()), (l(3.0), three));

            let floor = Twist3::planar(l(1.0), l(2.0), l(3.0));
            let numbers = [1.0, 2.0, 0.0, 0.0, 0.0, 3.0].map(l);
            assert_eq!(floor.to_vector(), Vector::<T, 6>::from(numbers));
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn a_velocity_times_a_time_is_a_motion() {
        fn check<T: Float>() {
            let l = T::lit;
            let numbers = Vector::<T, 6>::from_fn(|i, _| l(i as f64));
            let moved = Twist3::from_vector(&numbers) * l(2.0);
            assert_eq!(moved.to_vector(), numbers * l(2.0));
            let moved = Twist2::from_vector(&numbers.fixed_rows::<3>(0).into()) * l(2.0);
            assert_eq!(moved.to_vector(), Vector3::new(l(0.0), l(2.0), l(4.0)));
            assert_eq!(Twist3::<T>::zero() * l(5.0), Twist3::zero());
            assert_eq!(Twist2::<T>::zero() * l(5.0), Twist2::zero());
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn a_cast_keeps_what_the_other_type_can_hold() {
        let twist = Twist3::from_vector(&Vector::<f64, 6>::from_fn(|i, _| 0.1 * i as f64));
        let single: Twist3<f32> = twist.cast();
        assert_eq!(single.angular.x, 0.1_f32 * 3.0);
        assert_eq!(single.cast::<f64>().cast(), single);
        let single: Twist2<f32> = Twist2::from_vector(&Vector3::new(0.1, 0.2, 9.9)).cast();
        assert_eq!(single.to_vector(), Vector3::new(0.1, 0.2, 9.9));
        assert_eq!(single.cast::<f64>().cast(), single);
    }

    #[test]
    fn a_number_that_is_not_finite_is_found_wherever_it_is() {
        fn check<T: Float>() {
            assert!(Twist2::<T>::zero().is_finite() && Twist3::<T>::zero().is_finite());
            for bad in [T::INFINITY, -T::INFINITY, T::zero() / T::zero()] {
                for place in 0..6 {
                    let mut numbers = Vector::<T, 6>::zeros();
                    numbers[place] = bad;
                    assert!(!Twist3::from_vector(&numbers).is_finite());
                    let three = numbers.fixed_rows::<3>(place / 3 * 3).into();
                    assert!(!Twist2::from_vector(&three).is_finite());
                }
            }
        }
        check::<f32>();
        check::<f64>();
    }
}
