use crate::{Angles, MeasurementModel};
use thunderjaw_core::{
    Float, Matrix, Odometry, Point2, PositionFix, RangeBearing, Transform2, Vector, Vector2,
};

/// Reads the position itself, as GPS does. Works for any state that begins with its position.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Position<const D: usize, T: Float = f64> {
    pub covariance: Matrix<T, D, D>,
}

impl<const D: usize, T: Float> Position<D, T> {
    /// The model of one fix, and its numbers. In the plane the height is left out.
    pub fn of(fix: &PositionFix<T>) -> (Self, Vector<T, D>) {
        const { assert!(D <= 3) }
        let covariance = fix.covariance.fixed_view::<D, D>(0, 0).into_owned();
        (Self { covariance }, fix.position.coords.fixed_rows::<D>(0).into_owned())
    }
}

impl<const D: usize, const N: usize, T: Float> MeasurementModel<N, D, T> for Position<D, T> {
    const LINEAR: bool = true;

    fn predict(&self, state: &Vector<T, N>) -> Vector<T, D> {
        const { assert!(N >= D, "the state must begin with a position in D dimensions") }
        state.fixed_rows::<D>(0).into_owned()
    }
    fn noise(&self) -> Matrix<T, D, D> { self.covariance }
    fn jacobian(&self, _: &Vector<T, N>) -> Matrix<T, D, N> { Matrix::identity() }
}

/// Reads how far away a landmark at a known place is, and in which direction. Works for any
/// state that begins with x, y and heading.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Landmark<T: Float = f64> {
    pub place: Point2<T>,
    pub body_to_sensor: Transform2<T>,
    pub range_deviation: T,
    pub bearing_deviation: T,
}

impl<T: Float> Landmark<T> {
    pub fn of(heard: &RangeBearing<T>, place: Point2<T>, body_to_sensor: Transform2<T>) -> (Self, Vector<T, 2>) {
        let (range_deviation, bearing_deviation) = (heard.range_deviation, heard.bearing_deviation);
        (Self { place, body_to_sensor, range_deviation, bearing_deviation }, [heard.range, heard.bearing].into())
    }

    /// From the sensor to the landmark in the world's axes, and where the sensor sits from the body.
    fn sight<const N: usize>(&self, state: &Vector<T, N>) -> (Vector2<T>, Vector2<T>) {
        const { assert!(N >= 3, "the state must begin with x, y and heading") }
        let (sin, cos) = state[2].sin_cos();
        let arm = self.body_to_sensor.translation;
        let arm = Vector2::new(cos * arm.x - sin * arm.y, sin * arm.x + cos * arm.y);
        (self.place.coords - state.fixed_rows::<2>(0) - arm, arm)
    }
}

impl<const N: usize, T: Float> MeasurementModel<N, 2, T> for Landmark<T> {
    fn angles(&self) -> Angles { Angles::at(&[1]) }

    fn predict(&self, state: &Vector<T, N>) -> Vector<T, 2> {
        let (sight, _) = self.sight(state);
        [sight.norm(), sight.y.atan2(sight.x) - state[2] - self.body_to_sensor.angle].into()
    }

    fn noise(&self) -> Matrix<T, 2, 2> {
        Matrix::from_diagonal(&[self.range_deviation, self.bearing_deviation].map(|d| d * d).into())
    }

    fn jacobian(&self, state: &Vector<T, N>) -> Matrix<T, 2, N> {
        let (sight, arm) = self.sight(state);
        // On top of a landmark the bearing means nothing. A millimetre keeps the numbers sane.
        let range = sight.norm().max(T::lit(1e-3));
        let (toward, left) = (sight / range, Vector2::new(-sight.y, sight.x) / (range * range));
        let swing = Vector2::new(-arm.y, arm.x); // how the sensor moves when the body turns
        let mut h = Matrix::<T, 2, N>::zeros();
        h.fixed_view_mut::<1, 2>(0, 0).copy_from(&-toward.transpose());
        h.fixed_view_mut::<1, 2>(1, 0).copy_from(&-left.transpose());
        h[(0, 2)] = -toward.dot(&swing);
        h[(1, 2)] = -left.dot(&swing) - T::one();
        h
    }
}

/// Reads the forward speed and the turn rate of a `Unicycle`, as wheel odometry does.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodySpeed<T: Float = f64> {
    pub covariance: Matrix<T, 2, 2>,
}

impl<T: Float> BodySpeed<T> {
    pub fn of(wheels: &Odometry<T>) -> (Self, Vector<T, 2>) {
        let flat = [0, 5]; // forward and turn
        let covariance = Matrix::from_fn(|r, c| wheels.twist_covariance[(flat[r], flat[c])]);
        (Self { covariance }, [wheels.twist.linear.x, wheels.twist.angular.z].into())
    }
}

impl<T: Float> MeasurementModel<5, 2, T> for BodySpeed<T> {
    const LINEAR: bool = true;

    fn predict(&self, state: &Vector<T, 5>) -> Vector<T, 2> { [state[3], state[4]].into() }
    fn noise(&self) -> Matrix<T, 2, 2> { self.covariance }
    fn jacobian(&self, _: &Vector<T, 5>) -> Matrix<T, 2, 5> {
        Matrix::from_fn(|r, c| if c == r + 3 { T::one() } else { T::zero() })
    }
}

/// Reads the turn rate of a `Unicycle`, as the z axis of a gyroscope does. It has a bias that
/// this state has no place for, so the deviation should cover it.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", deny_unknown_fields))]
pub struct TurnRate<T: Float = f64> {
    pub deviation: T, // rad/s
}

impl<T: Float> MeasurementModel<5, 1, T> for TurnRate<T> {
    const LINEAR: bool = true;

    fn predict(&self, state: &Vector<T, 5>) -> Vector<T, 1> { [state[4]].into() }
    fn noise(&self) -> Matrix<T, 1, 1> { [self.deviation * self.deviation].into() }
    fn jacobian(&self, _: &Vector<T, 5>) -> Matrix<T, 1, 5> {
        let zero = T::zero();
        [[zero], [zero], [zero], [zero], [T::one()]].into()
    }
}
