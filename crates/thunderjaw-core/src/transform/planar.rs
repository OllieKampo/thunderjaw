//! Transforms in the plane, for robots that stay on the floor.

#[cfg(feature = "serde")]
use super::stored;
use crate::{Float, Matrix, Point2, Rotation, Transform3, Twist2, Vector2, Vector3};
use crate::{angle_between, wrap_angle};
use core::ops::Mul;
use nalgebra::Quaternion;

/// A rigid transform in the plane: a turn and a shift.
///
/// It is the pose of one frame in another, and it is named after both.
/// `world_to_robot` is the pose of the robot in the world. The world is then
/// the *parent* frame and the robot the *child*. Such names chain when they
/// are read from left to right:
///
/// ```
/// use std::f64::consts::FRAC_PI_2;
/// use thunderjaw_core::{Point2, Transform2};
///
/// // A robot 2 m along x that faces left, with a scanner 0.5 m ahead.
/// let world_to_robot = Transform2::new(FRAC_PI_2, 2.0, 0.0);
/// let robot_to_scanner = Transform2::new(0.0, 0.5, 0.0);
/// let world_to_scanner = world_to_robot * robot_to_scanner;
///
/// // What the scanner sees 4 m ahead of it is 4.5 m to the left.
/// let seen = world_to_scanner.to_parent(Point2::new(4.0, 0.0));
/// assert!((seen - Point2::new(2.0, 4.5)).norm() < 1e-12);
/// ```
///
/// [`Transform3`] is the same in space, with the same methods.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(bound = "", try_from = "stored::Transform2<T>")
)]
pub struct Transform2<T: Float = f64> {
    /// How far the child frame is turned from the parent, in radians,
    /// anticlockwise. It belongs within (-π, π], where every method keeps it.
    pub angle: T,
    /// Where the child frame's origin is in the parent frame, in metres.
    pub translation: Vector2<T>,
}

impl<T: Float> Transform2<T> {
    /// The pose of a frame at this place in its parent, turned by this angle.
    /// The angle is wrapped into (-π, π].
    pub fn new(angle: T, x: T, y: T) -> Self {
        Self {
            angle: wrap_angle(angle),
            translation: Vector2::new(x, y),
        }
    }

    /// No turn and no shift: both frames are in the same place.
    pub fn identity() -> Self {
        Self::new(T::zero(), T::zero(), T::zero())
    }

    /// The same step the other way, from the child frame to the parent.
    pub fn inverse(&self) -> Self {
        let back = -self.direction_to_child(self.translation);
        Self::new(-self.angle, back.x, back.y)
    }

    /// A point given in the child frame, as the parent frame has it.
    pub fn to_parent(&self, point: Point2<T>) -> Point2<T> {
        Point2::from(self.direction_to_parent(point.coords) + self.translation)
    }

    /// A point given in the parent frame, as the child frame has it.
    pub fn to_child(&self, point: Point2<T>) -> Point2<T> {
        Point2::from(self.direction_to_child(point.coords - self.translation))
    }

    /// A direction given in the child frame, as the parent frame has it. A
    /// direction, such as a velocity, is turned and never shifted.
    pub fn direction_to_parent(&self, direction: Vector2<T>) -> Vector2<T> {
        let (sin, cos) = self.angle.sin_cos();
        let (x, y) = (direction.x, direction.y);
        Vector2::new(cos * x - sin * y, sin * x + cos * y)
    }

    /// A direction given in the parent frame, as the child frame has it.
    pub fn direction_to_child(&self, direction: Vector2<T>) -> Vector2<T> {
        let (sin, cos) = self.angle.sin_cos();
        let (x, y) = (direction.x, direction.y);
        Vector2::new(cos * x + sin * y, cos * y - sin * x)
    }

    /// The pose this fraction of the way to another one: 0 is this one, 1
    /// the other. It turns evenly, the shorter way round, and moves in a straight
    /// line. Two poses exactly half a turn apart have no shorter way, and
    /// it then turns anticlockwise.
    pub fn interpolate(&self, to: &Self, fraction: T) -> Self {
        let place = self.translation.lerp(&to.translation, fraction);
        let turn = angle_between(self.angle, to.angle) * fraction;
        Self::new(self.angle + turn, place.x, place.y)
    }

    /// Where a frame ends that starts at the origin and makes this motion,
    /// turning evenly while it moves. It then follows a circle.
    ///
    /// Equations (156) and (158) of Solà, Deray and Atchuthan, "A micro
    /// Lie theory for state estimation in robotics" (2018).
    pub fn exp(motion: &Twist2<T>) -> Self {
        let half = motion.angular * T::lit(0.5);
        let (sin, cos) = half.sin_cos();
        // sin(x)/x, which is 1 at zero.
        let ratio = if half == T::zero() {
            T::one()
        } else {
            sin / half
        };
        let (along, across) = (ratio * cos, ratio * sin);
        let (x, y) = (motion.linear.x, motion.linear.y);
        Self::new(
            motion.angular,
            along * x - across * y,
            across * x + along * y,
        )
    }

    /// The motion that ends here when it starts at the origin, the shorter
    /// way round. It undoes [`exp`](Self::exp) for a turn within (-π, π].
    ///
    /// Equation (157) of Solà and others, with its matrix inverted.
    pub fn log(&self) -> Twist2<T> {
        let half = self.angle * T::lit(0.5);
        let (sin, cos) = half.sin_cos();
        // x/tan(x), which is 1 at zero.
        let along = if half == T::zero() {
            T::one()
        } else {
            half * cos / sin
        };
        let (x, y) = (self.translation.x, self.translation.y);
        Twist2 {
            linear: Vector2::new(along * x + half * y, along * y - half * x),
            angular: self.angle,
        }
    }

    /// This pose after a small motion, given in its own frame.
    pub fn plus(&self, motion: &Twist2<T>) -> Self {
        *self * Self::exp(motion)
    }

    /// The motion that takes another pose to this one, given in the frame of
    /// the other: `from.plus(&to.minus(&from))` is `to`.
    pub fn minus(&self, from: &Self) -> Twist2<T> {
        // The two places are subtracted before they are turned. Far from the
        // origin, `from.inverse() * *self` would lose the digits of a small
        // difference.
        let place = from.direction_to_child(self.translation - from.translation);
        Self::new(self.angle - from.angle, place.x, place.y).log()
    }

    /// The matrix that takes a twist given in the child frame to the same
    /// motion given in the parent frame. With `a` for the matrix, a
    /// covariance goes the same way as `a * covariance * a.transpose()`.
    ///
    /// Equation (159) of Solà and others.
    pub fn adjoint(&self) -> Matrix<T, 3, 3> {
        let (sin, cos) = self.angle.sin_cos();
        let (x, y) = (self.translation.x, self.translation.y);
        let (zero, one) = (T::zero(), T::one());
        Matrix::<T, 3, 3>::new(
            cos, -sin, y, //
            sin, cos, -x, //
            zero, zero, one,
        )
    }

    /// The same pose in space: level, and at this height in metres.
    pub fn to_spatial(&self, height: T) -> Transform3<T> {
        let (sin, cos) = (self.angle * T::lit(0.5)).sin_cos();
        let level = Quaternion::new(cos, T::zero(), T::zero(), sin);
        let (x, y) = (self.translation.x, self.translation.y);
        Transform3::new(Rotation::new_unchecked(level), Vector3::new(x, y, height))
    }

    /// The same transform in another number type.
    pub fn cast<U: Float>(&self) -> Transform2<U> {
        let to = |value: T| U::lit(value.to_f64());
        let (x, y) = (self.translation.x, self.translation.y);
        Transform2::new(to(self.angle), to(x), to(y))
    }

    /// Whether every number in it is finite. A transform passes NaN on, as
    /// any arithmetic does, so check one where it comes in.
    pub fn is_finite(&self) -> bool {
        self.angle.is_finite() && self.translation.iter().all(|value| value.is_finite())
    }
}

/// [`identity`](Self::identity).
impl<T: Float> Default for Transform2<T> {
    fn default() -> Self {
        Self::identity()
    }
}

/// Chains two transforms: `a_to_c = a_to_b * b_to_c`.
impl<T: Float> Mul for Transform2<T> {
    type Output = Self;

    fn mul(self, next: Self) -> Self {
        let place = self.direction_to_parent(next.translation) + self.translation;
        Self::new(self.angle + next.angle, place.x, place.y)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::transform::tests::units;

    #[test]
    fn a_quarter_turn_moves_a_point_as_drawn_on_paper() {
        fn check<T: Float>() {
            let l = T::lit;
            let pose = Transform2::new(T::frac_pi_2(), l(2.0), l(1.0));
            let near = |a: Vector2<T>, b: [f64; 2]| {
                let off = a - Vector2::from(b.map(l));
                assert!(units(off.norm()) < 8.0, "{a} is not {b:?}");
            };
            // The child's x axis points along the parent's y axis.
            let ahead = Point2::new(l(3.0), l(0.0));
            near(pose.to_parent(ahead).coords, [2.0, 4.0]);
            near(pose.direction_to_parent(ahead.coords), [0.0, 3.0]);
            near(pose.to_child(ahead).coords, [-1.0, -1.0]);
            near(pose.direction_to_child(ahead.coords), [0.0, -3.0]);

            let back = pose.inverse();
            assert_eq!(back.angle, -T::frac_pi_2());
            near(back.translation, [-1.0, 2.0]);
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn a_turn_past_half_way_comes_round() {
        fn check<T: Float>() {
            let l = T::lit;
            let turned = |angle| Transform2::new(angle, l(0.0), l(0.0));
            let both = turned(l(3.0)) * turned(l(3.0));
            assert!(units((both.angle - (l(6.0) - T::two_pi())).abs()) < 8.0);
            // Half a turn either way is the same pose, and is written as π.
            let half = turned(T::pi());
            assert_eq!(turned(-T::pi()), half);
            assert_eq!(half.inverse(), half);
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn the_identity_changes_nothing() {
        fn check<T: Float>() {
            let l = T::lit;
            let (none, pose) = (
                Transform2::<T>::identity(),
                Transform2::new(l(-2.0), l(3.0), l(0.1)),
            );
            assert_eq!(Transform2::default(), none);
            assert_eq!(none.inverse(), none);
            assert_eq!((none * pose, pose * none), (pose, pose));
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn a_motion_that_turns_follows_a_circle() {
        fn check<T: Float>() {
            // A circle with a radius of 1 m, a quarter and a half of it.
            let (quarter, half) = (T::frac_pi_2(), T::pi());
            let (zero, one, two) = (T::zero(), T::one(), T::lit(2.0));
            for (turn, x, y) in [
                (quarter, one, one),
                (-quarter, one, -one),
                (half, zero, two),
            ] {
                let motion = Twist2 {
                    linear: Vector2::new(turn.abs(), zero),
                    angular: turn,
                };
                let end = Transform2::exp(&motion);
                assert_eq!(end.angle, turn);
                assert!(units((end.translation - Vector2::new(x, y)).norm()) < 8.0);
                let back = Transform2::new(turn, x, y).log();
                assert!(units((back.to_vector() - motion.to_vector()).norm()) < 8.0);
            }
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn a_small_motion_is_in_the_frame_that_moves() {
        fn check<T: Float>() {
            let l = T::lit;
            let ahead = Twist2::from_vector(&Vector3::new(l(1.0), l(0.0), l(0.0)));
            // Facing left, a step ahead goes along y.
            let from = Transform2::new(T::frac_pi_2(), l(3.0), l(4.0));
            let to = from.plus(&ahead);
            assert!(units((to.translation - Vector2::new(l(3.0), l(5.0))).norm()) < 8.0);
            let step = to.minus(&from);
            assert!(units((step.to_vector() - ahead.to_vector()).norm()) < 8.0);
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn half_way_is_the_shorter_way_round() {
        fn check<T: Float>() {
            let l = T::lit;
            let between = |a: f64, b: f64| {
                let (a, b) = (l(a), l(b));
                let (from, to) = (Transform2::new(a, a, b), Transform2::new(b, b, a));
                let half = from.interpolate(&to, l(0.5));
                let middle = Vector2::new(l(0.5), l(0.5)) * (a + b);
                assert!(units((half.translation - middle).norm()) < 8.0);
                half.angle
            };
            assert!(units((between(0.2, 1.0) - l(0.6)).abs()) < 8.0);
            // From left of straight back to right of it, through the back.
            assert!(between(3.0, -2.9).abs() > l(3.0));
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn a_cast_keeps_what_the_other_type_can_hold() {
        let pose = Transform2::new(0.1, -2.3, 700.1);
        let single: Transform2<f32> = pose.cast();
        assert_eq!(single, Transform2::new(0.1, -2.3, 700.1));
        assert_eq!(single.cast::<f64>().cast(), single);
        assert_eq!(pose.cast(), pose);

        // The f32 nearest to this is -π, which is written as π.
        let backwards = Transform2::new(-3.141_592_64, 0.0, 0.0);
        let single: Transform2<f32> = backwards.cast();
        assert_eq!(single.angle, core::f32::consts::PI);
    }

    #[test]
    fn a_number_that_is_not_finite_is_found_wherever_it_is() {
        fn check<T: Float>() {
            assert!(Transform2::<T>::identity().is_finite());
            for bad in [T::INFINITY, -T::INFINITY, T::zero() / T::zero()] {
                let (angle, mut x, mut y) = (
                    Transform2::new(bad, T::zero(), T::zero()),
                    Transform2::identity(),
                    Transform2::identity(),
                );
                x.translation.x = bad;
                y.translation.y = bad;
                assert!(!angle.is_finite() && !x.is_finite() && !y.is_finite());
            }
        }
        check::<f32>();
        check::<f64>();
    }
}
