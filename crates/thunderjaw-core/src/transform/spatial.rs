//! Transforms in space.

#[cfg(feature = "serde")]
use super::stored;
use crate::error::finite;
use crate::{Float, Matrix, Point3, Result, Rotation, Transform2, Twist3, Vector3};
use core::ops::Mul;
use nalgebra::Quaternion;

/// A rigid transform in space: a rotation and a shift.
///
/// It is the pose of one frame in another, and it is named after both.
/// `world_to_rover` is the pose of the rover in the world. The world is then
/// the *parent* frame and the rover the *child*. Such names chain when they
/// are read from left to right:
///
/// ```
/// use std::f64::consts::FRAC_PI_2;
/// use thunderjaw_core::{Point3, Rotation, Transform3, Vector3};
///
/// // A rover 2 m along x that faces left, with a lidar 0.5 m ahead of its
/// // middle and 0.3 m up. The order here is roll, pitch, yaw.
/// let facing_left = Rotation::from_euler_angles(0.0, 0.0, FRAC_PI_2);
/// let world_to_rover = Transform3::new(facing_left, Vector3::new(2.0, 0.0, 0.0));
/// let rover_to_lidar = Transform3::from_translation(0.5, 0.0, 0.3);
/// let world_to_lidar = world_to_rover * rover_to_lidar;
///
/// // What the lidar sees 4 m ahead of it is 4.5 m to the left.
/// let seen = world_to_lidar.to_parent(Point3::new(4.0, 0.0, 0.0));
/// assert!((seen - Point3::new(2.0, 4.5, 0.3)).norm() < 1e-12);
/// ```
///
/// A quaternion and its negative are the same rotation, and `==` treats them
/// as equal. It still asks for the very same numbers, so two poses that came
/// about in different ways are better compared by how far apart they are.
///
/// [`Transform2`] is the same in the plane, with the same methods.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(
    feature = "serde",
    derive(serde::Serialize, serde::Deserialize),
    serde(bound = "", try_from = "stored::Transform3<T>")
)]
pub struct Transform3<T: Float = f64> {
    /// How the child frame is turned from the parent.
    pub rotation: Rotation<T>,
    /// Where the child frame's origin is in the parent frame, in metres.
    pub translation: Vector3<T>,
}

impl<T: Float> Transform3<T> {
    /// Refuses NaN and infinity, and says where it was.
    pub(crate) fn check_finite(&self) -> Result<()> {
        finite("rotation", self.rotation.coords.as_slice())?;
        finite("translation", self.translation.as_slice())
    }

    /// The pose of a frame at this place in its parent, turned like this.
    pub fn new(rotation: Rotation<T>, translation: Vector3<T>) -> Self {
        Self {
            rotation,
            translation,
        }
    }

    /// No turn and no shift: both frames are in the same place.
    pub fn identity() -> Self {
        Self::new(Rotation::identity(), Vector3::zeros())
    }

    /// The pose of a frame at this place in its parent, and not turned.
    pub fn from_translation(x: T, y: T, z: T) -> Self {
        Self::new(Rotation::identity(), Vector3::new(x, y, z))
    }

    /// The same step the other way, from the child frame to the parent.
    pub fn inverse(&self) -> Self {
        let rotation = self.rotation.inverse();
        Self::new(rotation, -(rotation * self.translation))
    }

    /// A point given in the child frame, as the parent frame has it.
    pub fn to_parent(&self, point: Point3<T>) -> Point3<T> {
        self.rotation * point + self.translation
    }

    /// A point given in the parent frame, as the child frame has it.
    pub fn to_child(&self, point: Point3<T>) -> Point3<T> {
        self.rotation.inverse() * (point - self.translation)
    }

    /// A direction given in the child frame, as the parent frame has it. A
    /// direction, such as a velocity, is turned and never shifted.
    pub fn direction_to_parent(&self, direction: Vector3<T>) -> Vector3<T> {
        self.rotation * direction
    }

    /// A direction given in the parent frame, as the child frame has it.
    pub fn direction_to_child(&self, direction: Vector3<T>) -> Vector3<T> {
        self.rotation.inverse() * direction
    }

    /// The pose this fraction of the way to another one: 0 is this one, 1
    /// the other. It turns evenly about one axis, the shorter way round, and
    /// moves in a straight line. Two poses exactly half a turn apart have no
    /// shorter way, and it then takes either.
    pub fn interpolate(&self, to: &Self, fraction: T) -> Self {
        let place = self.translation.lerp(&to.translation, fraction);
        let between = self.rotation.inverse() * to.rotation;
        // This is slerp. Its usual form finds the angle from its cosine, and
        // two f32 rotations 1e-3 rad apart can then count as the same one.
        let rotation = match HalfTurn::of_rotation(&between) {
            Some(turn) => {
                let part = HalfTurn::new(turn.axis, turn.angle * fraction);
                chain(&self.rotation, &part.rotation())
            }
            None => self.rotation,
        };
        Self::new(rotation, place)
    }

    /// Where a frame ends that starts at the origin and makes this motion,
    /// turning evenly while it moves. It then follows a circle or a screw.
    ///
    /// Equations (172) and (174) of Solà, Deray and Atchuthan, "A micro
    /// Lie theory for state estimation in robotics" (2018).
    pub fn exp(motion: &Twist3<T>) -> Self {
        let Some(turn) = HalfTurn::of_vector(&motion.angular) else {
            // The cosine is 1 and the sine is the angle, both to the last bit.
            let half = motion.angular * T::lit(0.5);
            let rotation = Quaternion::from_parts(T::one(), half);
            return Self::new(Rotation::new_unchecked(rotation), motion.linear);
        };
        let ratio = turn.sin / turn.angle;
        let across = turn.axis.cross(&motion.linear);
        let inward = turn.axis.cross(&across);
        Self::new(
            turn.rotation(),
            motion.linear + across * (ratio * turn.sin) + inward * (T::one() - ratio * turn.cos),
        )
    }

    /// The motion that ends here when it starts at the origin, the shorter
    /// way round. It undoes [`exp`](Self::exp) for a turn under π. At exactly
    /// half a turn both ways are as short, and it gives either.
    ///
    /// Equations (146) and (173) of Solà and others.
    pub fn log(&self) -> Twist3<T> {
        let Some(turn) = HalfTurn::of_rotation(&self.rotation) else {
            let (cos, half) = (self.rotation.w, self.rotation.imag());
            return Twist3 {
                linear: self.translation,
                angular: half * (T::lit(2.0) * cos.signum()),
            };
        };
        let across = turn.axis.cross(&self.translation);
        let inward = turn.axis.cross(&across);
        let along = turn.angle * turn.cos / turn.sin;
        Twist3 {
            linear: self.translation - across * turn.angle + inward * (T::one() - along),
            angular: turn.axis * (T::lit(2.0) * turn.angle),
        }
    }

    /// This pose after a small motion, given in its own frame. Everything
    /// that corrects a pose, such as a filter or scan matching, adds its
    /// correction with this.
    pub fn plus(&self, motion: &Twist3<T>) -> Self {
        *self * Self::exp(motion)
    }

    /// The motion that takes another pose to this one, given in the frame of
    /// the other: `from.plus(&to.minus(&from))` is `to`.
    pub fn minus(&self, from: &Self) -> Twist3<T> {
        let back = from.rotation.inverse();
        // The two places are subtracted before they are turned. Far from the
        // origin, `from.inverse() * *self` would lose the digits of a small
        // difference.
        let place = back * (self.translation - from.translation);
        Self::new(back * self.rotation, place).log()
    }

    /// The matrix that takes a twist given in the child frame to the same
    /// motion given in the parent frame. With `a` for the matrix, a
    /// covariance goes the same way as `a * covariance * a.transpose()`.
    ///
    /// Equation (175) of Solà and others.
    pub fn adjoint(&self) -> Matrix<T, 6, 6> {
        let rotation = self.rotation.to_rotation_matrix().into_inner();
        let lever = self.translation.cross_matrix() * rotation;
        let mut adjoint = Matrix::<T, 6, 6>::zeros();
        adjoint.fixed_view_mut::<3, 3>(0, 0).copy_from(&rotation);
        adjoint.fixed_view_mut::<3, 3>(0, 3).copy_from(&lever);
        adjoint.fixed_view_mut::<3, 3>(3, 3).copy_from(&rotation);
        adjoint
    }

    /// The pose seen from above, for what works in the plane.
    ///
    /// The heading is the way the child's x axis points then. With the nose
    /// tipped past straight up or down, that is the other way round. A nose
    /// that points exactly straight up or down has no heading, and the angle
    /// is then any one within (-π, π].
    pub fn to_planar(&self) -> Transform2<T> {
        let q = self.rotation.quaternion();
        // The x axis, turned, and its length left as it is.
        let ahead = q.w * q.w + q.i * q.i - q.j * q.j - q.k * q.k;
        let left = T::lit(2.0) * (q.w * q.k + q.i * q.j);
        // `new` wraps the angle, for `atan2` can also give -π.
        Transform2::new(left.atan2(ahead), self.translation.x, self.translation.y)
    }

    /// The same transform in another number type.
    pub fn cast<U: Float>(&self) -> Transform3<U> {
        let to = |value: T| U::lit(value.to_f64());
        // What is one long in f32 is not quite that in f64.
        let rotation = self.rotation.quaternion().coords.map(to);
        Transform3::new(
            Rotation::new_normalize(Quaternion::from(rotation)),
            self.translation.map(to),
        )
    }

    /// Whether every number in it is finite. A transform passes NaN on, as
    /// any arithmetic does, so check one where it comes in.
    pub fn is_finite(&self) -> bool {
        let rotation = &self.rotation.quaternion().coords;
        rotation
            .iter()
            .chain(self.translation.iter())
            .all(|value| value.is_finite())
    }
}

/// [`identity`](Self::identity).
impl<T: Float> Default for Transform3<T> {
    fn default() -> Self {
        Self::identity()
    }
}

/// Chains two transforms: `a_to_c = a_to_b * b_to_c`.
impl<T: Float> Mul for Transform3<T> {
    type Output = Self;

    // Without this it is a call, and copying both poses into it takes about
    // as long as the work.
    #[inline]
    fn mul(self, next: Self) -> Self {
        Self::new(
            chain(&self.rotation, &next.rotation),
            self.rotation * next.translation + self.translation,
        )
    }
}

/// One rotation after another, with its length brought back to 1, so that a
/// million small steps still end in a rotation.
#[inline]
fn chain<T: Float>(first: &Rotation<T>, next: &Rotation<T>) -> Rotation<T> {
    let product = (first * next).into_inner();
    // One step of Newton's method for one over a square root. The length is
    // off by a few roundings, and the step squares that away.
    let correction = T::lit(1.5) - T::lit(0.5) * product.norm_squared();
    Rotation::new_unchecked(product * correction)
}

/// A turn taken apart: its axis, one long, and half its angle with the sine
/// and cosine of that half, which are the parts of its quaternion.
struct HalfTurn<T: Float> {
    axis: Vector3<T>,
    angle: T,
    sin: T,
    cos: T,
}

impl<T: Float> HalfTurn<T> {
    fn new(axis: Vector3<T>, angle: T) -> Self {
        let (sin, cos) = angle.sin_cos();
        Self {
            axis,
            angle,
            sin,
            cos,
        }
    }

    /// Of an axis as long as the turn is large. There is none for a turn of
    /// zero, or for one so small that its square is.
    fn of_vector(turn: &Vector3<T>) -> Option<Self> {
        let angle = turn.norm();
        (angle != T::zero()).then(|| Self::new(turn / angle, angle * T::lit(0.5)))
    }

    /// Of a rotation, the shorter way round. There is none for a turn of
    /// zero, or for one so small that its square is.
    fn of_rotation(rotation: &Rotation<T>) -> Option<Self> {
        let (mut cos, mut imaginary) = (rotation.w, rotation.imag());
        if cos < T::zero() {
            // The same rotation, by the quaternion with the smaller angle.
            (cos, imaginary) = (-cos, -imaginary);
        }
        let sin = imaginary.norm();
        (sin != T::zero()).then(|| Self {
            axis: imaginary / sin,
            angle: sin.atan2(cos),
            sin,
            cos,
        })
    }

    fn rotation(&self) -> Rotation<T> {
        Rotation::new_unchecked(Quaternion::from_parts(self.cos, self.axis * self.sin))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::transform::tests::units;

    /// A quarter turn about one of the axes: 0 for x, 1 for y, 2 for z.
    fn quarter<T: Float>(axis: usize) -> Transform3<T> {
        let mut turn = Vector3::zeros();
        turn[axis] = T::frac_pi_2();
        Transform3::new(Rotation::from_scaled_axis(turn), Vector3::zeros())
    }

    fn assert_near<T: Float>(found: Vector3<T>, wanted: [f64; 3]) {
        let off = found - Vector3::from(wanted.map(T::lit));
        assert!(units(off.norm()) < 16.0, "{found} is not {wanted:?}");
    }

    #[test]
    fn a_quarter_turn_moves_a_point_as_drawn_on_paper() {
        fn check<T: Float>() {
            let l = T::lit;
            let mut pose = quarter(2);
            pose.translation = Vector3::new(l(2.0), l(1.0), l(5.0));
            // The child's x axis points along the parent's y axis.
            let ahead = Point3::new(l(3.0), l(0.0), l(-1.0));
            assert_near(pose.to_parent(ahead).coords, [2.0, 4.0, 4.0]);
            assert_near(pose.direction_to_parent(ahead.coords), [0.0, 3.0, -1.0]);
            assert_near(pose.to_child(ahead).coords, [-1.0, -1.0, -6.0]);
            assert_near(pose.direction_to_child(ahead.coords), [0.0, -3.0, -1.0]);
            assert_near(pose.inverse().translation, [-1.0, 2.0, -5.0]);
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn a_chain_reads_from_left_to_right() {
        fn check<T: Float>() {
            let l = T::lit;
            let step = |axis, x| {
                let mut step = quarter::<T>(axis);
                step.translation.x = l(x);
                step
            };
            // Each step is given in the frame that the one before ends in.
            let (a_to_b, b_to_c, c_to_d) = (step(2, 1.0), step(1, 2.0), step(0, 3.0));
            let a_to_d = a_to_b * b_to_c * c_to_d;
            // Ahead is y after the first quarter turn, and down after the
            // second.
            assert_near(a_to_d.translation, [1.0, 2.0, -3.0]);

            let point = Point3::new(l(0.3), l(-2.0), l(0.7));
            let stepwise = a_to_b.to_parent(b_to_c.to_parent(c_to_d.to_parent(point)));
            assert!(units((a_to_d.to_parent(point) - stepwise).norm()) < 16.0);
            assert!(units((a_to_d.to_child(stepwise) - point).norm()) < 32.0);

            for around in [a_to_d * a_to_d.inverse(), a_to_d.inverse() * a_to_d] {
                assert_near(around.translation, [0.0; 3]);
                assert!(units(around.rotation.imag().norm()) < 8.0);
            }
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn yaw_pitch_and_roll_turn_in_that_order() {
        fn check<T: Float>() {
            let about = |axis: usize, angle: f64| {
                let mut turn = Vector3::zeros();
                turn[axis] = T::lit(angle);
                Transform3::new(Rotation::from_scaled_axis(turn), Vector3::zeros())
            };
            let (yaw, pitch, roll) = (2.5, -0.6, 1.1);
            // About z, then the new y, then the new x.
            let one_by_one = about(2, yaw) * about(1, pitch) * about(0, roll);
            let [r, p, y] = [roll, pitch, yaw].map(T::lit);
            let at_once = Rotation::from_euler_angles(r, p, y);
            let off = at_once.inverse() * one_by_one.rotation;
            assert!(units(off.imag().norm()) < 8.0);
            // A nose that points up has a negative pitch, since y is left.
            assert!(at_once.transform_vector(&Vector3::x()).z > T::zero());
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn a_bare_quaternion_is_x_y_z_w() {
        let about_x = quarter::<f64>(0).rotation;
        let [x, y, z, w] = about_x.coords.into();
        assert!(x > 0.7 && w > 0.7 && y == 0.0 && z == 0.0);
    }

    #[test]
    fn a_million_steps_still_end_in_a_rotation() {
        fn check<T: Float>() {
            let l = T::lit;
            let turn = Vector3::new(l(1e-3), l(2e-3), l(-1.5e-3));
            let step = Transform3::new(Rotation::from_scaled_axis(turn), Vector3::zeros());
            let mut pose = Transform3::identity();
            for _ in 0..1_000_000 {
                pose = pose * step;
                // In f64, for in f32 the length itself would be rounded.
                let length = pose.rotation.coords.map(T::to_f64).norm();
                let off = 2.0 * (length - 1.0).abs() / T::default_epsilon().to_f64();
                assert!(off < 4.0, "the length is {length}");
            }
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn facing_backwards_is_half_a_turn_and_never_minus_that() {
        fn check<T: Float>() {
            let (zero, one, tiny) = (T::zero(), T::one(), T::lit(1e-20));
            // Every way to write half a turn about z.
            for w in [zero, -zero, tiny, -tiny] {
                for z in [one, -one] {
                    for (x, y) in [(zero, zero), (-zero, zero), (zero, -zero), (-zero, -zero)] {
                        let rotation = Rotation::new_unchecked(Quaternion::new(w, x, y, z));
                        let pose = Transform3::new(rotation, Vector3::zeros());
                        assert_eq!(pose.to_planar().angle, T::pi(), "from {rotation:?}");
                    }
                }
            }
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn a_nose_past_straight_up_faces_the_other_way() {
        fn check<T: Float>() {
            let tipped = |pitch: T| {
                let rotation = Rotation::from_euler_angles(T::zero(), pitch, T::one());
                Transform3::new(rotation, Vector3::zeros())
                    .to_planar()
                    .angle
            };
            let off = |angle: T, wanted: T| units((angle - wanted).abs());
            assert!(off(tipped(T::lit(-1.4)), T::one()) < 100.0);
            assert!(off(tipped(T::lit(-1.7)), T::one() - T::pi()) < 100.0);
            // Straight up it has no heading, but still an angle in range.
            for pitch in [T::frac_pi_2(), -T::frac_pi_2()] {
                let angle = tipped(pitch);
                assert!(angle > -T::pi() && angle <= T::pi());
            }
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn the_identity_changes_nothing() {
        fn check<T: Float>() {
            let l = T::lit;
            let none = Transform3::<T>::identity();
            let mut pose = quarter(1);
            pose.translation = Vector3::new(l(3.0), l(0.1), l(-7.0));
            assert_eq!(Transform3::default(), none);
            assert_eq!(none.inverse(), none);
            assert_eq!(
                Transform3::from_translation(l(1.0), l(2.0), l(3.0)).translation,
                Vector3::new(l(1.0), l(2.0), l(3.0))
            );
            for same in [none * pose, pose * none] {
                assert_eq!(same.translation, pose.translation);
                let off = same.rotation.coords - pose.rotation.coords;
                assert!(units(off.norm()) < 2.0);
            }
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn a_motion_that_turns_follows_a_circle_or_a_screw() {
        fn check<T: Float>() {
            let l = T::lit;
            let quarter = core::f64::consts::FRAC_PI_2;
            for axis in 0..3 {
                // Round a circle of 1 m about the axis, and 3 m along it.
                let (next, last) = ((axis + 1) % 3, (axis + 2) % 3);
                let mut motion = Twist3::<T>::zero();
                motion.linear[next] = l(quarter);
                motion.linear[axis] = l(3.0);
                motion.angular[axis] = l(quarter);
                let mut end = [0.0; 3];
                (end[axis], end[next], end[last]) = (3.0, 1.0, 1.0);

                let found = Transform3::exp(&motion);
                assert_near(found.translation, end);
                let turned = found.rotation.inverse() * self::quarter(axis).rotation;
                assert!(units(turned.imag().norm()) < 8.0);
                let back = found.log();
                assert!(units((back.to_vector() - motion.to_vector()).norm()) < 16.0);
            }
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn a_small_motion_is_in_the_frame_that_moves() {
        fn check<T: Float>() {
            let l = T::lit;
            let ahead = Twist3::planar(l(1.0), l(0.0), l(0.0));
            // Facing left, a step ahead goes along y.
            let from = Transform3::from_translation(l(3.0), l(4.0), l(5.0)) * quarter(2);
            let to = from.plus(&ahead);
            assert_near(to.translation, [3.0, 5.0, 5.0]);
            let step = to.minus(&from);
            assert!(units((step.to_vector() - ahead.to_vector()).norm()) < 16.0);
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn both_quaternions_of_a_rotation_give_the_same_motion() {
        fn check<T: Float>() {
            // The first turn is so small that its square is zero.
            for turn in [1e-30, 1e-3, 2.0, -3.1] {
                let motion = Twist3::planar(T::one(), T::zero(), T::lit(turn));
                let mut end = Transform3::exp(&motion);
                let back = end.log();
                end.rotation = Rotation::new_unchecked(-end.rotation.into_inner());
                assert_eq!(end.log(), back, "for a turn of {turn}");
                assert_eq!(back.angular.z > T::zero(), turn > 0.0);
            }
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn half_way_is_the_shorter_way_round() {
        fn check<T: Float>() {
            let l = T::lit;
            let about_z = |angle| Twist3::planar(l(2.0), l(0.0), l(angle));
            let (from, to) = (
                Transform3::exp(&about_z(3.0)),
                Transform3::exp(&about_z(-2.9)),
            );
            let half = from.interpolate(&to, l(0.5));
            let middle = (from.translation + to.translation) * l(0.5);
            assert!(units((half.translation - middle).norm()) < 8.0);
            assert!(half.to_planar().angle.abs() > l(3.0));
            // Exactly half a turn apart, it goes a quarter turn one way.
            let (none, back) = (Transform3::<T>::identity(), quarter(2) * quarter(2));
            let half = none.interpolate(&back, l(0.5)).to_planar().angle;
            assert!(units((half.abs() - T::frac_pi_2()).abs()) < 16.0);
        }
        check::<f32>();
        check::<f64>();
    }

    #[test]
    fn a_cast_keeps_what_the_other_type_can_hold() {
        let rotation = Rotation::from_scaled_axis(Vector3::new(0.3, -2.0, 1.1));
        let pose = Transform3::new(rotation, Vector3::new(0.1, -2.3, 700.1));
        let single: Transform3<f32> = pose.cast();
        assert_eq!(single.translation, Vector3::new(0.1, -2.3, 700.1));
        let back: Transform3<f64> = single.cast();
        // One long in f64 again, and as near as f32 allows.
        assert!((back.rotation.coords.norm() - 1.0).abs() < 4.0 * f64::EPSILON);
        assert!((back.rotation.coords - rotation.coords).norm() < 2.0 * f64::from(f32::EPSILON));
    }

    #[test]
    fn a_number_that_is_not_finite_is_found_wherever_it_is() {
        fn check<T: Float>() {
            assert!(Transform3::<T>::identity().is_finite());
            for bad in [T::INFINITY, -T::INFINITY, T::zero() / T::zero()] {
                for place in 0..7 {
                    let mut pose = Transform3::<T>::identity();
                    if place < 4 {
                        pose.rotation.as_mut_unchecked().coords[place] = bad;
                    } else {
                        pose.translation[place - 4] = bad;
                    }
                    assert!(!pose.is_finite(), "{bad} at {place} was missed");
                }
            }
        }
        check::<f32>();
        check::<f64>();
    }
}
