//! Transforms in space.

use crate::{Float, Point3, Rotation, Transform2, Vector3};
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
pub struct Transform3<T: Float = f64> {
    /// How the child frame is turned from the parent.
    pub rotation: Rotation<T>,
    /// Where the child frame's origin is in the parent frame, in metres.
    pub translation: Vector3<T>,
}

impl<T: Float> Transform3<T> {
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

    fn mul(self, next: Self) -> Self {
        Self::new(
            chain(&self.rotation, &next.rotation),
            self.rotation * next.translation + self.translation,
        )
    }
}

/// One rotation after another, with its length brought back to 1, so that a
/// million small steps still end in a rotation.
fn chain<T: Float>(first: &Rotation<T>, next: &Rotation<T>) -> Rotation<T> {
    let product = (first * next).into_inner();
    // One step of Newton's method for one over a square root. The length is
    // off by a few roundings, and the step squares that away.
    let correction = T::lit(1.5) - T::lit(0.5) * product.norm_squared();
    Rotation::new_unchecked(product * correction)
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
