use crate::{Float, Matrix, Point2, Point3, Rotation, Vector, Vector2, Vector3, angle_between, wrap_angle};
use core::ops::Mul;
use nalgebra::Matrix3;

/// A rigid transform in the plane: the step from a parent frame to a child frame.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct Transform2<T: Float = f64> {
    pub angle: T,
    pub translation: Vector2<T>,
}

/// A rigid transform in space. Also a pose: the pose of a robot is `world_to_body`.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct Transform3<T: Float = f64> {
    pub rotation: Rotation<T>,
    pub translation: Vector3<T>,
}

/// A small motion, or a velocity: linear part first, then angular.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct Twist2<T: Float = f64> {
    pub linear: Vector2<T>,
    pub angular: T,
}

#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct Twist3<T: Float = f64> {
    pub linear: Vector3<T>,
    pub angular: Vector3<T>,
}

impl<T: Float> Default for Transform3<T> {
    fn default() -> Self { Self::identity() }
}

impl<T: Float> Transform3<T> {
    pub fn new(rotation: Rotation<T>, translation: Vector3<T>) -> Self {
        Self { rotation, translation }
    }

    pub fn identity() -> Self {
        Self::new(Rotation::identity(), Vector3::zeros())
    }

    pub fn from_translation(x: T, y: T, z: T) -> Self {
        Self::new(Rotation::identity(), Vector3::new(x, y, z))
    }

    pub fn inverse(&self) -> Self {
        let rotation = self.rotation.inverse();
        Self::new(rotation, -(rotation * self.translation))
    }

    /// A point given in the child frame, in parent coordinates.
    pub fn to_parent(&self, point: Point3<T>) -> Point3<T> {
        self.rotation * point + self.translation
    }

    /// A point given in the parent frame, in child coordinates.
    pub fn to_child(&self, point: Point3<T>) -> Point3<T> {
        self.rotation.inverse() * (point - self.translation)
    }

    /// A direction is rotated and never moved.
    pub fn direction_to_parent(&self, direction: Vector3<T>) -> Vector3<T> {
        self.rotation * direction
    }

    pub fn direction_to_child(&self, direction: Vector3<T>) -> Vector3<T> {
        self.rotation.inverse() * direction
    }

    /// Slerp for the rotation, a straight line for the translation.
    pub fn interpolate(&self, to: &Self, fraction: T) -> Self {
        // try_slerp fails only when the two rotations are exactly half a turn apart.
        let rotation = self
            .rotation
            .try_slerp(&to.rotation, fraction, T::default_epsilon())
            .unwrap_or(if fraction < T::lit(0.5) { self.rotation } else { to.rotation });
        Self::new(rotation, self.translation.lerp(&to.translation, fraction))
    }

    /// Turns a small motion into a transform. Solà and others (2018).
    pub fn exp(motion: &Twist3<T>) -> Self {
        let rotation = Rotation::from_scaled_axis(motion.angular);
        Self::new(rotation, left_jacobian(&motion.angular) * motion.linear)
    }

    /// The small motion that `exp` turns into this transform.
    pub fn log(&self) -> Twist3<T> {
        let angular = self.rotation.scaled_axis();
        Twist3 { linear: left_jacobian_inverse(&angular) * self.translation, angular }
    }

    /// This pose moved by a small motion given in its own frame. ICP, scan matching,
    /// the pose graph and the filters all add their corrections with this.
    pub fn plus(&self, motion: &Twist3<T>) -> Self {
        *self * Self::exp(motion)
    }

    /// The motion that takes `from` to this pose, so `from.plus(&to.minus(&from)) == to`.
    pub fn minus(&self, from: &Self) -> Twist3<T> {
        (from.inverse() * *self).log()
    }

    /// Moves a twist, or its covariance, from the child frame to the parent frame.
    pub fn adjoint(&self) -> Matrix<T, 6, 6> {
        let r = self.rotation.to_rotation_matrix().into_inner();
        let mut adjoint = Matrix::<T, 6, 6>::zeros();
        adjoint.fixed_view_mut::<3, 3>(0, 0).copy_from(&r);
        adjoint.fixed_view_mut::<3, 3>(3, 3).copy_from(&r);
        adjoint
            .fixed_view_mut::<3, 3>(0, 3)
            .copy_from(&(self.translation.cross_matrix() * r));
        adjoint
    }

    /// The pose seen from above, for planners, trackers and 2D SLAM.
    pub fn to_planar(&self) -> Transform2<T> {
        let (_, _, yaw) = self.rotation.euler_angles();
        Transform2 { angle: yaw, translation: self.translation.xy() }
    }

    /// The one place `f64` and `f32` meet. Every shared type has a `cast`.
    pub fn cast<U: Float>(&self) -> Transform3<U> {
        let q = self.rotation.into_inner().coords.map(|v| U::lit(v.to_f64()));
        Transform3::new(
            Rotation::new_normalize(q.into()),
            self.translation.map(|v| U::lit(v.to_f64())),
        )
    }
}

/// `a * b` applies `b` first and then `a`, so chains read left to right:
/// `world_to_lidar = world_to_body * body_to_lidar`.
impl<T: Float> Mul for Transform3<T> {
    type Output = Self;
    fn mul(self, next: Self) -> Self {
        // Renormalised, so a million small steps still give a valid rotation.
        let rotation = Rotation::new_normalize((self.rotation * next.rotation).into_inner());
        Self::new(rotation, self.rotation * next.translation + self.translation)
    }
}

/// How a rotation bends the straight line a body would have moved along.
fn left_jacobian<T: Float>(angular: &Vector3<T>) -> Matrix3<T> {
    let t = angular.norm_squared();
    let w = angular.cross_matrix();
    let (a, b) = if t < T::lit(1e-2) {
        // The exact form loses all its digits here, in f32 long before f64.
        (
            T::lit(1.0 / 2.0) - t * (T::lit(1.0 / 24.0) - t * T::lit(1.0 / 720.0)),
            T::lit(1.0 / 6.0) - t * (T::lit(1.0 / 120.0) - t * T::lit(1.0 / 5040.0)),
        )
    } else {
        let angle = t.sqrt();
        ((T::one() - angle.cos()) / t, (angle - angle.sin()) / (t * angle))
    };
    Matrix3::identity() + w * a + w * w * b
}

fn left_jacobian_inverse<T: Float>(angular: &Vector3<T>) -> Matrix3<T> {
    let t = angular.norm_squared();
    let w = angular.cross_matrix();
    let c = if t < T::lit(1e-2) {
        T::lit(1.0 / 12.0) + t * (T::lit(1.0 / 720.0) + t * T::lit(1.0 / 30240.0))
    } else {
        let half = t.sqrt() * T::lit(0.5);
        (T::one() - half * half.cos() / half.sin()) / t
    };
    Matrix3::identity() - w * T::lit(0.5) + w * w * c
}

impl<T: Float> Twist3<T> {
    pub fn zero() -> Self {
        Self { linear: Vector3::zeros(), angular: Vector3::zeros() }
    }

    /// Motion in the plane of the floor, which is all a wheeled robot has.
    pub fn planar(forward: T, sideways: T, turn: T) -> Self {
        let zero = T::zero();
        Self {
            linear: Vector3::new(forward, sideways, zero),
            angular: Vector3::new(zero, zero, turn),
        }
    }

    pub fn to_vector(self) -> Vector<T, 6> {
        let (v, w) = (self.linear, self.angular);
        Vector::<T, 6>::from([v.x, v.y, v.z, w.x, w.y, w.z])
    }

    pub fn from_vector(v: &Vector<T, 6>) -> Self {
        Self { linear: v.fixed_rows::<3>(0).into(), angular: v.fixed_rows::<3>(3).into() }
    }
}

/// A velocity held for a time is a motion.
impl<T: Float> Mul<T> for Twist3<T> {
    type Output = Self;
    fn mul(self, time: T) -> Self {
        Self { linear: self.linear * time, angular: self.angular * time }
    }
}

// Transform2 has the same methods with the same meaning. Only the maths is shorter.
impl<T: Float> Default for Transform2<T> {
    fn default() -> Self { Self::identity() }
}

impl<T: Float> Transform2<T> {
    pub fn new(angle: T, x: T, y: T) -> Self {
        Self { angle: wrap_angle(angle), translation: Vector2::new(x, y) }
    }

    pub fn identity() -> Self { Self::new(T::zero(), T::zero(), T::zero()) }

    pub fn inverse(&self) -> Self {
        let back = -self.direction_to_child(self.translation);
        Self::new(-self.angle, back.x, back.y)
    }

    pub fn to_parent(&self, point: Point2<T>) -> Point2<T> {
        Point2::from(self.direction_to_parent(point.coords) + self.translation)
    }

    pub fn to_child(&self, point: Point2<T>) -> Point2<T> {
        Point2::from(self.direction_to_child(point.coords - self.translation))
    }

    pub fn direction_to_parent(&self, direction: Vector2<T>) -> Vector2<T> {
        let (sin, cos) = self.angle.sin_cos();
        Vector2::new(cos * direction.x - sin * direction.y, sin * direction.x + cos * direction.y)
    }

    pub fn direction_to_child(&self, direction: Vector2<T>) -> Vector2<T> {
        let (sin, cos) = self.angle.sin_cos();
        Vector2::new(cos * direction.x + sin * direction.y, cos * direction.y - sin * direction.x)
    }

    /// The shorter way round for the angle, a straight line for the translation.
    pub fn interpolate(&self, to: &Self, fraction: T) -> Self {
        let place = self.translation.lerp(&to.translation, fraction);
        Self::new(self.angle + angle_between(self.angle, to.angle) * fraction, place.x, place.y)
    }

    pub fn exp(motion: &Twist2<T>) -> Self {
        let w = motion.angular;
        let half = (w * T::lit(0.5)).sin();
        let (a, b) = if w == T::zero() {
            (T::one(), T::zero())
        } else {
            (w.sin() / w, T::lit(2.0) * half * half / w)
        };
        let v = motion.linear;
        Self::new(w, a * v.x - b * v.y, b * v.x + a * v.y)
    }

    pub fn log(&self) -> Twist2<T> {
        let half = self.angle * T::lit(0.5);
        // half / tan(half), which is 1 for no turn at all.
        let square = half * half;
        let a = if square < T::lit(1e-4) { T::one() - square * (T::lit(1.0 / 3.0) + square * T::lit(1.0 / 45.0)) } else { half * half.cos() / half.sin() };
        let v = self.translation;
        Twist2 { linear: Vector2::new(a * v.x + half * v.y, a * v.y - half * v.x), angular: self.angle }
    }

    pub fn plus(&self, motion: &Twist2<T>) -> Self { *self * Self::exp(motion) }
    pub fn minus(&self, from: &Self) -> Twist2<T> { (from.inverse() * *self).log() }

    pub fn adjoint(&self) -> Matrix<T, 3, 3> {
        let (sin, cos) = self.angle.sin_cos();
        let v = self.translation;
        Matrix::<T, 3, 3>::new(cos, -sin, v.y, sin, cos, -v.x, T::zero(), T::zero(), T::one())
    }

    /// The same pose in space, level and at this height.
    pub fn to_spatial(&self, height: T) -> Transform3<T> {
        let level = Rotation::from_euler_angles(T::zero(), T::zero(), self.angle);
        Transform3::new(level, Vector3::new(self.translation.x, self.translation.y, height))
    }

    pub fn cast<U: Float>(&self) -> Transform2<U> {
        let u = |v: T| U::lit(v.to_f64());
        Transform2::new(u(self.angle), u(self.translation.x), u(self.translation.y))
    }
}

impl<T: Float> Mul for Transform2<T> {
    type Output = Self;
    fn mul(self, next: Self) -> Self {
        let place = self.direction_to_parent(next.translation) + self.translation;
        Self::new(self.angle + next.angle, place.x, place.y)
    }
}

impl<T: Float> Twist2<T> {
    pub fn zero() -> Self { Self { linear: Vector2::zeros(), angular: T::zero() } }
    pub fn to_vector(self) -> Vector<T, 3> { Vector::<T, 3>::new(self.linear.x, self.linear.y, self.angular) }
    pub fn from_vector(v: &Vector<T, 3>) -> Self { Self { linear: v.xy(), angular: v.z } }
}

impl<T: Float> Mul<T> for Twist2<T> {
    type Output = Self;
    fn mul(self, time: T) -> Self { Self { linear: self.linear * time, angular: self.angular * time } }
}
