//! The one place sim meets parry3d and its glam types. All geometry is worked out in f64.
use crate::Shape;
use parry3d_f64::math::{Pose, Rotation as Quat, Vector as Vec3};
use parry3d_f64::shape::{Ball, Capsule, Cuboid, Cylinder, Shape as ParryShape, SharedShape};
use thunderjaw_core::{Float, Point3, Transform3, Vector3};

pub(crate) fn vec<T: Float>(v: &Vector3<T>) -> Vec3 {
    Vec3::new(v.x.to_f64(), v.y.to_f64(), v.z.to_f64())
}

pub(crate) fn vector<T: Float>(v: Vec3) -> Vector3<T> {
    Vector3::new(T::lit(v.x), T::lit(v.y), T::lit(v.z))
}

pub(crate) fn point<T: Float>(v: Vec3) -> Point3<T> {
    vector(v).into()
}

pub(crate) fn pose<T: Float>(t: &Transform3<T>) -> Pose {
    let q = t.rotation.coords.map(|v| v.to_f64());
    // Normalised again, because an f32 quaternion is not a unit one in f64.
    Pose::from_parts(vec(&t.translation), Quat::from_xyzw(q.x, q.y, q.z, q.w).normalize())
}

/// Hands over the parry shape, and the turn that stands its cylinder up: parry's lies along y.
/// Nothing is put on the heap, because a robot asks this for every part in every step.
pub(crate) fn with<T: Float, R>(shape: &Shape<T>, f: impl FnOnce(&dyn ParryShape, Pose) -> R) -> R {
    let half = |v: T| v.to_f64() * 0.5;
    match *shape {
        Shape::Box { size } => f(&Cuboid::new(Vec3::new(half(size.x), half(size.y), half(size.z))), Pose::IDENTITY),
        Shape::Sphere { radius } => f(&Ball::new(radius.to_f64()), Pose::IDENTITY),
        Shape::Cylinder { radius, height } => {
            let upright = Pose::from_parts(Vec3::ZERO, Quat::from_rotation_x(core::f64::consts::FRAC_PI_2));
            f(&Cylinder::new(half(height), radius.to_f64()), upright)
        }
        Shape::Capsule { radius, height } => {
            let straight = (half(height) - radius.to_f64()).max(0.0);
            f(&Capsule::new_z(straight, radius.to_f64()), Pose::IDENTITY)
        }
    }
}

/// The same, to keep.
pub(crate) fn shape<T: Float>(shape: &Shape<T>) -> (SharedShape, Pose) {
    with(shape, |shape, upright| (SharedShape(shape.clone_dyn().into()), upright))
}
