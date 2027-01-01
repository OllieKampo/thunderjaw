//! The way between nalgebra's types and those of parry3d, which come from
//! glam. No other module knows that there are two of each.

use parry3d_f64::math::{Pose, Rotation as Quaternion, Vector as Vec3};
use parry3d_f64::shape::{Ball, Capsule, Cuboid, Cylinder, SharedShape};
use std::f64::consts::FRAC_PI_2;
use thunderjaw_core::{Float, Shape, Solid, Vector3};

pub(crate) fn to_parry<T: Float>(vector: &Vector3<T>) -> Vec3 {
    Vec3::new(vector.x.to_f64(), vector.y.to_f64(), vector.z.to_f64())
}

pub(crate) fn from_parry<T: Float>(vector: Vec3) -> Vector3<T> {
    Vector3::new(T::lit(vector.x), T::lit(vector.y), T::lit(vector.z))
}

/// The shape as parry has it, and where that is.
pub(crate) fn solid(solid: &Solid<f64>) -> (SharedShape, Pose) {
    let turn = &solid.at.rotation.coords;
    let turn = Quaternion::from_xyzw(turn.x, turn.y, turn.z, turn.w);
    let at = Pose::from_parts(to_parry(&solid.at.translation), turn);
    // Parry holds half of every length, and of a capsule the straight part.
    match solid.shape {
        Shape::Box { size } => (SharedShape::new(Cuboid::new(to_parry(&size) * 0.5)), at),
        Shape::Sphere { radius } => (SharedShape::new(Ball::new(radius)), at),
        Shape::Cylinder { radius, height } => {
            // Its cylinder lies along y.
            let upright = Quaternion::from_rotation_x(FRAC_PI_2);
            let at = Pose::from_parts(at.translation, turn * upright);
            (SharedShape::new(Cylinder::new(height * 0.5, radius)), at)
        }
        Shape::Capsule { radius, height } => {
            let straight = height * 0.5 - radius;
            (SharedShape::new(Capsule::new_z(straight, radius)), at)
        }
    }
}
