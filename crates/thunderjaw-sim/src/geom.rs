//! The way between nalgebra's types and those of parry3d, which come from
//! glam. Nothing outside this module calculates in glam's.

use parry3d_f64::bounding_volume::Aabb;
use parry3d_f64::math::{Pose, Rotation as Quaternion, Vector as Vec3};
use parry3d_f64::query::Ray;
use parry3d_f64::shape::{Ball, Capsule, Cuboid, Cylinder, SharedShape};
use std::f64::consts::FRAC_PI_2;
use thunderjaw_core::{Point2, Point3, Shape, Solid, Vector3};

pub(crate) fn to_parry(vector: &Vector3<f64>) -> Vec3 {
    Vec3::new(vector.x, vector.y, vector.z)
}

pub(crate) fn from_parry(vector: Vec3) -> Vector3<f64> {
    Vector3::new(vector.x, vector.y, vector.z)
}

pub(crate) fn ray(from: &Point3<f64>, along: &Vector3<f64>) -> Ray {
    Ray::new(to_parry(&from.coords), to_parry(along))
}

/// The box round a way, which has no inside if the way is level.
pub(crate) fn around(from: &Point3<f64>, to: &Point3<f64>) -> Aabb {
    let (from, to) = (to_parry(&from.coords), to_parry(&to.coords));
    Aabb::new(from.min(to), from.max(to))
}

/// A box that lies on the floor and is a little larger than asked for, so
/// that rounding leaves out nothing.
///
/// It reaches half a metre up and down, because a tree sorts its boxes by
/// their volume, and flat ones would have none.
pub(crate) fn box_on_floor(low: &Point2<f64>, high: &Point2<f64>) -> Aabb {
    let little = 1e-9;
    Aabb::new(
        Vec3::new(low.x - little, low.y - little, -0.5),
        Vec3::new(high.x + little, high.y + little, 0.5),
    )
}

/// How far apart two boxes are, which is never more than what is in them.
pub(crate) fn apart(one: &Aabb, other: &Aabb) -> f64 {
    let gap = (one.mins - other.maxs).max(other.mins - one.maxs);
    gap.max(Vec3::ZERO).length()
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
