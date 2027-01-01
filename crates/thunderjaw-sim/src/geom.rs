//! The way between nalgebra's types and those of parry3d, which come from
//! glam. Nothing outside this module calculates in glam's.

use parry3d_f64::bounding_volume::Aabb;
use parry3d_f64::math::{Pose, Rotation as Quaternion, Vector as Vec3};
use parry3d_f64::query::Ray;
use parry3d_f64::shape::{
    Ball, Capsule, Cuboid, Cylinder, HalfSpace, Shape as ParryShape, SharedShape,
};
use std::f64::consts::FRAC_PI_2;
use thunderjaw_core::{Point2, Point3, Shape, Transform3, Vector3};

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

/// A shape as parry has it, without an allocation.
pub(crate) enum Form {
    Box(Cuboid),
    Sphere(Ball),
    Cylinder(Cylinder),
    Capsule(Capsule),
}

impl Form {
    // Parry holds half of every length, and of a capsule the straight part.
    pub(crate) fn of(shape: &Shape<f64>) -> Self {
        match *shape {
            Shape::Box { size } => Self::Box(Cuboid::new(to_parry(&size) * 0.5)),
            Shape::Sphere { radius } => Self::Sphere(Ball::new(radius)),
            Shape::Cylinder { radius, height } => {
                Self::Cylinder(Cylinder::new(height * 0.5, radius))
            }
            Shape::Capsule { radius, height } => {
                Self::Capsule(Capsule::new_z(height * 0.5 - radius, radius))
            }
        }
    }

    pub(crate) fn shape(&self) -> &dyn ParryShape {
        match self {
            Self::Box(shape) => shape,
            Self::Sphere(shape) => shape,
            Self::Cylinder(shape) => shape,
            Self::Capsule(shape) => shape,
        }
    }

    pub(crate) fn shared(self) -> SharedShape {
        match self {
            Self::Box(shape) => SharedShape::new(shape),
            Self::Sphere(shape) => SharedShape::new(shape),
            Self::Cylinder(shape) => SharedShape::new(shape),
            Self::Capsule(shape) => SharedShape::new(shape),
        }
    }

    /// Where parry has it, if its frame is here.
    pub(crate) fn place(&self, at: &Transform3<f64>) -> Pose {
        let turn = &at.rotation.coords;
        let turn = Quaternion::from_xyzw(turn.x, turn.y, turn.z, turn.w);
        let turn = match self {
            // Parry's cylinder lies along y.
            Self::Cylinder(_) => turn * Quaternion::from_rotation_x(FRAC_PI_2),
            _ => turn,
        };
        Pose::from_parts(to_parry(&at.translation), turn)
    }
}

/// The floor, as all that is below z = 0, and where that is.
pub(crate) const FLOOR: (Pose, HalfSpace) = (Pose::IDENTITY, HalfSpace { normal: Vec3::Z });
