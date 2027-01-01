//! The way between nalgebra's types and those of parry3d, which come from
//! glam. Nothing outside this module calculates in glam's.

use parry3d_f64::bounding_volume::Aabb;
use parry3d_f64::math::{Pose, Rotation as Quaternion, Vector as Vec3};
use parry3d_f64::query::epa::EPA;
use parry3d_f64::query::gjk::{self, CsoPoint, GJKResult, VoronoiSimplex};
use parry3d_f64::query::{self, Contact, Ray};
use parry3d_f64::shape::{
    Ball, Capsule, Cuboid, Cylinder, HalfSpace, Shape as ParryShape, SharedShape,
};
use std::cell::RefCell;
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

/// A ray made ready for many boxes, of which each costs few steps. Parry
/// divides by the direction anew for each one, which took a quarter of the
/// time of a scan.
pub(crate) struct ManyBoxes {
    from: Vec3,
    /// How far the ray goes until it is a metre further along each axis.
    per_metre: Vec3,
    /// How much later it leaves a box than it seems to. That is zero but for
    /// an axis that the ray does not go along.
    slack: Vec3,
}

impl ManyBoxes {
    pub(crate) fn new(ray: &Ray) -> Self {
        // A ray that does not go along an axis is between two sides for ever
        // or never. So it takes almost for ever to get to a side, and one that
        // starts right on a side leaves late by the slack. Infinity would not
        // do, for times zero it is no number.
        let of_axis = |along: f64| match along.abs() < f64::MIN_POSITIVE {
            true => (f64::MAX, 1e300),
            false => (1.0 / along, 0.0),
        };
        let [x, y, z] = [ray.dir.x, ray.dir.y, ray.dir.z].map(of_axis);
        Self {
            from: ray.origin,
            per_metre: Vec3::new(x.0, y.0, z.0),
            slack: Vec3::new(x.1, y.1, z.1),
        }
    }

    /// How far along the ray a box is, and zero from within it. It is
    /// `f64::MAX` if the ray passes it by or is longer than this before it
    /// gets there. A ray that leads nowhere must not be endless.
    pub(crate) fn until(&self, around: &Aabb, longest: f64) -> f64 {
        // From where to where it is between two sides, for each axis. It is in
        // the box where it is between all of them.
        let one = (around.mins - self.from) * self.per_metre;
        let other = (around.maxs - self.from) * self.per_metre;
        let enters = one.min(other).max_element();
        // Not `larger`, which takes as long again to tell zero from minus
        // zero. Nobody reads the sign of this one.
        let enters = if enters > 0.0 { enters } else { 0.0 };
        let leaves = (one.max(other) + self.slack).min_element();
        if enters <= leaves && enters <= longest {
            enters
        } else {
            f64::MAX
        }
    }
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

thread_local! {
    /// The memory for measuring how deep two shapes are in each other. Each
    /// measurement clears it first, so nothing gets from one to the next.
    static DEPTH: RefCell<EPA> = RefCell::new(EPA::new());
}

/// Where a solid and a body touch or overlap, or are nearest if that is within
/// `near`.
///
/// It gives what parry's `contact` gives. That one allocates for every pair
/// that overlaps, which a robot that pushes does in every step.
pub(crate) fn contact(
    at: &Pose,
    solid: &dyn ParryShape,
    body_at: &Pose,
    body: &dyn ParryShape,
    near: f64,
) -> Option<Contact> {
    let is_ball = solid.as_ball().is_some() || body.as_ball().is_some();
    let (false, Some(one), Some(other)) = (is_ball, solid.as_support_map(), body.as_support_map())
    else {
        // A ball and the floor have closed forms. Parry knows each pair of
        // these shapes.
        return query::contact(at, solid, body_at, body, near).ok()?;
    };
    let between = at.inv_mul(body_at);
    let toward = between.translation.try_normalize().unwrap_or(Vec3::X);
    let mut simplex = VoronoiSimplex::new();
    simplex.reset(CsoPoint::from_shapes(&between, one, other, toward));
    let found = match gjk::closest_points(&between, one, other, near, true, &mut simplex) {
        GJKResult::ClosestPoints(one, other, normal) => Some((one, other, normal)),
        GJKResult::Intersection => {
            DEPTH.with_borrow_mut(|depth| depth.closest_points(&between, one, other, &simplex))
        }
        _ => None,
    };
    let (point1, point2, normal1) = found?;
    let mut contact = Contact::new(
        point1,
        between.inverse_transform_point(point2),
        normal1,
        between.rotation.inverse() * -normal1,
        (point2 - point1).dot(normal1),
    );
    contact.transform_by_mut(at, body_at);
    Some(contact)
}

#[cfg(test)]
mod tests {
    use super::*;
    use parry3d_f64::query::RayCast;
    use thunderjaw_core::{Rng, Rotation};

    /// Parry is asked what it gives, to the last bit, of rays any way and
    /// along the axes, which start inside, outside and right on a side.
    #[test]
    fn a_ray_gets_to_a_box_when_parry_says() {
        let mut rng = Rng::new(5);
        let (mut within, mut ahead, mut on_side) = (0, 0, 0);
        for i in 0..100_000 {
            // Whole numbers meet often, so many rays start on a side and end
            // right at one.
            let is_whole = i % 2 == 0;
            let mut number = |most: u64| match is_whole {
                true => rng.below(2 * most + 1) as f64 - most as f64,
                false => (rng.uniform::<f64>() * 2.0 - 1.0) * most as f64,
            };
            let mut some = |most| Vec3::new(number(most), number(most), number(most));
            let (one, other) = (some(3), some(3));
            let around = Aabb::new(one.min(other), one.max(other));
            let ray = Ray::new(some(4), some(1));
            // One that stays where it is asks of a place, and is not endless.
            let longest = match ray.dir == Vec3::ZERO {
                true => 1.0,
                false => [f64::INFINITY, 2.0, 0.0][i / 2 % 3],
            };
            let found = ManyBoxes::new(&ray).until(&around, longest);
            let parrys = around.cast_local_ray(&ray, longest, true);
            assert_eq!(found, parrys.unwrap_or(f64::MAX), "{ray:?} {around:?}");
            within += usize::from(found == 0.0);
            ahead += usize::from(found > 0.0 && found < f64::MAX);
            let on_it = (ray.origin - around.mins).min_element() == 0.0;
            on_side += usize::from(on_it && found == 0.0);
        }
        assert!(
            within > 1000 && ahead > 1000 && on_side > 1000,
            "{within} {ahead} {on_side}"
        );

        // One so nearly along a side that dividing by it gives infinity.
        let around = Aabb::new(Vec3::ZERO, Vec3::ONE);
        for hair in [1e-310, -1e-310, 0.0, -0.0] {
            let ray = Ray::new(Vec3::new(-2.0, 0.0, 1.0), Vec3::new(1.0, hair, -hair));
            let found = ManyBoxes::new(&ray).until(&around, 5.0);
            assert_eq!(found, 2.0, "{hair}");
        }
    }

    /// Parry is asked what it gives, to the last bit, over pairs that are
    /// apart, overlap a little and are deep in each other.
    #[test]
    fn a_contact_is_the_one_that_parry_gives() {
        let mut rng = Rng::new(3);
        let mut between = |low: f64, high: f64| low + (high - low) * rng.uniform::<f64>();
        let (mut apart, mut deep) = (0, 0);
        for i in 0..8000 {
            let mut some = |kind: usize| {
                let (radius, height) = (between(0.1, 0.6), between(1.2, 2.0));
                let shape = match kind {
                    0 => Shape::Box {
                        size: Vector3::new(radius, between(0.1, 1.0), height),
                    },
                    1 => Shape::Sphere { radius },
                    2 => Shape::Cylinder { radius, height },
                    _ => Shape::Capsule { radius, height },
                };
                let mut angle = || between(-3.0, 3.0);
                let rotation = Rotation::from_euler_angles(angle(), angle(), angle());
                let mut along = || between(-0.8, 0.8);
                let at = Transform3::new(rotation, Vector3::new(along(), along(), along()));
                let form = Form::of(&shape);
                (form.place(&at), form)
            };
            let ((at, solid), (body_at, body)) = (some(i % 4), some(i / 4 % 4));
            let (solid, body) = (solid.shape(), body.shape());
            let near = [0.0, 1e-6, 0.2][i % 3];
            let found = contact(&at, solid, &body_at, body, near);
            let parrys = query::contact(&at, solid, &body_at, body, near);
            assert_eq!(found, parrys.expect("it knows both"), "{at:?} {body_at:?}");
            apart += usize::from(found.is_some_and(|found| found.dist > 0.0));
            deep += usize::from(found.is_some_and(|found| found.dist < 0.0));
        }
        assert!(apart > 200 && deep > 2000, "{apart} {deep}");
    }
}
