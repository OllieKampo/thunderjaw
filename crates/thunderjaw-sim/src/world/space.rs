//! What a planner asks about space, where the floor counts as well.

use super::{World, is_finite, measure};
use crate::geom;
use parry3d_f64::bounding_volume::Aabb;
use parry3d_f64::math::Vector as Vec3;
use parry3d_f64::query::Ray;
use thunderjaw_core::{Float, Occupancy, Point3};

/// In space a place is a place, and the floor is in the way like any solid.
impl<T: Float> Occupancy<3, T> for World {
    fn is_free(&self, point: &Point3<T>) -> bool {
        let at = geom::to_parry(&point.coords);
        is_finite(point) && !self.is_within(at, at, 0.0)
    }

    /// The same as whether a ray along it meets nothing, so the two fit
    /// together.
    fn is_segment_free(&self, from: &Point3<T>, to: &Point3<T>) -> bool {
        Occupancy::<3, T>::first_hit(self, from, to).is_none()
    }

    fn clearance(&self, point: &Point3<T>) -> Option<T> {
        if !is_finite(point) {
            return Some(T::zero());
        }
        let at = geom::to_parry(&point.coords);
        let height = at.z.larger(0.0);
        Some(T::lit(self.nearest(at, at, height).unwrap_or(height)))
    }

    fn is_sweep_free(&self, from: &Point3<T>, to: &Point3<T>, radius: T) -> bool {
        if radius == T::zero() {
            return self.is_segment_free(from, to);
        }
        let makes_sense = is_finite(from) && is_finite(to) && radius.is_finite();
        let (from, to) = (geom::to_parry(&from.coords), geom::to_parry(&to.coords));
        makes_sense && radius > T::zero() && !self.is_within(from, to, radius.to_f64())
    }

    fn first_hit(&self, from: &Point3<T>, to: &Point3<T>) -> Option<Point3<T>> {
        if !is_finite(to) || !Occupancy::<3, T>::is_free(self, from) {
            return Some(*from);
        }
        let start = geom::to_parry(&from.coords);
        let (length, along) = measure(geom::to_parry(&to.coords) - start)?;
        match self.cast(&Ray::new(start, along), length) {
            Some((_, far, _)) => Some(from.lerp(to, T::lit(far / length))),
            // The ray stops just short of it.
            None => (!Occupancy::<3, T>::is_free(self, to)).then_some(*to),
        }
    }
}

impl World {
    /// Whether a way comes this near to a solid or to the floor, or nearer.
    fn is_within(&self, from: Vec3, to: Vec3, radius: f64) -> bool {
        from.z.smaller(to.z) <= radius || self.nearest(from, to, radius.next_up()).is_some()
    }

    /// How near a way comes to a solid, if it is nearer than the limit.
    fn nearest(&self, from: Vec3, to: Vec3, limit: f64) -> Option<f64> {
        let way = Aabb::new(from.min(to), from.max(to));
        let nearest = self.tree.find_best(
            limit,
            |node, _| apart(&node.aabb(), &way),
            |i, _| {
                let solid = &self.placed[i as usize];
                let far = |place| solid.shape.distance_to_point(&solid.at, place, true);
                Some(match from == to {
                    true => far(from),
                    false => least(|share| far(from.lerp(to, share))),
                })
            },
        );
        nearest.map(|(_, far)| far)
    }
}

/// How far apart two boxes are, which is never more than what is in them.
fn apart(one: &Aabb, other: &Aabb) -> f64 {
    let gap = (one.mins - other.maxs).max(other.mins - one.maxs);
    gap.max(Vec3::ZERO).length()
}

/// The least value of a function between 0 and 1 that falls up to some place
/// and rises from there, as the distance to a convex solid does along a way.
///
/// It is found by golden section, which is the limit of the search in J.
/// Kiefer, "Sequential minimax search for a maximum" (1953). Every step
/// leaves 62% of what was left, so 60 of them leave less than a part in
/// 10¹².
fn least(value: impl Fn(f64) -> f64) -> f64 {
    const SHARE: f64 = 0.618_033_988_749_894_9;
    let (mut start, mut end) = (0.0, 1.0);
    let (mut left, mut right) = (1.0 - SHARE, SHARE);
    let (mut at_left, mut at_right) = (value(left), value(right));
    let mut least = value(start).smaller(value(end));
    for _ in 0..60 {
        least = least.smaller(at_left).smaller(at_right);
        // It cannot be less: the way goes through the solid.
        if least == 0.0 {
            break;
        }
        if at_left <= at_right {
            (end, right, at_right) = (right, left, at_left);
            left = end - SHARE * (end - start);
            at_left = value(left);
        } else {
            (start, left, at_left) = (left, right, at_right);
            right = start + SHARE * (end - start);
            at_right = value(right);
        }
    }
    least
}

#[cfg(test)]
mod tests {
    use super::least;
    use thunderjaw_core::Float;

    #[test]
    fn the_least_is_found_wherever_it_is() {
        for at in [0.0, 1e-9, 0.2, 0.381966, 0.5, 0.7, 1.0 - 1e-9, 1.0] {
            // A corner, which the last step has to be near.
            let found = least(|share: f64| 3.0 + (share - at).abs());
            assert!((found - 3.0).abs() < 1e-12, "{at}: {found}");
            // Flat at the bottom, as along a wall.
            let found = least(|share: f64| ((share - at).abs() - 1e-3).larger(0.0));
            assert_eq!(found, 0.0, "{at}");
        }
        // Falling or rising all the way.
        assert_eq!(least(|share| 2.0 - share), 1.0);
        assert_eq!(least(|share| 2.0 + share), 2.0);
    }
}
