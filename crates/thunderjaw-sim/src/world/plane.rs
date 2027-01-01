//! What a planner asks about the floor, where a solid counts with its whole
//! shadow.

use super::{World, is_finite};
use crate::geom;
use thunderjaw_core::{Float, Occupancy, Point2, Point3};

/// In the plane a solid counts if any part of it stands in the
/// [band](World::band), and then its whole shadow on the floor is in the way.
impl<T: Float> Occupancy<2, T> for World {
    fn is_free(&self, point: &Point2<T>) -> bool {
        self.is_segment_free(point, point)
    }

    fn is_segment_free(&self, from: &Point2<T>, to: &Point2<T>) -> bool {
        Occupancy::<2, T>::first_hit(self, from, to).is_none()
    }

    /// Infinite if nothing stands in the band.
    fn clearance(&self, point: &Point2<T>) -> Option<T> {
        if !is_finite(point) {
            return Some(T::zero());
        }
        let at = point.map(T::to_f64);
        let nearest = self.nearest_shadow(&at, &at, f64::INFINITY);
        Some(nearest.map_or(T::INFINITY, T::lit))
    }

    fn is_sweep_free(&self, from: &Point2<T>, to: &Point2<T>, radius: T) -> bool {
        if radius == T::zero() {
            return self.is_segment_free(from, to);
        }
        let makes_sense = is_finite(from) && is_finite(to) && radius.is_finite();
        let (from, to) = (from.map(T::to_f64), to.map(T::to_f64));
        let limit = radius.to_f64().next_up();
        makes_sense && radius > T::zero() && self.nearest_shadow(&from, &to, limit).is_none()
    }

    fn first_hit(&self, from: &Point2<T>, to: &Point2<T>) -> Option<Point2<T>> {
        if !is_finite(from) || !is_finite(to) {
            return Some(*from);
        }
        let share = self.enter_shadow(&from.map(T::to_f64), &to.map(T::to_f64))?;
        Some(from.lerp(to, T::lit(share)))
    }
}

impl World {
    /// Which part of a way lies before the first shadow.
    fn enter_shadow(&self, from: &Point2<f64>, to: &Point2<f64>) -> Option<f64> {
        let ray = geom::ray(&on_floor(from), &(on_floor(to) - on_floor(from)));
        let boxes = geom::ManyBoxes::new(&ray);
        let first = self.shadows.find_best(
            1.0_f64.next_up(),
            |node, first| boxes.until(&node.aabb(), first),
            |i, _| {
                let placed = &self.placed[i as usize];
                let stands = self.stands_in_band(placed);
                stands.then(|| placed.shadow.enter(from, to)).flatten()
            },
        );
        first.map(|(_, share)| share)
    }

    /// How near a way comes to a shadow, if it is nearer than the limit.
    fn nearest_shadow(&self, from: &Point2<f64>, to: &Point2<f64>, limit: f64) -> Option<f64> {
        let way = [on_floor(from), on_floor(to)];
        self.nearest(&self.shadows, way, limit, |placed| {
            let stands = self.stands_in_band(placed);
            stands.then(|| placed.shadow.gap(from, to))
        })
    }
}

fn on_floor(place: &Point2<f64>) -> Point3<f64> {
    Point3::new(place.x, place.y, 0.0)
}
