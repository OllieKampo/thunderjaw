use crate::{Float, Point};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CellState { Free, Occupied, Unknown }

/// Free space in D dimensions, as the simulator knows it or as a map believes it.
pub trait Occupancy<const D: usize, T: Float = f64> {
    fn is_free(&self, point: &Point<T, D>) -> bool;
    fn is_segment_free(&self, from: &Point<T, D>, to: &Point<T, D>) -> bool;

    fn state(&self, point: &Point<T, D>) -> CellState {
        if self.is_free(point) { CellState::Free } else { CellState::Occupied }
    }

    /// Distance to the nearest obstacle, where the map knows it.
    fn clearance(&self, _point: &Point<T, D>) -> Option<T> {
        None
    }

    /// Whether a round robot can go along a segment. The default walks along it by the clearance,
    /// and says no where the map does not know that. A map that can sweep a circle, or a ball,
    /// answers directly.
    fn is_sweep_free(&self, from: &Point<T, D>, to: &Point<T, D>, radius: T) -> bool {
        let long = (to - from).norm();
        let least = radius * T::lit(0.01) + long * T::lit(1e-4);
        let mut along = T::zero();
        loop {
            let at = if along < long { from.lerp(to, along / long) } else { *to };
            let room = self.clearance(&at).map_or(-T::one(), |clearance| clearance - radius);
            if room <= T::zero() { return false }
            if along >= long { return true }
            along += room.max(least);
        }
    }

    /// Where a segment is first blocked. The default halves the segment until the free part
    /// and the blocked part meet. A map that can cast a ray answers directly.
    fn first_hit(&self, from: &Point<T, D>, to: &Point<T, D>) -> Option<Point<T, D>> {
        if self.is_segment_free(from, to) {
            return None;
        }
        let (mut free, mut blocked) = (T::zero(), T::one());
        for _ in 0..24 {
            let middle = (free + blocked) * T::lit(0.5);
            if self.is_segment_free(from, &from.lerp(to, middle)) {
                free = middle;
            } else {
                blocked = middle;
            }
        }
        Some(from.lerp(to, blocked))
    }

    /// Extra cost of passing here, per metre. Zero in open space.
    fn cost(&self, _point: &Point<T, D>) -> T {
        T::zero()
    }
}

impl<const D: usize, T: Float, W: Occupancy<D, T> + ?Sized> Occupancy<D, T> for &W {
    fn is_free(&self, point: &Point<T, D>) -> bool { (**self).is_free(point) }
    fn is_segment_free(&self, from: &Point<T, D>, to: &Point<T, D>) -> bool { (**self).is_segment_free(from, to) }
    fn state(&self, point: &Point<T, D>) -> CellState { (**self).state(point) }
    fn clearance(&self, point: &Point<T, D>) -> Option<T> { (**self).clearance(point) }
    fn is_sweep_free(&self, from: &Point<T, D>, to: &Point<T, D>, radius: T) -> bool { (**self).is_sweep_free(from, to, radius) }
    fn first_hit(&self, from: &Point<T, D>, to: &Point<T, D>) -> Option<Point<T, D>> { (**self).first_hit(from, to) }
    fn cost(&self, point: &Point<T, D>) -> T { (**self).cost(point) }
}
