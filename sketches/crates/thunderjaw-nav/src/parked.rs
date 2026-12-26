use crate::Among;
use crate::aside::{SLOW, off};
use thunderjaw_core::{Bounds, CellState, Float, Occupancy, Point2, Transform3};

/// A world in which the robots that stand about with nowhere to go are obstacles too, so that a
/// way is planned round them. The ones that are under way are left to the dynamic window.
pub(crate) struct WithParked<'a, T: Float> { pub world: &'a dyn Occupancy<2, T>, pub parked: &'a [(Point2<T>, T)] }

/// Where they stand and how wide they are, in the frame of this robot's map, and the places that
/// this changes. One that moves by less than 5 cm has not moved.
pub(crate) fn find<T: Float>(known: &mut Vec<(Point2<T>, T)>, among: &Among<T>) -> Vec<Bounds<2, T>> {
    let map_to_shared: Transform3<T> = among.shared_to_map.inverse();
    let mut now: Vec<_> = among.board.others(among.me, among.now)
        .filter(|post| post.way.is_empty() && post.velocity.norm() < T::lit(SLOW))
        .map(|post| (map_to_shared.to_parent(post.pose.translation.into()).xy(), post.radius))
        .collect();
    let same = |a: &(Point2<T>, T), b: &(Point2<T>, T)| (a.0 - b.0).norm() < T::lit(0.05) && a.1 == b.1;
    for one in &mut now { if let Some(old) = known.iter().find(|old| same(old, one)) { *one = *old } }
    let moved = known.iter().filter(|one| !now.contains(one)).chain(now.iter().filter(|one| !known.contains(one)));
    let changed = moved.map(|(at, radius)| Bounds { low: *at, high: *at }.grown(*radius)).collect();
    *known = now;
    changed
}

impl<T: Float> WithParked<'_, T> {
    /// From the nearest of them to a segment.
    fn room(&self, from: &Point2<T>, to: &Point2<T>) -> Option<T> {
        self.parked.iter().map(|(at, radius)| off(&[*from, *to], at) - *radius).reduce(T::min)
    }
}

impl<T: Float> Occupancy<2, T> for WithParked<'_, T> {
    fn is_free(&self, point: &Point2<T>) -> bool { self.world.is_free(point) && self.room(point, point).is_none_or(|room| room > T::zero()) }
    fn is_segment_free(&self, from: &Point2<T>, to: &Point2<T>) -> bool { self.room(from, to).is_none_or(|room| room > T::zero()) && self.world.is_segment_free(from, to) }
    fn is_sweep_free(&self, from: &Point2<T>, to: &Point2<T>, radius: T) -> bool { self.room(from, to).is_none_or(|room| room > radius) && self.world.is_sweep_free(from, to, radius) }
    fn state(&self, point: &Point2<T>) -> CellState { if self.room(point, point).is_some_and(|room| room <= T::zero()) { CellState::Occupied } else { self.world.state(point) } }
    fn cost(&self, point: &Point2<T>) -> T { self.world.cost(point) }
    fn clearance(&self, point: &Point2<T>) -> Option<T> {
        match (self.world.clearance(point), self.room(point, point)) { (Some(a), Some(b)) => Some(a.min(b)), (a, _) => a }
    }
}
