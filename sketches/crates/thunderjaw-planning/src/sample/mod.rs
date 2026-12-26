//! Planners that scatter points instead of cutting space into cells.
mod prm;
mod rrt;
mod rrt_star;

pub use prm::{Prm, Roadmap};
pub use rrt::Rrt;
pub use rrt_star::RrtStar;

use crate::plan::{NoPlan, Outcome, Plan, Request, SearchStats, Why};
use thunderjaw_core::{Bounds, Float, Occupancy, Point, Rng, Vector};

/// Where to aim: the goal, or if that is blocked a free place within the tolerance. If there is
/// nothing to search it gives the answer instead.
fn begin<const D: usize, T: Float>(request: &Request<D, T>, seed: u64, world: &dyn Occupancy<D, T>) -> Result<Point<T, D>, Outcome<D, T>> {
    let mut stats = SearchStats { opened: 0, asked: 2 };
    let free = |place: &Point<T, D>| request.bounds.contains(place) && world.is_free(place);
    if !free(&request.start) { return Err(Err(NoPlan { why: Why::StartBlocked, toward: None, stats })) }
    if (request.goal - request.start).norm() <= request.tolerance {
        return Err(Ok(Plan::new(&request.bounds, vec![request.start], T::zero(), stats)));
    }
    if free(&request.goal) { return Ok(request.goal) }
    let mut rng = Rng::new(seed);
    let tries = if request.tolerance > T::zero() { 1000 } else { 0 };
    stats.asked += tries;
    let mut near = (0..tries).map(|_| request.goal + in_ball(&mut rng) * request.tolerance);
    near.find(free).ok_or(Err(NoPlan { why: Why::GoalBlocked, toward: None, stats }))
}

/// Anywhere in the circle, or ball, of radius 1.
pub(crate) fn in_ball<const D: usize, T: Float>(rng: &mut Rng) -> Vector<T, D> {
    loop {
        let place = Vector::<T, D>::from_fn(|_, _| rng.uniform::<T>() * T::lit(2.0) - T::one());
        if place.norm_squared() <= T::one() { return place }
    }
}

fn anywhere<const D: usize, T: Float>(bounds: &Bounds<D, T>, rng: &mut Rng) -> Point<T, D> {
    bounds.low + Vector::from_fn(|i, _| rng.uniform::<T>() * (bounds.high[i] - bounds.low[i]))
}

/// How many neighbours are enough for the paths to become the best ones as the points become
/// more. Karaman and Frazzoli (2011).
fn enough_neighbours<const D: usize, T: Float>(points: usize) -> usize {
    let digits = T::lit(points as f64 + 1.0).ln();
    (T::e() * (T::one() + T::one() / T::lit(D as f64)) * digits).ceil().to_f64() as usize
}
