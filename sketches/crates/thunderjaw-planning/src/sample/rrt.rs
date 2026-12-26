use super::{anywhere, begin};
use crate::near::Near;
use crate::plan::{way, Again, Budget, NoPlan, Outcome, Plan, Planner, Request, Route, SearchStats, Step, Why};
use thunderjaw_core::{Float, Occupancy, Rng};

/// A tree that grows in random directions from the start until it reaches the goal. It finds
/// some way soon, and not a short one. LaValle (1998).
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(default, bound = ""))]
pub struct Rrt<T: Float = f64> {
    pub step: T, // m, the longest branch
    /// The share of the branches that grow straight for the goal.
    pub toward_goal: T,
    /// It gives up after drawing this many places.
    pub samples: u64,
    pub seed: u64,
}

impl<T: Float> Default for Rrt<T> {
    fn default() -> Self { Self { step: T::one(), toward_goal: T::lit(0.1), samples: 100_000, seed: 0 } }
}

impl<const D: usize, T: Float> Planner<D, T> for Rrt<T> {
    fn plan_watched(
        &self, request: &Request<D, T>, world: &dyn Occupancy<D, T>, budget: &Budget<'_>, watch: &mut dyn FnMut(Step<D, T>),
    ) -> Outcome<D, T> {
        let aim = match begin(request, self.seed, world) { Ok(aim) => aim, Err(done) => return done };
        let mut rng = Rng::new(self.seed);
        let mut stats = SearchStats { opened: 0, asked: 2 };
        let mut tree = Near::new();
        tree.add(request.start);
        let mut parents = vec![0];
        let plan = |tree: &Near<D, T>, parents: &[u32], end: u32, stats| {
            let (mut points, mut at) = (vec![], end);
            loop {
                points.push(tree.points[at as usize]);
                if at == 0 { break }
                at = parents[at as usize];
            }
            points.reverse();
            let cost = points.windows(2).fold(T::zero(), |sum, two| sum + way(&two[0], &two[1], self.step * T::lit(0.125), world));
            Plan::new(&request.bounds, points, cost, stats)
        };
        let why = loop {
            if stats.opened >= self.samples { break Why::Budget }
            if let Some(why) = budget.over(stats.opened) { break why }
            stats.opened += 1;
            let target = if rng.happens(self.toward_goal) { aim } else { anywhere(&request.bounds, &mut rng) };
            let (far, near) = tree.nearest(&target);
            let from = tree.points[near as usize];
            let next = if far > self.step { from + (target - from) * (self.step / far) } else { target };
            stats.asked += 1;
            if next == from || !world.is_segment_free(&from, &next) { continue }
            let new = tree.add(next);
            parents.push(near);
            watch(Step { at: next, from });
            if (request.goal - next).norm() <= request.tolerance { return Ok(plan(&tree, &parents, new, stats)) }
        };
        let (_, nearest) = tree.nearest(&request.goal);
        Err(NoPlan { why, toward: (nearest != 0).then(|| plan(&tree, &parents, nearest, stats)), stats })
    }

    fn route(&self) -> Box<dyn Route<D, T> + Send> { Box::new(Again(*self)) }
}
