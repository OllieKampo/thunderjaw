use super::forward::search;
use crate::plan::{Again, Budget, Outcome, Planner, Request, Route, Step};
use thunderjaw_core::{Float, Occupancy};

/// The shortest way from cell to cell, along the sides and the diagonals.
/// Hart, Nilsson and Raphael (1968).
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(default, bound = ""))]
pub struct AStar<T: Float = f64> {
    pub cell: T, // m
    /// Above 1 the search heads for the goal and opens fewer nodes. The path is then at most
    /// this many times as costly as the best one.
    pub weight: T,
}

impl<T: Float> Default for AStar<T> {
    fn default() -> Self { Self { cell: T::lit(0.1), weight: T::one() } }
}

impl<const D: usize, T: Float> Planner<D, T> for AStar<T> {
    fn plan_watched(
        &self, request: &Request<D, T>, world: &dyn Occupancy<D, T>, budget: &Budget<'_>, watch: &mut dyn FnMut(Step<D, T>),
    ) -> Outcome<D, T> {
        search(request, world, budget, watch, self.cell, self.weight, false)
    }

    fn route(&self) -> Box<dyn Route<D, T> + Send> { Box::new(Again(*self)) }
}
