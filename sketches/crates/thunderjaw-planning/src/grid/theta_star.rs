use super::forward::search;
use crate::plan::{Again, Budget, Outcome, Planner, Request, Route, Step};
use thunderjaw_core::{Float, Occupancy};

/// Like A*, but a path turns only where something is in the way, and at any angle.
/// Nash, Daniel, Koenig and Felner (2007).
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(default, bound = ""))]
pub struct ThetaStar<T: Float = f64> {
    pub cell: T, // m
    /// Above 1 the search heads for the goal and opens fewer nodes, for a longer path.
    pub weight: T,
}

impl<T: Float> Default for ThetaStar<T> {
    fn default() -> Self { Self { cell: T::lit(0.1), weight: T::one() } }
}

impl<const D: usize, T: Float> Planner<D, T> for ThetaStar<T> {
    fn plan_watched(
        &self, request: &Request<D, T>, world: &dyn Occupancy<D, T>, budget: &Budget<'_>, watch: &mut dyn FnMut(Step<D, T>),
    ) -> Outcome<D, T> {
        search(request, world, budget, watch, self.cell, self.weight, true)
    }

    fn route(&self) -> Box<dyn Route<D, T> + Send> { Box::new(Again(*self)) }
}
