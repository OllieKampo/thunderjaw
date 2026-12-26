use crate::error::check;
use crate::graph::residual::Residual;
use crate::{Error, Graph, Pose, Result};
use thunderjaw_core::{Float, Matrix, Vector};

mod cholesky;
use cholesky::{Blocks, Order};

/// Moves the poses of a graph to where they agree best with everything that was measured. It
/// finds the nearest best place and no other, so the graph has to begin near it.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct Solve<T: Float = f64> {
    pub method: Method,
    pub steps: u32, // at most
    /// It has settled when a step makes the strain less by a smaller share than this.
    pub tolerance: T,
    /// How many deviations a doubted edge may be off before it is believed less.
    pub doubt: T,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(rename_all = "snake_case"))]
pub enum Method {
    /// The whole step to where the graph would be best if it were straight. Quick, and it may
    /// overshoot.
    GaussNewton,
    /// Shorter steps, straighter downhill, for as long as the long ones make things worse.
    #[default]
    LevenbergMarquardt,
}

impl<T: Float> Default for Solve<T> {
    fn default() -> Self { Self { method: Method::default(), steps: 50, tolerance: T::lit(1e-6), doubt: T::lit(3.0) } }
}

/// How the graph came to rest.
#[derive(Clone, Debug, PartialEq)]
pub struct Solved<T: Float = f64> {
    /// The strain of all edges together, before the first step and after each one.
    pub strain: Vec<T>,
    pub settled: bool,
}

impl<T: Float> Solve<T> {
    pub fn run<P: Pose<N, T>, const N: usize>(&self, graph: &mut Graph<P, N, T>) -> Result<Solved<T>> {
        check(self.tolerance > T::zero(), "the tolerance is more than zero")?;
        check(self.doubt > T::zero(), "the doubt begins above zero")?;
        graph.validate()?;
        let mut told = Solved { strain: vec![self.strain(graph, &graph.poses)], settled: false };
        if graph.poses.len() < 2 { return Ok(Solved { settled: true, ..told }) }
        // The first pose stays, so it has no block.
        let order = Order::new(graph.poses.len() - 1, graph.edges.iter().filter(|e| e.from > 0 && e.to > 0).map(|e| (e.from as u32 - 1, e.to as u32 - 1)));
        let mut damping = if self.method == Method::GaussNewton { T::zero() } else { T::lit(1e-4) };
        let mut poses = graph.poses.clone();
        for _ in 0..self.steps {
            let (matrix, right) = self.straighten(graph, &poses);
            let before = told.strain[told.strain.len() - 1];
            loop {
                let mut damped = matrix.clone();
                for block in &mut damped.diagonal { for i in 0..N { block[(i, i)] *= T::one() + damping } }
                let by = match order.solve(&damped, &right) {
                    Ok(by) => by,
                    // Rounding can do this to a long chain in f32, and shorter steps mend it.
                    Err(_) if damping > T::zero() && damping < T::one() => { damping *= T::lit(10.0); continue }
                    Err(block) => return Err(Error::Loose(block + 1)),
                };
                let next: Vec<P> = std::iter::once(poses[0]).chain(poses[1..].iter().zip(&by).map(|(pose, by)| *pose * P::exp(by))).collect();
                let after = self.strain(graph, &next);
                if !after.is_finite() && damping == T::zero() { return Err(Error::NotFinite) }
                if damping > T::zero() && !(after <= before) {
                    damping *= T::lit(10.0);
                    if damping < T::lit(1e12) { continue }
                    told.settled = true; // no step helps
                } else {
                    damping *= T::lit(0.1);
                    poses = next;
                    told.strain.push(after);
                    told.settled = (before - after).abs() <= before * self.tolerance;
                }
                break;
            }
            if told.settled { break }
        }
        graph.poses = poses;
        Ok(told)
    }

    /// What is made small: half the square of how far each edge is off, in deviations. A doubted
    /// edge counts less and less beyond `doubt`.
    fn strain<P: Pose<N, T>, const N: usize>(&self, graph: &Graph<P, N, T>, poses: &[P]) -> T {
        graph.edges.iter().fold(T::zero(), |sum, edge| {
            let off = Residual::off(edge, &poses[edge.from], &poses[edge.to]);
            sum + self.cost(edge.doubted, (edge.information * off).dot(&off)).0
        }) * T::lit(0.5)
    }

    /// The cost of a square of deviations, and its slope, which is how much the edge still pulls.
    fn cost(&self, doubted: bool, square: T) -> (T, T) {
        if !doubted { return (square, T::one()) }
        let c = self.doubt * self.doubt;
        let less = T::one() / (T::one() + square / c);
        (c * (square / c).ln_1p(), less)
    }

    fn straighten<P: Pose<N, T>, const N: usize>(&self, graph: &Graph<P, N, T>, poses: &[P]) -> (Blocks<N, T>, Vec<Vector<T, N>>) {
        let free = poses.len() - 1;
        let mut matrix = Blocks { diagonal: vec![Matrix::zeros(); free], others: Vec::with_capacity(graph.edges.len()) };
        let mut right = vec![Vector::zeros(); free];
        for edge in &graph.edges {
            let Residual { off, by_from, by_to } = Residual::new(edge, &poses[edge.from], &poses[edge.to]);
            let pull = self.cost(edge.doubted, (edge.information * off).dot(&off)).1;
            let weighed = [by_from, by_to].map(|by| by.transpose() * edge.information * pull);
            for (pose, by, weighed) in [(edge.from, &by_from, &weighed[0]), (edge.to, &by_to, &weighed[1])] {
                if pose == 0 { continue }
                matrix.diagonal[pose - 1] += weighed * by;
                right[pose - 1] -= weighed * off;
            }
            if edge.from > 0 && edge.to > 0 { matrix.others.push((edge.from as u32 - 1, edge.to as u32 - 1, weighed[0] * by_to)) }
        }
        (matrix, right)
    }
}
