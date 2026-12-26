use crate::{Error, Result};
use thunderjaw_core::{Float, Matrix, Transform2, Transform3};

mod pose;
pub(crate) mod residual;
pub use pose::Pose;
use residual::Residual;

/// The memory of SLAM: every pose that was kept, and what was measured between them. The first
/// pose stays where it is, and all others hang from it.
#[derive(Clone, Debug, PartialEq)]
pub struct Graph<P, const N: usize, T: Float = f64> {
    pub poses: Vec<P>,
    pub edges: Vec<Edge<P, N, T>>,
}

/// In the plane, for a robot on the ground.
pub type PoseGraph<T = f64> = Graph<Transform2<T>, 3, T>;
/// In space.
pub type PoseGraph3<T = f64> = Graph<Transform3<T>, 6, T>;

/// One pose seen from another.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Edge<P, const N: usize, T: Float = f64> {
    pub from: usize,
    pub to: usize,
    /// The step from one to the other.
    pub measured: P,
    /// How sure it is: the inverse of the covariance of a small motion at its end, linear part
    /// first.
    pub information: Matrix<T, N, N>,
    /// Whether it may be plain wrong, as a closed loop may. It then pulls less, the more it
    /// disagrees with all the others.
    pub doubted: bool,
}

impl<P, const N: usize, T: Float> Default for Graph<P, N, T> {
    fn default() -> Self { Self { poses: vec![], edges: vec![] } }
}

impl<const N: usize, T: Float, P: Pose<N, T>> Graph<P, N, T> {
    /// How far an edge is from what it measured, as a small motion.
    pub fn off(&self, edge: &Edge<P, N, T>) -> thunderjaw_core::Vector<T, N> {
        Residual::off(edge, &self.poses[edge.from], &self.poses[edge.to])
    }

    /// The square of the same, in deviations. If the edges are as sure as they say, it is about
    /// `N` on average for a graph with many loops.
    pub fn strain(&self, edge: &Edge<P, N, T>) -> T {
        let off = self.off(edge);
        (edge.information * off).dot(&off)
    }

    /// Whether it can be solved: every pose is tied to the first one, and every number is one.
    pub fn validate(&self) -> Result<()> {
        let sound = |edge: &Edge<P, N, T>| edge.from != edge.to && edge.from.max(edge.to) < self.poses.len();
        if let Some(index) = self.edges.iter().position(|edge| !sound(edge)) { return Err(Error::Edge(index)) }
        // Every pose has to hang from the first one. Each points to an earlier one it is tied to.
        let mut tied: Vec<usize> = (0..self.poses.len()).collect();
        fn root(tied: &mut [usize], mut at: usize) -> usize {
            while tied[at] != at { tied[at] = tied[tied[at]]; at = tied[at] }
            at
        }
        for edge in &self.edges {
            let (a, b) = (root(&mut tied, edge.from), root(&mut tied, edge.to));
            tied[a.max(b)] = a.min(b);
        }
        if let Some(loose) = (0..self.poses.len()).find(|&pose| root(&mut tied, pose) != 0) { return Err(Error::Loose(loose)) }
        let finite = |edge: &Edge<P, N, T>| edge.information.iter().all(|v| v.is_finite()) && edge.measured.log().iter().all(|v| v.is_finite());
        if self.edges.iter().all(finite) && self.poses.iter().all(|pose| pose.log().iter().all(|v| v.is_finite())) { Ok(()) } else { Err(Error::NotFinite) }
    }
}
