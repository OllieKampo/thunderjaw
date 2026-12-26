use crate::error::check;
use crate::{Edge, FlatScan, Picture, PoseGraph, Result, Search};
use thunderjaw_cloud::{CloudIndex, Icp};
use thunderjaw_core::{Float, Matrix, Point2, PointCloud, Transform2};

/// Notices that a robot has come back to a place it has seen before.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct LoopClosure<T: Float = f64> {
    /// m. How near an old pose has to be for its scans to show the same walls.
    pub near: T,
    /// How far off the robot may be by now, as a share of its way since the last closed loop. It
    /// looks 0.5 m further than that, and never further than `search.reach`.
    pub drift: T,
    pub search: Search<T>,
    /// If another place fits this share as well as the best, nobody can say which it is.
    pub rival: T,
    /// m, along the way. What the robot has seen since then is no return.
    pub apart: T,
    /// m, along the way, from one closed loop to the next. One in each spot is enough.
    pub every: T,
    /// How many scans before and after the old one make the picture to look in.
    pub around: usize,
    pub icp: Icp<T>,
    /// The share of points that have to lie on the old walls in the end.
    pub least: T,
}

impl<T: Float> Default for LoopClosure<T> {
    fn default() -> Self {
        Self {
            near: T::lit(2.0),
            drift: T::lit(0.03),
            search: Search { least: T::lit(0.6), reach: T::lit(5.0), ..Search::default() },
            rival: T::lit(0.9),
            apart: T::lit(10.0),
            every: T::lit(1.0),
            around: 10,
            icp: Icp { reach: T::lit(0.3), close: T::lit(0.1), ..Icp::default() },
            least: T::lit(0.7),
        }
    }
}

/// Points of several scans, all in one frame.
pub(crate) fn gather<'a, T: Float>(scans: impl Iterator<Item = (Transform2<T>, &'a FlatScan<T>)>) -> PointCloud<T> {
    let mut all = PointCloud::default();
    for (pose, scan) in scans { all.append(&scan.walls.to_parent(&pose.to_spatial(T::zero()))) }
    all
}

/// Points seen from above.
pub(crate) fn seen<T: Float>(cloud: &PointCloud<T>) -> Vec<Point2<T>> { cloud.points.iter().map(|point| point.xy()).collect() }

/// The part of ICP's 6 by 6 numbers that is about the plane.
pub(crate) fn flat<T: Float>(m: &Matrix<T, 6, 6>) -> Matrix<T, 3, 3> { Matrix::from_fn(|i, j| m[([0, 1, 5][i], [0, 1, 5][j])]) }

impl<T: Float> LoopClosure<T> {
    /// Looks whether the last pose of a graph is near an older one, and gives the edge between the
    /// two. `scans` has one for each pose, `driven` how far the robot had come by then, and
    /// `noise` is how far points are off the walls, in m.
    pub fn find(&self, graph: &PoseGraph<T>, scans: &[FlatScan<T>], driven: &[T], noise: T) -> Result<Option<Edge<Transform2<T>, 3, T>>> {
        check(self.apart > T::zero(), "loops are longer than zero")?;
        let Some(here) = graph.poses.len().checked_sub(1) else { return Ok(None) };
        let pose = graph.poses[here];
        let closed = graph.edges.iter().rev().find(|edge| edge.doubted).map(|edge| driven[edge.to]);
        if closed.is_some_and(|closed| driven[here] - closed < self.every) { return Ok(None) }
        let far = |old: &Transform2<T>| (old.translation - pose.translation).norm();
        let old = (0..here).take_while(|&old| driven[here] - driven[old] > self.apart).map(|old| (far(&graph.poses[old]), old));
        let Some((away, old)) = old.min_by(|a, b| a.partial_cmp(b).unwrap()) else { return Ok(None) };
        let since = driven[here] - closed.map_or(driven[old], |closed| closed.max(driven[old]));
        let reach = self.search.reach.min(T::lit(0.5) + self.drift * since);
        if away > self.near + reach { return Ok(None) }
        let then = graph.poses[old].inverse();
        let last = (0..here).take_while(|&old| driven[here] - driven[old] > self.apart).count();
        let around = old.saturating_sub(self.around)..(old + self.around + 1).min(last);
        let walls = CloudIndex::new(gather(around.map(|at| (then * graph.poses[at], &scans[at]))))?;
        let picture = Picture::new(&seen(walls.cloud()), T::lit(0.05), T::lit(0.05))?;
        let points = seen(&scans[here].walls);
        let places = Search { reach, ..self.search }.places(&points, &picture, &(then * pose), self.rival, 2)?;
        let [found] = places[..] else { return Ok(None) };
        let Ok(fit) = self.icp.align(&scans[here].walls, &walls, found.pose.to_spatial(T::zero())) else { return Ok(None) };
        if fit.overlap < self.least { return Ok(None) }
        let information = flat(&fit.grip) / (noise * noise);
        Ok(Some(Edge { from: old, to: here, measured: fit.fixed_to_moving.to_planar(), information, doubted: true }))
    }
}
