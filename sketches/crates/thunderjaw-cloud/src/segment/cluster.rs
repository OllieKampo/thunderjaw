use crate::{CloudIndex, Result, error::check};
use aloy_structures_core::DisjointSet;
use nalgebra::{Matrix3, Rotation3};
use thunderjaw_core::{Bounds, Detection, Float, PointCloud, Vector3};

/// Puts points into one group if there is a way from one to the other in short steps. Rusu (2009).
/// Take the ground away first, or it joins everything that stands on it.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct Clusters<T: Float = f64> {
    pub step: T,      // m
    pub per_metre: T, // m more for every metre from the sensor, as the beams spread out
    pub least: usize, // points in a group. Smaller ones are dropped
}

impl<T: Float> Default for Clusters<T> {
    fn default() -> Self { Self { step: T::lit(0.2), per_metre: T::lit(0.03), least: 5 } }
}

/// Points that belong together.
#[derive(Clone, Debug, PartialEq)]
pub struct Cluster<T: Float = f64> {
    pub points: Vec<u32>,
    pub bounds: Bounds<3, T>,
    /// Where the thing itself is, as a tracker takes it.
    pub detection: Detection<T>,
}

impl<T: Float> Clusters<T> {
    /// The group with the most points first.
    pub fn find(&self, index: &CloudIndex<T>) -> Result<Vec<Cluster<T>>> {
        check(self.step >= T::zero() && self.per_metre >= T::zero(), "a step is not below zero")?;
        check(self.least > 0, "a group has at least one point")?;
        let points = &index.cloud().points;
        let mut groups = DisjointSet::new();
        groups.extend(points.len());
        let mut found = vec![];
        for (i, point) in points.iter().enumerate() {
            index.look_within(point, self.step + self.per_metre * index.range(point), &mut found);
            for &(_, other) in &found { groups.merge(i, other as usize); }
        }
        let mut kept: Vec<Vec<usize>> = groups.groups();
        kept.retain(|group| group.len() >= self.least);
        for group in &mut kept { group.sort_unstable() }
        kept.sort_unstable_by_key(|group| (std::cmp::Reverse(group.len()), group[0]));
        Ok(kept.into_iter().map(|group| {
            let points: Vec<u32> = group.into_iter().map(|i| i as u32).collect();
            let (bounds, detection) = detection(index.cloud(), &points);
            Cluster { points, bounds, detection }
        }).collect())
    }
}

/// A sensor sees only the near side of a thing. Most things are about as deep as they are wide, so
/// the middle is taken to lie 0.45 widths behind the points, for a cloud whose z axis points up. The
/// covariance grows with the width too, because that is a guess and not noise.
fn detection<T: Float>(cloud: &PointCloud<T>, points: &[u32]) -> (Bounds<3, T>, Detection<T>) {
    let l = T::lit;
    let all = || points.iter().map(|&i| cloud.points[i as usize]);
    let first = cloud.points[points[0] as usize];
    let bounds = all().fold(Bounds { low: first, high: first }, |so_far, point| {
        Bounds { low: so_far.low.inf(&point), high: so_far.high.sup(&point) }
    });
    let mean = first + all().fold(Vector3::zeros(), |sum, point| sum + (point - first)) / l(points.len() as f64);
    let view = mean - cloud.seen_from;
    let turn = Rotation3::from_euler_angles(T::zero(), T::zero(), view.y.atan2(view.x));
    let (away, side) = (turn * Vector3::x(), turn * Vector3::y());
    let (low, high) = all().map(|point| (point - first).dot(&side)).fold((T::zero(), T::zero()), |(low, high), at| (low.min(at), high.max(at)));
    let (width, tall) = (high - low, bounds.high.z - bounds.low.z);
    let mut position = mean + away * (width * l(0.45));
    position.z = (bounds.low.z + bounds.high.z) * l(0.5);
    let deviation = Vector3::new(width * l(0.2), width * l(0.1), tall * l(0.25)) + Vector3::repeat(l(0.02));
    let turn = turn.into_inner();
    let covariance = turn * Matrix3::from_diagonal(&deviation.component_mul(&deviation)) * turn.transpose();
    (bounds, Detection { position, covariance })
}
