//! Stands in for the point index of aloy's geometry crate, which has no code yet. The search is
//! the trial version that was raced against kiddo. It asks for nothing but arithmetic of its
//! number type, and aloy's has to do the same: a trait of aloy's own would have to be named in
//! every signature of this crate that is written for any `Float`.
use std::ops::{Add, Mul, Sub};

const LEAF: usize = 16;

/// A fixed set of points, arranged once so that the ones near a place are found quickly. Friedman,
/// Bentley and Finkel (1977). Of two points equally far, the one that came first is nearer.
#[derive(Clone, Debug)]
pub struct Tree<const D: usize, T> {
    points: Vec<[T; D]>, // in the order of the leaves, so that neighbours lie side by side
    ids: Vec<u32>,
    cuts: Vec<(u8, T)>, // the axis and the place where each node is cut in two
}

impl<const D: usize, T> Tree<D, T>
where
    T: Copy + PartialOrd + Default + Add<Output = T> + Sub<Output = T> + Mul<Output = T>,
{
    /// No coordinate may be NaN.
    pub fn new(points: impl ExactSizeIterator<Item = [T; D]>) -> Self {
        let mut all: Vec<(u32, [T; D])> = points.enumerate().map(|(i, p)| (i as u32, p)).collect();
        let leaves = all.len().div_ceil(LEAF).next_power_of_two();
        let mut cuts = vec![(0, T::default()); leaves];
        split(&mut all, 1, leaves, &mut cuts);
        Self { ids: all.iter().map(|p| p.0).collect(), points: all.into_iter().map(|p| p.1).collect(), cuts }
    }

    /// The nearest points within a distance, given squared, the nearest first.
    pub fn nearest_few(&self, to: &[T; D], count: usize, mut within: T, found: &mut Vec<(T, u32)>) {
        found.clear();
        if count == 0 { return }
        self.walk(to, (1, self.cuts.len()), (0, self.points.len()), &mut within, &mut |far, id, within| {
            if found.len() == count {
                if (far, id) >= found[count - 1] { return }
                found.pop();
            }
            let place = found.partition_point(|other| *other < (far, id));
            found.insert(place, (far, id));
            if found.len() == count { *within = found[count - 1].0 }
        });
    }

    pub fn nearest(&self, to: &[T; D], mut within: T) -> Option<(T, u32)> {
        let mut best = None;
        self.walk(to, (1, self.cuts.len()), (0, self.points.len()), &mut within, &mut |far, id, within| {
            if best.is_none_or(|best| (far, id) < best) { (best, *within) = (Some((far, id)), far) }
        });
        best
    }

    /// Every point within a distance, given squared, in no order.
    pub fn within(&self, to: &[T; D], mut within: T, found: &mut Vec<(T, u32)>) {
        found.clear();
        self.walk(to, (1, self.cuts.len()), (0, self.points.len()), &mut within, &mut |far, id, _| found.push((far, id)));
    }

    /// Shows `see` every point that may be within the limit, which it may lower.
    fn walk(&self, to: &[T; D], (node, leaves): (usize, usize), (from, len): (usize, usize), limit: &mut T, see: &mut impl FnMut(T, u32, &mut T)) {
        if leaves == 1 {
            for i in from..from + len {
                let mut far = T::default();
                for axis in 0..D {
                    let off = self.points[i][axis] - to[axis];
                    far = far + off * off;
                }
                if far <= *limit { see(far, self.ids[i], limit) }
            }
            return;
        }
        let (axis, cut) = self.cuts[node];
        let off = to[axis as usize] - cut;
        let half = middle(len, leaves);
        let (low, high) = ((node * 2, (from, half)), (node * 2 + 1, (from + half, len - half)));
        let (near, other) = if off < T::default() { (low, high) } else { (high, low) };
        self.walk(to, (near.0, leaves / 2), near.1, limit, see);
        if off * off <= *limit { self.walk(to, (other.0, leaves / 2), other.1, limit, see) }
    }
}

/// How many of a node's points go to its low side, so that all leaves are equally full.
fn middle(len: usize, leaves: usize) -> usize { (len * (leaves / 2)).div_ceil(leaves) }

fn split<const D: usize, T: Copy + PartialOrd + Sub<Output = T>>(all: &mut [(u32, [T; D])], node: usize, leaves: usize, cuts: &mut [(u8, T)]) {
    if leaves == 1 { return }
    let widths: [T; D] = std::array::from_fn(|axis| {
        let first = all[0].1[axis];
        let (low, high) = all.iter().fold((first, first), |(low, high), (_, p)| {
            (if p[axis] < low { p[axis] } else { low }, if p[axis] > high { p[axis] } else { high })
        });
        high - low
    });
    let axis = (1..D).fold(0, |widest, axis| if widths[axis] > widths[widest] { axis } else { widest });
    let half = middle(all.len(), leaves);
    // Equal places are told apart by number, so a wall splits as well as any other points.
    all.select_nth_unstable_by(half, |a, b| a.1[axis].partial_cmp(&b.1[axis]).unwrap().then(a.0.cmp(&b.0)));
    cuts[node] = (axis as u8, all[half].1[axis]);
    let (low, high) = all.split_at_mut(half);
    split(low, node * 2, leaves / 2, cuts);
    split(high, node * 2 + 1, leaves / 2, cuts);
}
