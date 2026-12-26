use crate::{Assignment, Costs, Hungarian};
use std::collections::BTreeMap;
use thunderjaw_core::{Float, Point3, TrackId, TrackedObject};

/// How well a tracker does against the truth, added up over a run. After Bernardin and
/// Stiefelhagen (2008).
#[derive(Clone, Debug, PartialEq)]
pub struct Score<T: Float = f64> {
    pub within: T, // m, how close an object must be to count as the target
    /// Targets followed and targets missed, one for each target and step.
    pub found: u64,
    pub missed: u64,
    /// Objects that are no target, one for each step.
    pub ghosts: u64,
    /// How often a target went from one number to another.
    pub swaps: u64,
    squares: T,
    last: BTreeMap<u32, TrackId>, // what each target was last followed as
}

impl<T: Float> Score<T> {
    pub fn new(within: T) -> Self {
        Self { within, found: 0, missed: 0, ghosts: 0, swaps: 0, squares: T::zero(), last: BTreeMap::new() }
    }

    /// Targets by a number of their own, and what the tracker said at the same time.
    pub fn add<'a>(&mut self, truth: &[(u32, Point3<T>)], objects: impl IntoIterator<Item = &'a TrackedObject<T>>) {
        let objects: Vec<_> = objects.into_iter().collect();
        // Whoever was followed a moment ago stays with the same number while that still fits.
        let mut costs = Costs::new(truth.len(), objects.len(), |t, o| {
            let off = (truth[t].1 - objects[o].position).norm();
            let same = self.last.get(&truth[t].0) == Some(&objects[o].id);
            if off > self.within { T::INFINITY } else if same { off - self.within * T::lit(1e3) } else { off }
        });
        costs.skip = None;
        let pairs = Hungarian.solve(&costs);
        for ((target, place), pair) in truth.iter().zip(&pairs) {
            let Some(object) = pair.map(|o| objects[o]) else {
                self.missed += 1;
                continue;
            };
            self.found += 1;
            self.squares += (place - object.position).norm_squared();
            let before = self.last.insert(*target, object.id);
            self.swaps += u64::from(before.is_some_and(|id| id != object.id));
        }
        self.ghosts += (objects.len() - pairs.iter().flatten().count()) as u64;
    }

    /// Adds up two runs, as if one had followed the other with other targets.
    pub fn merge(&mut self, other: &Self) {
        self.found += other.found;
        self.missed += other.missed;
        self.ghosts += other.ghosts;
        self.swaps += other.swaps;
        self.squares += other.squares;
    }

    /// The usual distance between a target and its object, in metres.
    pub fn error(&self) -> T { (self.squares / T::lit(self.found.max(1) as f64)).sqrt() }
}
