use super::{Ask, Hunt, Search, Task, grid::Plan};
use crate::Result;
use crate::math::pow;
use serde::{Deserialize, Serialize};
use thunderjaw_core::Rng;

/// As many settings as the budget has room for, spread evenly over the space from a random
/// start. Hard to beat with few parameters and plenty of runs, and it takes any space.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Random {}

impl Search for Random {
    fn start(&self, task: &Task<'_>) -> Result<Box<dyn Hunt>> {
        let mut places = Even::new(task.space.len(), &mut task.rng.clone());
        let ask = |_| Ask { setting: task.space.setting(&places.next()), runs: 0..task.seeds };
        Ok(Box::new(Plan(Some((0..task.room()).map(ask).collect()))))
    }
}

/// Places from 0 to 1 in every direction that never bunch up, however many are taken. Each
/// steps on from the last by powers of a number like the golden ratio. Roberts (2018).
pub(super) struct Even {
    place: Vec<f64>,
    step: Vec<f64>,
}

impl Even {
    pub fn new(size: usize, rng: &mut Rng) -> Self {
        // The number that solves xⁿ⁺¹ = x + 1.
        let ratio = (0..60).fold(2.0, |x, _| pow(1.0 + x, 1.0 / (size as f64 + 1.0)));
        Self {
            place: (0..size).map(|_| rng.uniform()).collect(),
            step: (0..size).map(|i| pow(ratio, -(i as f64 + 1.0))).collect(),
        }
    }

    pub fn next(&mut self) -> Vec<f64> {
        for (place, step) in self.place.iter_mut().zip(&self.step) {
            *place = (*place + step) % 1.0;
        }
        self.place.clone()
    }
}
