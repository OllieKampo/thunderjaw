use super::{Ask, Hunt, Search, Task, Told, bayes::Maps};
use crate::{Mark, Result};
use serde::{Deserialize, Serialize};
use thunderjaw_core::Rng;

/// For goals that pull against each other. It draws a map as `Bayes` does, each time of another
/// mix of the goals, so that the settings it tries spread along the front. Knowles (2006).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Pareto {
    /// Settings tried at once, each for a mix of its own.
    pub batch: u32,
}

impl Default for Pareto {
    fn default() -> Self { Self { batch: 1 } }
}

impl Search for Pareto {
    fn start(&self, task: &Task<'_>) -> Result<Box<dyn Hunt>> {
        Ok(Box::new(Mixes { maps: Maps::new(None, 1, task), batch: self.batch.max(1), goals: task.goals, rng: task.rng.child(1) }))
    }
}

struct Mixes {
    maps: Maps,
    batch: u32,
    goals: usize,
    rng: Rng,
}

impl Hunt for Mixes {
    fn next(&mut self, told: &[Told]) -> Result<Vec<Ask>> {
        self.maps.learn(told)?;
        if let Some(first) = self.maps.first() {
            return Ok(first);
        }
        let mut asks = vec![];
        for _ in 0..self.batch {
            // Any mix that adds up to one, all as likely.
            let shares: Vec<f64> = (0..self.goals).map(|_| -crate::math::ln(1.0 - self.rng.uniform::<f64>())).collect();
            let sum: f64 = shares.iter().sum();
            let mixed = mix(&self.maps.tried, &shares.iter().map(|share| share / sum).collect::<Vec<_>>());
            asks.extend(self.maps.ask(&super::bayes::by_order(&mixed)));
        }
        Ok(asks)
    }
}

/// One goal in place of several: the one that is worst after weighing, and a little of the sum.
/// Unlike a plain sum it can reach a front that bends inward.
fn mix(tried: &[(Vec<f64>, Mark)], shares: &[f64]) -> Vec<(Vec<f64>, Mark)> {
    let range = |goal: usize| {
        let values = tried.iter().map(|(_, mark)| mark.goals[goal]).filter(|value| value.is_finite());
        values.fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), v| (low.min(v), high.max(v)))
    };
    let ranges: Vec<_> = (0..shares.len()).map(range).collect();
    let one = |mark: &Mark| {
        let parts = mark.goals.iter().zip(&ranges).zip(shares).map(|((value, (low, high)), share)| {
            share * (value - low) / (high - low).max(1e-300)
        });
        let parts: Vec<f64> = parts.collect();
        parts.iter().copied().fold(0.0, f64::max) + 0.05 * parts.iter().sum::<f64>()
    };
    tried.iter().map(|(place, mark)| (place.clone(), Mark { broken: mark.broken.clone(), goals: vec![one(mark)] })).collect()
}
