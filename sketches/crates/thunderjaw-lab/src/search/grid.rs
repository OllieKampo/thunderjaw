use super::{Ask, Hunt, Search, Task, Told};
use crate::{Error, Result};
use serde::{Deserialize, Serialize};

/// Every combination. With one parameter it is a sweep, and draws a curve.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Grid {
    /// Values along each parameter that cannot be counted, with both ends among them.
    pub steps: u32,
}

impl Default for Grid {
    fn default() -> Self { Self { steps: 10 } }
}

impl Search for Grid {
    fn start(&self, task: &Task<'_>) -> Result<Box<dyn Hunt>> {
        let counts: Vec<u64> = task.space.iter().map(|(_, param)| param.count().unwrap_or(self.steps.into())).collect();
        let all = counts.iter().try_fold(1u64, |all, count| all.checked_mul(*count)).unwrap_or(u64::MAX);
        if all > task.room() {
            let have = task.room();
            return Err(Error::Search(format!("the grid has {all} settings, and the budget has room for {have}")));
        }
        let setting = |mut index: u64| {
            let place: Vec<f64> = task.space.iter().zip(&counts).map(|((_, param), count)| {
                let step = index % count;
                index /= count;
                match param.count() {
                    None => step as f64 / (count - 1).max(1) as f64,
                    Some(_) => (step as f64 + 0.5) / *count as f64,
                }
            }).collect();
            Ask { setting: task.space.setting(&place), runs: 0..task.seeds }
        };
        Ok(Box::new(Plan(Some((0..all).map(setting).collect()))))
    }
}

/// Settings that are all known from the start.
pub(super) struct Plan(pub Option<Vec<Ask>>);
impl Hunt for Plan {
    fn next(&mut self, _: &[Told]) -> Result<Vec<Ask>> { Ok(self.0.take().unwrap_or_default()) }
}
