use super::{Ask, Hunt, Search, Task, Told, random::Even};
use crate::{Result, Setting};
use serde::{Deserialize, Serialize};

/// Many settings on a few seeds each, then the best third on three times as many, and so on until
/// the last ones have had every seed. Jamieson and Talwalkar (2016).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Halving {
    /// Seeds in the first round.
    pub first: u32,
    /// How many times fewer settings, with as many times more seeds, there are in each round.
    pub cut: u32,
}

impl Default for Halving {
    fn default() -> Self { Self { first: 2, cut: 3 } }
}

struct Rounds {
    left: std::vec::IntoIter<(usize, u32)>, // how many settings go on, to how many seeds
    first: Vec<Setting>,
}

impl Halving {
    /// The rounds if this many settings start, and the runs they take together.
    fn rounds(&self, settings: usize, seeds: u32) -> (Vec<(usize, u32)>, u64) {
        let cut = self.cut.max(2);
        let (mut rounds, mut runs) = (vec![], 0);
        let (mut left, mut to, mut had) = (settings, self.first.clamp(1, seeds), 0);
        loop {
            rounds.push((left, to));
            runs += left as u64 * u64::from(to - had);
            if to == seeds {
                return (rounds, runs);
            }
            (left, had, to) = (left.div_ceil(cut as usize), to, to.saturating_mul(cut).min(seeds));
        }
    }
}

impl Search for Halving {
    fn start(&self, task: &Task<'_>) -> Result<Box<dyn Hunt>> {
        task.one_goal("Halving")?;
        // As many as fit. `start` has had all its seeds by now, and does not take part.
        let budget = task.budget.saturating_sub(if task.start.is_some() { task.seeds.into() } else { 0 });
        let (mut low, mut high) = (0, budget as usize + 1);
        while high - low > 1 {
            let middle = (low + high) / 2;
            if self.rounds(middle, task.seeds).1 <= budget { low = middle } else { high = middle }
        }
        let mut places = Even::new(task.space.len(), &mut task.rng.clone());
        let first = (0..low).map(|_| task.space.setting(&places.next())).collect();
        Ok(Box::new(Rounds { left: self.rounds(low, task.seeds).0.into_iter(), first }))
    }
}

impl Hunt for Rounds {
    fn next(&mut self, told: &[Told]) -> Result<Vec<Ask>> {
        let Some((count, seeds)) = self.left.next() else { return Ok(vec![]) };
        let mut settings = std::mem::take(&mut self.first);
        if settings.is_empty() {
            let mut sorted: Vec<_> = told.iter().collect();
            sorted.sort_by(|a, b| a.mark.order(&b.mark)); // ties keep their order
            settings = sorted.into_iter().map(|told| told.setting.clone()).collect();
        }
        Ok(settings.into_iter().take(count).map(|setting| Ask { setting, runs: 0..seeds }).collect())
    }
}
