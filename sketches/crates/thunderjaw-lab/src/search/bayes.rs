use super::{Ask, Hunt, Search, Task, Told, gaussian_process::{Process, Shape}, random::Even};
use crate::math::{exp, ln};
use crate::{Mark, Param, Result, Space};
use serde::{Deserialize, Serialize};
use thunderjaw_core::Rng;

/// Draws a likely map of the score from every setting so far, and tries the place that promises
/// most. For runs that take seconds or more, with up to a few hundred settings.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Bayes {
    /// Settings tried before there is a map. If left out, twice the number of parameters and 4.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub first: Option<u32>,
    /// Settings tried at once. One is best if the seeds alone keep every core busy.
    pub batch: u32,
}

impl Default for Bayes {
    fn default() -> Self { Self { first: None, batch: 1 } }
}

impl Search for Bayes {
    fn start(&self, task: &Task<'_>) -> Result<Box<dyn Hunt>> {
        task.one_goal("Bayes")?;
        Ok(Box::new(Maps::new(self.first, self.batch, task)))
    }
}

pub(super) struct Maps {
    space: Space,
    seeds: u32,
    first: Option<Vec<Vec<f64>>>,
    batch: u32,
    rng: Rng,
    pub tried: Vec<(Vec<f64>, Mark)>,
    shape: Option<Shape>,
}

impl Maps {
    pub fn new(first: Option<u32>, batch: u32, task: &Task<'_>) -> Self {
        let mut rng = task.rng.clone();
        let mut places = Even::new(task.space.len(), &mut rng);
        let count = first.unwrap_or(2 * task.space.len() as u32 + 4).max(2);
        let first = Some((0..count).map(|_| places.next()).collect());
        Self { space: task.space.clone(), seeds: task.seeds, first, batch: batch.max(1), rng, tried: vec![], shape: None }
    }

    /// The next places, where lower values are better.
    pub fn ask(&mut self, values: &[f64]) -> Vec<Ask> {
        let count = values.len() as f64;
        let mean = values.iter().sum::<f64>() / count;
        let deviation = (values.iter().map(|v| (v - mean) * (v - mean)).sum::<f64>() / count).sqrt().max(1e-300);
        let values: Vec<_> = values.iter().map(|value| (value - mean) / deviation).collect();
        let places: Vec<_> = self.tried.iter().map(|(place, _)| spread(&self.space, place)).collect();
        let mut map = Process::fit(places, &values, self.shape.as_ref(), &mut self.rng);
        self.shape = Some(map.shape.clone());
        let mut asks = vec![];
        for _ in 0..self.batch {
            let place = self.most_promising(&map);
            map = map.believe(spread(&self.space, &place));
            asks.push(Ask { setting: self.space.setting(&place), runs: 0..self.seeds });
        }
        asks
    }

    fn most_promising(&mut self, map: &Process) -> Vec<f64> {
        let Self { space, tried, rng, .. } = self;
        let size = space.len();
        // What the map says about the best place so far, and not the luckiest score.
        let known: Vec<_> = tried.iter().map(|(place, _)| (map.guess(&spread(space, place)).0, place)).collect();
        let (least, middle) = known.iter().min_by(|a, b| a.0.total_cmp(&b.0)).map(|(value, place)| (*value, (*place).clone())).unwrap();
        let promise = |place: &[f64]| {
            let (value, unsure) = map.guess(&spread(space, place));
            hope((least - value) / unsure) + ln(unsure)
        };
        let mut places = Even::new(size, rng);
        let mut all: Vec<Vec<f64>> = (0..256 * size.min(8)).map(|_| places.next()).collect();
        for reach in [0.1, 0.03, 0.01, 0.003] {
            all.extend((0..16).map(|_| step(&middle, reach, space, rng)));
        }
        let mut best: Vec<_> = all.into_iter().map(|place| (promise(&place), place)).collect();
        best.sort_by(|a, b| b.0.total_cmp(&a.0));
        best.truncate(4);
        for (found, place) in &mut best {
            for reach in [0.05, 0.02, 0.01, 0.005, 0.002, 0.001, 0.0003, 0.0001] {
                for _ in 0..4 * size {
                    let next = step(place, reach, space, rng);
                    let promised = promise(&next);
                    if promised > *found { (*found, *place) = (promised, next) }
                }
            }
        }
        best.into_iter().max_by(|a, b| a.0.total_cmp(&b.0)).unwrap().1
    }
}

/// One coordinate for each number, and one for each word of a choice, so that no word is
/// nearer to one than to another.
fn spread(space: &Space, place: &[f64]) -> Vec<f64> {
    let mut spread = vec![];
    for ((_, param), u) in space.iter().zip(place) {
        match (param, param.count()) {
            (Param::OneOf(values), _) => {
                let chosen = (u * values.len() as f64) as usize;
                spread.extend((0..values.len()).map(|i| if i == chosen.min(values.len() - 1) { 1.0 } else { 0.0 }));
            }
            // A whole number is where it is run, and not where the search wanted it.
            (_, Some(count)) => spread.push((((u * count as f64) as u64).min(count - 1) as f64 + 0.5) / count as f64),
            (_, None) => spread.push(*u),
        }
    }
    spread
}

/// A little way off in some of the directions. A choice jumps to another word now and then.
fn step(from: &[f64], reach: f64, space: &Space, rng: &mut Rng) -> Vec<f64> {
    let mut place = from.to_vec();
    let sure = rng.below(place.len() as u64) as usize;
    for (i, ((_, param), u)) in space.iter().zip(&mut place).enumerate() {
        match param {
            Param::OneOf(_) => if rng.happens(0.1) { *u = rng.uniform() },
            _ => if i == sure || rng.happens(0.5) {
                let least = param.count().map_or(0.0, |count| 1.0 / count as f64);
                *u = (*u + rng.gaussian(0.0, reach.max(least))).clamp(0.0, 1.0);
            },
        }
    }
    place
}

impl Hunt for Maps {
    fn next(&mut self, told: &[Told]) -> Result<Vec<Ask>> {
        self.learn(told)?;
        if let Some(first) = self.first.take() {
            return Ok(first.iter().map(|place| Ask { setting: self.space.setting(place), runs: 0..self.seeds }).collect());
        }
        let values = by_order(&self.tried);
        Ok(self.ask(&values))
    }
}

impl Maps {
    pub fn learn(&mut self, told: &[Told]) -> Result<()> {
        for told in told {
            self.tried.push((self.space.place(&told.setting)?, told.mark.clone()));
        }
        Ok(())
    }
    /// The places to try first, or nothing if that was done.
    pub fn first(&mut self) -> Option<Vec<Ask>> {
        let first = self.first.take()?;
        Some(first.iter().map(|place| Ask { setting: self.space.setting(place), runs: 0..self.seeds }).collect())
    }
}

/// Scores as numbers a map can be drawn through. A setting that breaks a limit, or that failed,
/// is as bad as the worst sound one and a little worse for each that is better than it.
pub(super) fn by_order(tried: &[(Vec<f64>, Mark)]) -> Vec<f64> {
    let sound = |mark: &Mark| mark.broken.iter().all(|broken| *broken == 0.0);
    let values: Vec<f64> = tried.iter().filter(|(_, mark)| sound(mark)).map(|(_, mark)| mark.goals[0]).collect();
    let mut sorted = values.clone();
    sorted.sort_by(f64::total_cmp);
    let (least, most) = (sorted.first().copied().unwrap_or(0.0), sorted.last().copied().unwrap_or(0.0));
    let step = if most > least { (most - least) / values.len() as f64 } else { 1.0 };
    let better = |mark: &Mark| tried.iter().filter(|(_, other)| !sound(other) && other.order(mark).is_lt()).count() as f64;
    tried.iter().map(|(_, mark)| if sound(mark) { mark.goals[0] } else { most + step * (1.0 + better(mark)) }).collect()
}

/// The logarithm of the improvement to expect from a value that is `z` deviations better than
/// the best. Ament and others (2023), so that it still tells two hopeless places apart.
fn hope(z: f64) -> f64 {
    let c = 0.5 * ln(2.0 * std::f64::consts::PI);
    if z > -1.0 {
        ln(exp(-0.5 * z * z - c) + z * below(z))
    } else if z > -1e5 {
        // φ(z) + z·Φ(z), with φ(z) taken out in front.
        let ratio = tail(-z); // Φ(z)/φ(z)
        -0.5 * z * z - c + ln((1.0 + z * ratio).max(1e-300))
    } else {
        -0.5 * z * z - c - 2.0 * ln(-z)
    }
}

/// How often a normal number stays under `z`.
fn below(z: f64) -> f64 {
    let c = 0.5 * ln(2.0 * std::f64::consts::PI);
    if z > 0.0 { 1.0 - below(-z) } else { exp(-0.5 * z * z - c) * tail(-z) }
}

/// Mills' ratio: how often a normal number exceeds `x`, over how dense it is there.
fn tail(x: f64) -> f64 {
    if x < 3.0 {
        // φ(x)·(x + x³/3 + x⁵/15 + …) is what lies between 0 and x.
        let (mut term, mut sum, mut n) = (x, x, 1.0);
        while term > 1e-17 * sum && term > 0.0 {
            n += 2.0;
            term *= x * x / n;
            sum += term;
        }
        (0.5 * std::f64::consts::PI).sqrt() * exp(0.5 * x * x) - sum
    } else {
        // Laplace's continued fraction, from the far end.
        let terms = (30.0 + 1000.0 / (x * x)).min(200.0) as u32;
        1.0 / (1..=terms).rev().fold(x, |rest, n| x + f64::from(n) / rest)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Against numbers worked out to 30 digits.
    #[test]
    fn hope_is_right_at_every_size() {
        for (z, right) in [(1.0, 0.08003), (0.0, -0.91894)] {
            assert!((hope(z) - right).abs() < 1e-4, "{z}: {}", hope(z));
        }
        // The branches meet.
        for z in [-1.0, -3.0, -1e5] {
            let (a, b) = (hope(z * (1.0 - 1e-9)), hope(z * (1.0 + 1e-9)));
            assert!(((a - b) / a).abs() < 1e-6, "{z}: {a} {b}");
        }
    }
}
