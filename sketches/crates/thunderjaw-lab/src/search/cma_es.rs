use super::{Ask, Hunt, Search, Task, Told};
use crate::math::{exp, ln, pow};
use crate::{Error, Param, Result, Space};
use nalgebra::{DMatrix, DVector, SymmetricEigen};
use serde::{Deserialize, Serialize};
use thunderjaw_core::Rng;

/// Tries a cloud of settings, moves the cloud toward the better half and stretches it along the
/// way it went. For numbers that depend on each other, with a few hundred settings or more.
/// Hansen, "The CMA Evolution Strategy: A Tutorial" (2016), with its numbers.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct CmaEs {
    /// How wide the first cloud is, as a share of each parameter's range.
    pub width: f64,
    /// Settings in each cloud. If left out, 4 and three for each time the number of parameters
    /// grows by e.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub size: Option<u32>,
    /// Whether each cloud gets seeds of its own. What one cloud owes to lucky seeds is then lost
    /// again in the next.
    pub new_seeds: bool,
}

impl Default for CmaEs {
    fn default() -> Self { Self { width: 0.3, size: None, new_seeds: true } }
}

impl Search for CmaEs {
    fn start(&self, task: &Task<'_>) -> Result<Box<dyn Hunt>> {
        task.one_goal("CMA-ES")?;
        if let Some((name, _)) = task.space.iter().find(|(_, param)| matches!(param, Param::OneOf(_))) {
            return Err(Error::Search(format!("CMA-ES needs numbers it can go up and down in, and {name} is a choice")));
        }
        let size = task.space.len();
        let middle = match task.start {
            Some(start) => task.space.place(start)?,
            None => vec![0.5; size],
        };
        // A cloud thinner than this would only ever see one whole number.
        let thinnest = task.space.iter().map(|(_, param)| param.count().map_or(0.0, |count| 0.3 / count as f64));
        let count = self.size.map_or(4 + (3.0 * ln(size as f64)) as usize, |size| size.max(3) as usize);
        let cloud = Cloud::new(&middle, self.width, count, thinnest.collect());
        let left = task.budget.saturating_sub(u64::from(task.seeds)); // for the middle, at the end
        Ok(Box::new(Clouds {
            cloud, space: task.space.clone(), rng: task.rng.clone(), seeds: task.seeds, new_seeds: self.new_seeds,
            left: if task.start.is_some() { left.saturating_sub(task.seeds.into()) } else { left },
            tried: vec![], turn: 0, over: false,
        }))
    }
}

struct Clouds {
    cloud: Cloud,
    space: Space,
    rng: Rng,
    seeds: u32,
    new_seeds: bool,
    left: u64,
    tried: Vec<DVector<f64>>,
    turn: u32,
    over: bool,
}

impl Hunt for Clouds {
    fn next(&mut self, told: &[Told]) -> Result<Vec<Ask>> {
        if self.over {
            return Ok(vec![]);
        }
        if !self.tried.is_empty() {
            let mut order: Vec<usize> = (0..told.len()).collect();
            order.sort_by(|a, b| told[*a].mark.order(&told[*b].mark));
            self.cloud.learn(&order.iter().map(|i| self.tried[*i].clone()).collect::<Vec<_>>());
        }
        let cost = self.cloud.count as u64 * u64::from(self.seeds);
        if cost > self.left || self.cloud.widest() < 1e-9 {
            // The middle of the cloud is a better guess than the best setting that was tried,
            // which was also the luckiest.
            self.over = true;
            return Ok(vec![Ask { setting: self.space.setting(self.cloud.middle.as_slice()), runs: 0..self.seeds }]);
        }
        self.left -= cost;
        self.tried = (0..self.cloud.count).map(|_| self.cloud.draw(&mut self.rng)).collect();
        let block = if self.new_seeds { self.turn % (500_000 / self.seeds) } else { 0 };
        let runs = block * self.seeds..(block + 1) * self.seeds;
        self.turn += 1;
        Ok(self.tried.iter().map(|place| Ask { setting: self.space.setting(place.as_slice()), runs: runs.clone() }).collect())
    }
}

/// The evolution strategy itself. It knows nothing of settings or seeds, only of places between
/// 0 and 1 and of which ones were better.
struct Cloud {
    count: usize,
    middle: DVector<f64>,
    width: f64,
    shape: DMatrix<f64>,
    axes: DMatrix<f64>, // of the shape, as columns
    lengths: DVector<f64>,
    drift: DVector<f64>, // which way it has gone lately, as the tutorial's p_c
    push: DVector<f64>,  // the same with the shape taken out, as p_σ
    turns: i32,
    thinnest: Vec<f64>,
    weights: Vec<f64>,
    parents: f64, // the tutorial's μ_eff
    c_push: f64,
    damp: f64,
    c_drift: f64,
    c_one: f64,
    c_many: f64,
}

impl Cloud {
    fn new(middle: &[f64], width: f64, count: usize, thinnest: Vec<f64>) -> Self {
        let n = middle.len() as f64;
        let raw: Vec<f64> = (1..=count).map(|i| ln((count as f64 + 1.0) / 2.0) - ln(i as f64)).collect();
        let (good, bad) = raw.split_at(count / 2);
        let effective = |w: &[f64]| w.iter().sum::<f64>().powi(2) / w.iter().map(|w| w * w).sum::<f64>();
        let (parents, others) = (effective(good), effective(bad));
        let c_one = 2.0 / ((n + 1.3).powi(2) + parents);
        let c_many = (2.0 * (0.25 + parents + 1.0 / parents - 2.0) / ((n + 2.0).powi(2) + parents)).min(1.0 - c_one);
        let most_bad = (1.0 + c_one / c_many).min(1.0 + 2.0 * others / (parents + 2.0)).min((1.0 - c_one - c_many) / (n * c_many));
        let above: f64 = raw.iter().filter(|w| **w >= 0.0).sum();
        let below: f64 = -raw.iter().filter(|w| **w < 0.0).sum::<f64>();
        let weights = raw.iter().map(|w| if *w >= 0.0 { w / above } else { w * most_bad / below }).collect();
        let c_push = (parents + 2.0) / (n + parents + 5.0);
        Self {
            count,
            middle: DVector::from_column_slice(middle),
            width,
            shape: DMatrix::identity(middle.len(), middle.len()),
            axes: DMatrix::identity(middle.len(), middle.len()),
            lengths: DVector::from_element(middle.len(), 1.0),
            drift: DVector::zeros(middle.len()),
            push: DVector::zeros(middle.len()),
            turns: 0,
            thinnest,
            weights,
            parents,
            c_push,
            damp: 1.0 + 2.0 * (((parents - 1.0) / (n + 1.0)).sqrt() - 1.0).max(0.0) + c_push,
            c_drift: (4.0 + parents / n) / (n + 4.0 + 2.0 * parents / n),
            c_one,
            c_many,
        }
    }

    /// How far the cloud reaches along its longest axis.
    fn widest(&self) -> f64 { self.width * self.lengths.max() }

    fn draw(&self, rng: &mut Rng) -> DVector<f64> {
        let mut place = self.middle.clone();
        // A few tries to land inside, and then whatever is out goes to the edge.
        for _ in 0..10 {
            let unit = DVector::from_fn(place.len(), |i, _| rng.gaussian(0.0, self.lengths[i]));
            place = &self.middle + &self.axes * unit * self.width;
            for (i, thinnest) in self.thinnest.iter().enumerate() {
                let reach = self.width * self.shape[(i, i)].sqrt();
                if reach < *thinnest {
                    place[i] = self.middle[i] + (place[i] - self.middle[i]) * thinnest / reach;
                }
            }
            if place.iter().all(|u| (0.0..=1.0).contains(u)) {
                break;
            }
        }
        place.map(|u| u.clamp(0.0, 1.0))
    }

    /// From the places tried, best first.
    fn learn(&mut self, sorted: &[DVector<f64>]) {
        let n = self.middle.len() as f64;
        let steps: Vec<_> = sorted.iter().map(|place| (place - &self.middle) / self.width).collect();
        let weigh = |sum: DVector<f64>, (step, weight): (&DVector<f64>, &f64)| sum + step * weight.max(0.0);
        let step = steps.iter().zip(&self.weights).fold(DVector::zeros(self.middle.len()), weigh);
        self.middle += &step * self.width;

        let straight = |v: &DVector<f64>| &self.axes * (self.axes.transpose() * v).component_div(&self.lengths);
        self.push = &self.push * (1.0 - self.c_push) + straight(&step) * (self.c_push * (2.0 - self.c_push) * self.parents).sqrt();
        self.turns += 1;
        // How long a random vector is on average.
        let usual = n.sqrt() * (1.0 - 1.0 / (4.0 * n) + 1.0 / (21.0 * n * n));
        let settled = (1.0 - pow(1.0 - self.c_push, 2.0 * f64::from(self.turns))).sqrt();
        let steady = self.push.norm() / settled < (1.4 + 2.0 / (n + 1.0)) * usual;
        let share = if steady { (self.c_drift * (2.0 - self.c_drift) * self.parents).sqrt() } else { 0.0 };
        self.drift = &self.drift * (1.0 - self.c_drift) + &step * share;

        let lost = if steady { 0.0 } else { self.c_drift * (2.0 - self.c_drift) };
        let keep = 1.0 + self.c_one * lost - self.c_one - self.c_many * self.weights.iter().sum::<f64>();
        let mut shape = &self.shape * keep + &self.drift * self.drift.transpose() * self.c_one;
        for (step, weight) in steps.iter().zip(&self.weights) {
            // A bad step counts by its way and not by its length, so the shape stays sound.
            let fair = if *weight >= 0.0 { 1.0 } else { n / straight(step).norm_squared().max(1e-300) };
            shape += step * step.transpose() * (self.c_many * weight * fair);
        }
        self.width *= exp(self.c_push / self.damp * (self.push.norm() / usual - 1.0));

        self.shape = (&shape + shape.transpose()) * 0.5;
        let SymmetricEigen { eigenvectors, eigenvalues } = SymmetricEigen::new(self.shape.clone());
        self.axes = eigenvectors;
        self.lengths = eigenvalues.map(|value| value.max(1e-20).sqrt());
    }
}
