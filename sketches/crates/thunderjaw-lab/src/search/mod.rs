//! Ways to look for a good setting. Each is a type with its settings, and what it knows of an
//! experiment on its way stands beside it.
mod bayes;
mod cma_es;
mod gaussian_process;
mod grid;
mod halving;
mod pareto;
mod random;

pub use bayes::Bayes;
pub use cma_es::CmaEs;
pub use grid::Grid;
pub use halving::Halving;
pub use pareto::Pareto;
pub use random::Random;

use crate::{Error, Mark, Result, Setting, Space};
use serde::{Deserialize, Serialize};
use std::ops::Range;
use thunderjaw_core::Rng;

pub trait Search {
    fn start(&self, task: &Task<'_>) -> Result<Box<dyn Hunt>>;
}

/// A search on its way through one experiment.
pub trait Hunt {
    /// Takes how the last settings did, in the order they were asked for, and gives the next
    /// ones. The first time it is told about `start`, or about nothing if there is none. An
    /// empty answer ends the search.
    fn next(&mut self, told: &[Told]) -> Result<Vec<Ask>>;
}

/// What there is to look for.
#[derive(Clone, Debug)]
pub struct Task<'a> {
    pub space: &'a Space,
    pub start: Option<&'a Setting>,
    pub seeds: u32,
    /// In runs: one setting on one seed is one run.
    pub budget: u64,
    pub goals: usize,
    /// The search's own randomness. It comes from the experiment's seed.
    pub rng: Rng,
}

/// One setting to try, on these runs. Only a setting that gets all of `0..seeds` can become the
/// best one.
#[derive(Clone, Debug, PartialEq)]
pub struct Ask {
    pub setting: Setting,
    pub runs: Range<u32>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Told {
    pub setting: Setting,
    /// Over the runs that were asked for.
    pub mark: Mark,
}

/// The searches that come with the lab, as an experiment file names them.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
#[non_exhaustive]
pub enum Method {
    Grid(Grid),
    Random(Random),
    CmaEs(CmaEs),
    Halving(Halving),
    Bayes(Bayes),
    Pareto(Pareto),
}

impl Default for Method {
    fn default() -> Self { Self::Random(Random::default()) }
}

impl Search for Method {
    fn start(&self, task: &Task<'_>) -> Result<Box<dyn Hunt>> {
        match self {
            Self::Grid(search) => search.start(task),
            Self::Random(search) => search.start(task),
            Self::CmaEs(search) => search.start(task),
            Self::Halving(search) => search.start(task),
            Self::Bayes(search) => search.start(task),
            Self::Pareto(search) => search.start(task),
        }
    }
}

macro_rules! from {
    ($($name:ident)*) => { $(
        impl From<$name> for Method { fn from(search: $name) -> Self { Self::$name(search) } }
    )* };
}
from!(Grid Random CmaEs Halving Bayes Pareto);

impl Task<'_> {
    /// How many settings the budget has room for, after `start`.
    fn room(&self) -> u64 { (self.budget / u64::from(self.seeds)).saturating_sub(self.start.is_some().into()) }

    fn one_goal(&self, name: &str) -> Result<()> {
        let sorry = || Error::Search(format!("{name} takes one goal. Pareto takes several, and Grid and Random take any number"));
        if self.goals == 1 { Ok(()) } else { Err(sorry()) }
    }
}
