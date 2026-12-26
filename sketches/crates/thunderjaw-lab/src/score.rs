use crate::{Error, Result};
use serde::{Deserialize, Serialize};
use std::cmp::Ordering;
use std::collections::BTreeMap;

/// What one run came to: numbers by name. A run that did not work out says why, and it counts as
/// worse than any run that did.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Scores {
    pub scores: BTreeMap<String, f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub failed: Option<String>,
}

impl Scores {
    pub fn failed(why: impl Into<String>) -> Self { Self { failed: Some(why.into()), ..Self::default() } }

    pub fn with(mut self, name: impl Into<String>, value: f64) -> Self {
        self.scores.insert(name.into(), value);
        self
    }

    /// No record can hold a score that is not a number, and no search can rank it.
    pub(crate) fn checked(mut self) -> Self {
        if let Some((name, value)) = self.scores.iter().find(|(_, value)| !value.is_finite()) {
            self.failed.get_or_insert(format!("{name} is {value}"));
        }
        self.scores.retain(|_, value| value.is_finite());
        self
    }
}

/// For an objective with a single number to give. It is called "score".
impl From<f64> for Scores {
    fn from(value: f64) -> Self { Self::default().with("score", value) }
}
impl<const N: usize> From<[(&str, f64); N]> for Scores {
    fn from(scores: [(&str, f64); N]) -> Self {
        Self { scores: scores.map(|(name, value)| (name.into(), value)).into(), failed: None }
    }
}

/// What to make small, or large.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Goal {
    pub score: String,
    #[serde(default)]
    pub want: Want,
    #[serde(default)]
    pub over: Over,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Want {
    #[default]
    Least,
    Most,
}

/// How the scores of many runs become one number.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Over {
    #[default]
    Mean,
    Worst,
    /// What this share of the runs keeps to: `Share(0.9)` lets one run in ten be worse.
    Share(f64),
}

/// What has to hold before the goal counts at all. For every run, unless `over` says otherwise.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Limit {
    pub score: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub at_most: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub at_least: Option<f64>,
    #[serde(default = "worst")]
    pub over: Over,
}
fn worst() -> Over { Over::Worst }

impl Goal {
    pub fn least(score: &str) -> Self { Self { score: score.into(), want: Want::Least, over: Over::Mean } }
    pub fn most(score: &str) -> Self { Self { want: Want::Most, ..Self::least(score) } }
    pub fn over(self, over: Over) -> Self { Self { over, ..self } }

    /// The score with its sign turned where more is better, so that lower is always better.
    pub(crate) fn value(&self, scores: &Scores) -> Option<f64> {
        scores.scores.get(&self.score).map(|value| if self.want == Want::Least { *value } else { -value })
    }
}

impl Limit {
    pub fn at_most(score: &str, limit: f64) -> Self {
        Self { score: score.into(), at_most: Some(limit), at_least: None, over: Over::Worst }
    }
    pub fn at_least(score: &str, limit: f64) -> Self {
        Self { score: score.into(), at_most: None, at_least: Some(limit), over: Over::Worst }
    }

    /// How far past the limit a run is, and zero or less if it is not.
    pub(crate) fn excess(&self, scores: &Scores) -> Option<f64> {
        let value = scores.scores.get(&self.score)?;
        let above = self.at_most.map_or(f64::NEG_INFINITY, |most| value - most);
        let below = self.at_least.map_or(f64::NEG_INFINITY, |least| least - value);
        Some(above.max(below))
    }
}

impl Over {
    /// Of numbers where lower is better.
    pub fn of(self, values: &[f64]) -> f64 {
        if values.is_empty() {
            return f64::INFINITY;
        }
        let kept_to = |share: f64| {
            let mut sorted = values.to_vec();
            sorted.sort_by(f64::total_cmp);
            let index = (share * sorted.len() as f64).ceil() as usize;
            sorted[index.clamp(1, sorted.len()) - 1]
        };
        match self {
            Self::Mean => values.iter().sum::<f64>() / values.len() as f64,
            Self::Worst => kept_to(1.0),
            Self::Share(share) => kept_to(share),
        }
    }
}

/// How good a setting is. Runs that failed come first, then the limits in the order they were
/// given, and only settings that are equal in all of those are told apart by the goals.
#[derive(Clone, Debug, PartialEq)]
pub struct Mark {
    /// The share of runs that failed, and then how far past each limit it is, or zero.
    pub broken: Vec<f64>,
    /// One number for each goal. Lower is better, also where the goal was to have most.
    pub goals: Vec<f64>,
}

impl Mark {
    pub(crate) fn of(goals: &[Goal], limits: &[Limit], runs: &[&Scores]) -> Result<Self> {
        let sound: Vec<&Scores> = runs.iter().copied().filter(|run| run.failed.is_none()).collect();
        let every = |name: &str, number: &dyn Fn(&Scores) -> Option<f64>| {
            let numbers = sound.iter().map(|run| number(run)).collect::<Option<Vec<_>>>();
            numbers.ok_or_else(|| Error::NoSuchScore(name.into()))
        };
        let failed = (runs.len() - sound.len()) as f64 / runs.len().max(1) as f64;
        let mut broken = vec![failed];
        for limit in limits {
            let excess = every(&limit.score, &|run| limit.excess(run))?;
            broken.push(if sound.is_empty() { 0.0 } else { limit.over.of(&excess).max(0.0) });
        }
        let goals = goals.iter().map(|goal| Ok(goal.over.of(&every(&goal.score, &|run| goal.value(run))?)));
        Ok(Self { broken, goals: goals.collect::<Result<_>>()? })
    }

    /// From best to worst. Goals after the first only settle a tie.
    pub fn order(&self, other: &Self) -> Ordering {
        let all = |mark: &Self| mark.broken.iter().chain(&mark.goals).copied().collect::<Vec<_>>();
        all(self).iter().zip(&all(other)).map(|(a, b)| a.total_cmp(b)).find(|o| o.is_ne()).unwrap_or(Ordering::Equal)
    }

    /// At least as good in every goal, and better in one.
    pub fn beats(&self, other: &Self) -> bool {
        let broken = self.broken.iter().zip(&other.broken).map(|(a, b)| a.total_cmp(b)).find(|o| o.is_ne());
        match broken {
            Some(order) => order.is_lt(),
            None => {
                let mut pairs = self.goals.iter().zip(&other.goals);
                pairs.clone().all(|(a, b)| a <= b) && pairs.any(|(a, b)| a < b)
            }
        }
    }
}
