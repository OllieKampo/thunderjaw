use crate::record::FORMAT;
use crate::{Error, Result};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::path::Path;

/// How a network's training went, round by round. Whoever trains writes the record, a line of JSON
/// for each round, and the lab only reads it. A training that is still going can be looked at too.
#[derive(Clone, Debug, PartialEq)]
pub struct Training { pub about: About, pub rounds: Vec<Round> }

/// What was trained, and how. The lab does not know these settings and keeps them as they are.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct About { pub env: serde_json::Value, pub envs: usize, pub settings: serde_json::Value }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Round {
    pub round: u64,
    /// How many steps all environments have taken together, up to the end of this round.
    pub steps: u64,
    /// How many attempts ended in it. The scores are their averages, and there are none without any.
    pub episodes: u64,
    pub scores: BTreeMap<String, f64>,
    /// What each part of the reward gave.
    #[serde(default)]
    pub terms: BTreeMap<String, f64>,
    #[serde(default)]
    pub losses: BTreeMap<String, f64>,
}

/// The first line.
#[derive(Deserialize)]
struct Header { lab: u32, training: About }

impl Training {
    pub fn load(path: impl AsRef<Path>) -> Result<Self> {
        let path = path.as_ref();
        let text = std::fs::read_to_string(path).map_err(|error| Error::File(format!("{}: {error}", path.display())))?;
        let bad = |number: usize, error: &dyn std::fmt::Display| Error::File(format!("{}, line {number}: {error}", path.display()));
        // A last line that is still being written is left out.
        let mut lines = text.split_inclusive('\n').filter(|line| line.ends_with('\n')).enumerate();
        let (_, first) = lines.next().ok_or_else(|| Error::File(format!("{} is not a record", path.display())))?;
        let Header { lab, training } = serde_json::from_str(first).map_err(|error| bad(1, &error))?;
        if lab != FORMAT { return Err(bad(1, &format!("this lab reads format {FORMAT}, and the record has format {lab}"))) }
        let rounds = lines.map(|(i, line)| serde_json::from_str(line).map_err(|error| bad(i + 1, &error))).collect::<Result<_>>()?;
        Ok(Self { about: training, rounds })
    }
}
