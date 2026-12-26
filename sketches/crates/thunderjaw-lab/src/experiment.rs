use crate::search::Method;
use crate::{Error, Goal, Limit, Mark, Result, Scores, Setting, Space};
use serde::{Deserialize, Serialize};
use std::ops::Range;
use std::path::Path;

/// Everything that decides how a tuning goes, as plain data. The same experiment on the same
/// objective gives the same results, on any machine and with any number of threads.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Experiment {
    pub name: String,
    /// What is being tuned, such as a commit. A record is only added to by the same version.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub version: String,
    /// Another one gives other random settings, and other seeds to the runs.
    #[serde(default)]
    pub seed: u64,
    /// How many seeds each setting is tried on. They are the same ones for every setting, so
    /// that no setting gets the easy runs.
    pub seeds: u32,
    /// How many runs the search may use, all together.
    pub budget: u64,
    /// How many new seeds the best setting is checked on at the end, against `start`.
    #[serde(default)]
    pub fresh: u32,
    /// One goal, or a few that pull against each other.
    pub goals: Vec<Goal>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub limits: Vec<Limit>,
    pub space: Space,
    /// What is used today. It is tried first, and is what the best one has to beat.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub start: Option<Setting>,
    #[serde(default)]
    pub search: Method,
}

impl Experiment {
    pub fn new(name: &str, space: Space, goal: Goal) -> Self {
        Self {
            name: name.into(),
            version: String::new(),
            seed: 0,
            seeds: 20,
            budget: 2_000,
            fresh: 50,
            goals: vec![goal],
            limits: vec![],
            space,
            start: None,
            search: Method::default(),
        }
    }

    pub fn load(path: impl AsRef<Path>) -> Result<Self> {
        let path = path.as_ref();
        let unread = |error: &dyn std::fmt::Display| Error::File(format!("{}: {error}", path.display()));
        let text = std::fs::read_to_string(path).map_err(|error| unread(&error))?;
        toml::from_str(&text).map_err(|error| unread(&error))
    }
    pub fn save(&self, path: impl AsRef<Path>) -> Result<()> {
        let unwritten = |error: &dyn std::fmt::Display| Error::File(format!("{}: {error}", path.as_ref().display()));
        let text = toml::to_string(self).map_err(|error| unwritten(&error))?;
        std::fs::write(&path, text).map_err(|error| unwritten(&error))
    }

    /// The seed a run gets. Short enough to type: run 12 of experiment 3 has seed 3000012.
    pub fn seed_of(&self, run: u32) -> u64 { self.seed * 1_000_000 + u64::from(run) }

    /// The runs kept for the check at the end. No search ever sees one.
    pub fn fresh_runs(&self) -> Range<u32> { 500_000..500_000 + self.fresh }

    pub(crate) fn mark(&self, runs: &[&Scores]) -> Result<Mark> { Mark::of(&self.goals, &self.limits, runs) }

    pub(crate) fn check(&self) -> Result<()> {
        self.space.check()?;
        if let Some(start) = &self.start {
            self.space.place(start)?;
        }
        if self.goals.is_empty() || self.seeds == 0 {
            return Err(Error::Search("an experiment needs a goal and at least one seed".into()));
        }
        if self.seeds > 500_000 || self.fresh > 500_000 || self.seed > 1_000_000_000 {
            return Err(Error::Search("the seed is at most a billion, and there are at most 500000 runs of a setting".into()));
        }
        Ok(())
    }
}
