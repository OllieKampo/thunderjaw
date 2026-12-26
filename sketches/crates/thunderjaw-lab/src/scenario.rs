use crate::{Error, Objective, Problem, Result, Scores, Setting, Value};
use std::path::Path;
use thunderjaw_sim::{Error as SimError, Run, Scenario, Verdict};

/// A scenario as an objective. The run's seed goes into the scenario and its world, and every
/// check becomes a score under its own name, with `failures` for how many did not pass.
///
/// A parameter called `scenario.robots.rover.sensors.lidar.hz` is a place in the scenario's
/// file. All others are for the program that drives the robots.
pub struct InScenario<P = fn(&Setting, &mut Run) -> Result<(), Problem>> {
    file: toml::Table,
    program: P,
}

impl InScenario {
    /// Nobody but the script at the controls.
    pub fn new(scenario: &Scenario) -> Result<Self> {
        let file = toml::Table::try_from(scenario).map_err(|error| Error::File(error.to_string()))?;
        Ok(Self { file, program: |_, run| Ok(run.finish().map(drop)?) })
    }
    pub fn load(path: impl AsRef<Path>) -> Result<Self> {
        Self::new(&Scenario::load(path).map_err(|error| Error::File(error.to_string()))?)
    }
}

impl<P: Fn(&Setting, &mut Run) -> Result<(), Problem> + Sync> InScenario<P> {
    /// With a program of your own, which steps the run to its end.
    pub fn driven_by<Q>(self, program: Q) -> InScenario<Q>
    where
        Q: Fn(&Setting, &mut Run) -> Result<(), Problem> + Sync,
    {
        InScenario { file: self.file, program }
    }

    /// The scenario as one run has it, to look at in the app.
    pub fn scenario(&self, setting: &Setting, seed: u64) -> Result<Scenario> {
        let mut file = toml::Value::Table(self.file.clone());
        for (name, value) in setting.iter() {
            if let Some(place) = name.strip_prefix("scenario.") {
                put(&mut file, place, value)?;
            }
        }
        let mut scenario: Scenario = file.try_into().map_err(|error: toml::de::Error| Error::Setting(error.to_string().trim().replace("\n", " ")))?;
        scenario.seed = seed;
        if let Some(world) = &mut scenario.world.generate {
            // Not every seed has a way through. The next one that has is the same for every setting.
            world.seed = seed;
            while matches!(world.build(), Err(SimError::NoWayThrough { .. })) && world.seed < seed + 100_000_000_000 {
                world.seed += 1_000_000_000;
            }
        }
        Ok(scenario)
    }
}

impl<P: Fn(&Setting, &mut Run) -> Result<(), Problem> + Sync> Objective for InScenario<P> {
    fn run(&self, setting: &Setting, seed: u64) -> Result<Scores, Problem> {
        let mut run = Run::new(self.scenario(setting, seed)?)?;
        (self.program)(setting, &mut run)?;
        Ok(run.verdict()?.into())
    }
}

/// Every check that was measured, under its own name, and `failures` for how many did not pass.
impl From<Verdict> for Scores {
    fn from(verdict: Verdict) -> Self {
        let failures = verdict.results.iter().filter(|check| !check.passed).count();
        let measured = verdict.results.into_iter().filter_map(|check| Some((check.name, check.value?)));
        measured.fold(Self::default(), |scores, (name, value)| scores.with(name, value)).with("failures", failures as f64)
    }
}

/// Sets one place in a file. A list is entered by the name of a thing in it, or by its number.
fn put(file: &mut toml::Value, place: &str, value: &Value) -> Result<()> {
    let mut at = file;
    for step in place.split('.') {
        let lost = || Error::Setting(format!("the scenario has no {step} in {place}"));
        at = match at {
            toml::Value::Table(table) => table.entry(step).or_insert_with(|| toml::Table::new().into()),
            toml::Value::Array(list) => {
                let named = |item: &toml::Value| item.get("name").and_then(|name| name.as_str()) == Some(step);
                let index = list.iter().position(named).or_else(|| step.parse().ok()).ok_or_else(lost)?;
                list.get_mut(index).ok_or_else(lost)?
            }
            _ => return Err(lost()),
        };
    }
    *at = match value {
        Value::Flag(value) => (*value).into(),
        Value::Whole(value) => (*value).into(),
        Value::Real(value) => (*value).into(),
        Value::Word(value) => value.clone().into(),
    };
    Ok(())
}
