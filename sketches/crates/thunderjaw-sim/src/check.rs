use crate::{Gait, GaitWatch, Result, Simulation};
use serde::{Deserialize, Serialize};
use std::fmt;
use thunderjaw_core::{Float, Point3, RobotId, Time};

/// One thing that has to be true for a run to pass: a measure, a limit, and when it counts.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", deny_unknown_fields)]
pub struct Check<T: Float = f64> {
    pub name: String,
    pub measure: Measure<T>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub at_most: Option<T>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub at_least: Option<T>,
    #[serde(default)]
    pub when: When,
    /// Where the limit comes from: a requirement, or a baseline and its margin.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub because: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", rename_all = "snake_case", deny_unknown_fields)]
#[non_exhaustive]
pub enum Measure<T: Float = f64> {
    /// Metres from a robot to a place, in a straight line.
    Distance { robot: String, to: Point3<T> },
    /// How often a robot has run into something so far.
    Collisions { robot: String },
    /// How far the speed over a stride is from the one asked for, in m/s. See `GaitReport`.
    SpeedError { robot: String },
    /// 1 once the robot has fallen, and 0 before.
    Fallen { robot: String },
    /// The share of the time that the busiest motor is at one of its limits.
    AtLimit { robot: String },
    /// A number the program gives with `Run::note`, such as how far off an estimate is.
    Note(String),
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum When {
    #[default]
    AtEnd,
    /// From start to end, so the worst moment decides.
    Always,
    /// At some moment, so the best one decides.
    Once,
}

/// How one check went. The value is the one that decided it.
#[derive(Clone, Debug, PartialEq)]
pub struct CheckResult<T: Float = f64> {
    pub name: String,
    pub passed: bool,
    pub value: Option<T>, // `None` if it was never measured, which is a failure
    pub margin: Option<T>, // to the limit, negative past it
    pub time: Time,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Verdict<T: Float = f64> {
    pub results: Vec<CheckResult<T>>,
}

impl<T: Float> Verdict<T> {
    pub fn passed(&self) -> bool { self.results.iter().all(|result| result.passed) }
}

impl<T: Float> fmt::Display for Verdict<T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for CheckResult { name, passed, value, time, .. } in &self.results {
            let word = if *passed { "pass" } else { "FAIL" };
            match value {
                Some(value) => {
                    let secs = (*time - Time::ZERO).as_secs::<f64>();
                    writeln!(f, "{word}  {name}: {:.4} at {secs:.3} s", value.to_f64())?;
                }
                None => writeln!(f, "{word}  {name}: never measured")?,
            }
        }
        Ok(())
    }
}

impl<T: Float> Check<T> {
    /// How far inside the limits a value is. Zero is just inside.
    fn margin(&self, value: T) -> T {
        let below = self.at_most.map_or(T::INFINITY, |most| most - value);
        let above = self.at_least.map_or(T::INFINITY, |least| value - least);
        below.min(above)
    }
}

/// Watches a run and keeps, for each check, the one value that decides it.
pub(crate) struct Judge<T: Float> {
    checks: Vec<Watched<T>>,
}

struct Watched<T: Float> {
    check: Check<T>,
    robot: Option<RobotId>,
    gait: Option<GaitWatch<T>>,
    bumps: usize,
    decides: Option<(T, T, Time)>, // the value, its margin, and when
}

impl<T: Float> Watched<T> {
    fn see(&mut self, value: T, now: Time) {
        let margin = self.check.margin(value);
        let better = match (self.check.when, self.decides) {
            (_, None) | (When::AtEnd, _) => true,
            (When::Always, Some((_, worst, _))) => margin < worst,
            (When::Once, Some((_, best, _))) => margin > best,
        };
        if better {
            self.decides = Some((value, margin, now));
        }
    }
}

impl<T: Float> Judge<T> {
    /// Finds every robot by name now, so that a misspelt one is refused before the first step.
    pub fn new(checks: &[Check<T>], simulation: &Simulation<T>) -> Result<Self> {
        let watch = |check: &Check<T>| {
            let robot = match &check.measure {
                Measure::Distance { robot, .. } | Measure::Collisions { robot } | Measure::SpeedError { robot } | Measure::Fallen { robot } | Measure::AtLimit { robot } => {
                    Some(simulation.find_robot(robot)?)
                }
                Measure::Note(_) => None,
            };
            let walks = matches!(check.measure, Measure::SpeedError { .. } | Measure::Fallen { .. } | Measure::AtLimit { .. });
            let gait = robot.filter(|_| walks).map(|robot| Gait::default().watch(robot));
            Ok(Watched { check: check.clone(), robot, gait, bumps: 0, decides: None })
        };
        Ok(Self { checks: checks.iter().map(watch).collect::<Result<_>>()? })
    }

    /// Called after every step.
    pub fn look(&mut self, simulation: &Simulation<T>) {
        let report = simulation.report();
        for watched in &mut self.checks {
            if let Some(gait) = &mut watched.gait {
                gait.look(simulation);
                let value = match watched.check.measure {
                    Measure::SpeedError { .. } => gait.speed_error(),
                    Measure::Fallen { .. } => Some(if gait.has_fallen() { T::one() } else { T::zero() }),
                    _ => gait.busiest(),
                };
                if let Some(value) = value { watched.see(value, report.time) }
                continue;
            }
            let value = match (&watched.check.measure, watched.robot) {
                (Measure::Distance { to, .. }, Some(robot)) => {
                    let robot = simulation.robot(robot).expect("found by name");
                    (robot.state().pose.translation - to.coords).norm()
                }
                (Measure::Collisions { .. }, Some(robot)) => {
                    watched.bumps += report.collisions.iter().filter(|c| c.robot == robot).count();
                    T::lit(watched.bumps as f64)
                }
                _ => continue,
            };
            watched.see(value, report.time);
        }
    }

    pub fn note(&mut self, name: &str, value: T, now: Time) {
        let named = |w: &&mut Watched<T>| matches!(&w.check.measure, Measure::Note(note) if note == name);
        self.checks.iter_mut().filter(named).for_each(|watched| watched.see(value, now));
    }

    pub fn verdict(&self) -> Verdict<T> {
        let result = |Watched { check, decides, .. }: &Watched<T>| CheckResult {
            name: check.name.clone(),
            passed: decides.is_some_and(|(_, margin, _)| margin >= T::zero()),
            value: decides.map(|(value, ..)| value),
            margin: decides.map(|(_, margin, _)| margin),
            time: decides.map_or(Time::ZERO, |(.., time)| time),
        };
        Verdict { results: self.checks.iter().map(result).collect() }
    }
}
