//! What has to be true for a run to pass, and how it went.

use crate::{Error, Result, Simulation};
use serde::{Deserialize, Serialize};
use thunderjaw_core::checks::finite;
use thunderjaw_core::{Float, Point3, RobotId, Time, nalgebra};

/// One thing that has to be true for a run to pass: a measure, its limit, and
/// which moment counts. In a file it is an entry of `pass`.
///
/// It has one limit or both. A measure that is right at a limit is within it.
///
/// ```
/// use thunderjaw_core::Point3;
/// use thunderjaw_sim::{Check, Measure};
///
/// let measure = Measure::Distance { robot: "rover".to_owned(), to: Point3::new(3.0, 0.0, 0.0) };
/// let gets_there = Check { at_most: Some(0.05), ..Check::new("gets there", measure) };
/// assert_eq!(gets_there.at_least, None);
/// ```
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", deny_unknown_fields)]
pub struct Check<T: Float = f64> {
    /// What it is called in the verdict. No other one has the same name.
    pub name: String,
    /// What is measured.
    pub measure: Measure<T>,
    /// The highest value that is within the limit.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub at_most: Option<T>,
    /// The lowest value that is within the limit.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub at_least: Option<T>,
    /// Which moment counts.
    #[serde(default)]
    pub when: When,
    /// Where the limit comes from, for whoever reads the file.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub because: Option<String>,
}

/// What a [`Check`] measures after every step.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", rename_all = "snake_case", deny_unknown_fields)]
#[non_exhaustive]
pub enum Measure<T: Float = f64> {
    /// How far a robot truly is from a place, in metres and in a straight
    /// line. Of the robot it is the frame that counts, which for one on
    /// wheels is on the floor.
    Distance {
        /// The robot's name.
        robot: String,
        /// The place, in the world.
        to: Point3<T>,
    },
    /// How often a robot has run into something so far.
    Collisions {
        /// The robot's name.
        robot: String,
    },
    /// A number with this name, which the program gives to
    /// [`Run::note`](crate::Run::note). That can be how far off its estimate
    /// of the pose is.
    Note(String),
}

/// Which moment of a run counts for a [`Check`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum When {
    /// The last one.
    #[default]
    AtEnd,
    /// Every one, so the worst of them decides.
    Always,
    /// Any one, so the best of them decides.
    Once,
}

/// How a run went: one result for each [`Check`], in their order.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", deny_unknown_fields)]
pub struct Verdict<T: Float = f64> {
    /// The results. There are none if the scenario asks for nothing.
    pub results: Vec<CheckResult<T>>,
}

/// How one [`Check`] went.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", deny_unknown_fields)]
pub struct CheckResult<T: Float = f64> {
    /// The name of the check.
    pub name: String,
    /// Whether what decided it is within the limits.
    pub passed: bool,
    /// The one value that decided it. None if nothing was ever measured, and
    /// then it did not pass.
    pub decided_by: Option<Measured<T>>,
}

/// A value that decided a [`Check`].
///
/// If several are equally good or bad, it is the first of them.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(bound = "", deny_unknown_fields)]
pub struct Measured<T: Float = f64> {
    /// The value. One that is not a number is outside every limit.
    pub value: T,
    /// How far it is inside the nearer limit, and below zero outside.
    pub margin: T,
    /// When it was measured.
    pub time: Time,
}

impl<T: Float> Verdict<T> {
    /// Whether all went well. A run that checked nothing did not pass, so that
    /// a test never rests on nothing.
    pub fn passed(&self) -> bool {
        !self.results.is_empty() && self.results.iter().all(|result| result.passed)
    }
}

impl<T: Float> Check<T> {
    /// One for the end of the run, without a limit. It needs at least one.
    pub fn new(name: &str, measure: Measure<T>) -> Self {
        Self {
            name: name.to_owned(),
            measure,
            at_most: None,
            at_least: None,
            when: When::AtEnd,
            because: None,
        }
    }

    /// Refuses a check without a limit, and one that nothing could pass.
    fn validate(&self) -> Result<()> {
        finite("at_most", self.at_most.as_slice())?;
        finite("at_least", self.at_least.as_slice())?;
        if let Measure::Distance { to, .. } = &self.measure {
            finite("to", to.coords.as_slice())?;
        }
        if self.at_most.is_none() && self.at_least.is_none() {
            return Err(Error::NoLimit);
        }
        let asked = self.at_least.unwrap_or(-T::INFINITY);
        let least = match self.measure {
            Measure::Distance { .. } => asked.larger(T::zero()),
            // Half a collision is none.
            Measure::Collisions { .. } => nalgebra::ComplexField::ceil(asked.larger(T::zero())),
            Measure::Note(_) => asked,
        };
        match self.at_most {
            Some(most) if least > most => Err(Error::CannotBeMet {
                least: least.to_f64(),
                most: most.to_f64(),
            }),
            _ => Ok(()),
        }
    }

    fn margin(&self, value: T) -> T {
        if value.to_f64().is_nan() {
            return -T::INFINITY;
        }
        let below = self.at_most.map_or(T::INFINITY, |most| most - value);
        let above = self.at_least.map_or(T::INFINITY, |least| value - least);
        below.smaller(above)
    }
}

/// The checks of a run, and what decides them so far.
pub(crate) struct Judge<T: Float>(Vec<Watched<T>>);

struct Watched<T: Float> {
    check: Check<T>,
    /// The robot that is measured, unless the program gives the number.
    robot: Option<RobotId>,
    /// How often it ran into something.
    collisions: u32,
    decided_by: Option<Measured<T>>,
}

impl<T: Float> Judge<T> {
    /// Looks up every robot, and refuses what makes no sense.
    pub(crate) fn new(checks: &[Check<T>], simulation: &Simulation<T>) -> Result<Self> {
        let watch = |(place, check): (usize, &Check<T>)| {
            check.validate()?;
            if checks[..place].iter().any(|other| other.name == check.name) {
                let name = check.name.clone();
                return Err(Error::NameIsTaken { name });
            }
            let robot = match &check.measure {
                Measure::Distance { robot, .. } | Measure::Collisions { robot } => {
                    Some(simulation.find_robot(robot)?)
                }
                Measure::Note(_) => None,
            };
            Ok(Watched {
                check: check.clone(),
                robot,
                collisions: 0,
                decided_by: None,
            })
        };
        let watched = checks.iter().enumerate().map(|(place, check)| {
            watch((place, check))
                .map_err(|error| error.within(format!("pass condition `{}`", check.name)))
        });
        Ok(Self(watched.collect::<Result<_>>()?))
    }

    /// Measures after a step.
    pub(crate) fn look(&mut self, simulation: &Simulation<T>) {
        let report = simulation.report();
        for watched in &mut self.0 {
            let Some(id) = watched.robot else {
                continue;
            };
            let value = match &watched.check.measure {
                Measure::Distance { to, .. } => {
                    let robot = simulation.robot(id).expect("it was there at the start");
                    (robot.state().pose.translation - to.coords).norm()
                }
                _ => {
                    let met = report.collisions.iter().filter(|met| met.robot == id);
                    watched.collisions += met.count() as u32;
                    T::lit(f64::from(watched.collisions))
                }
            };
            watched.measured(value, report.time);
        }
    }

    /// Takes a number that the program gives.
    pub(crate) fn note(&mut self, name: &str, value: T, now: Time) {
        for watched in &mut self.0 {
            if matches!(&watched.check.measure, Measure::Note(wanted) if wanted == name) {
                watched.measured(value, now);
            }
        }
    }

    pub(crate) fn verdict(&self) -> Verdict<T> {
        let results = self.0.iter().map(|watched| CheckResult {
            name: watched.check.name.clone(),
            passed: (watched.decided_by).is_some_and(|measured| measured.margin >= T::zero()),
            decided_by: watched.decided_by,
        });
        Verdict {
            results: results.collect(),
        }
    }
}

impl<T: Float> Watched<T> {
    fn measured(&mut self, value: T, time: Time) {
        let margin = self.check.margin(value);
        let decides = match (self.check.when, &self.decided_by) {
            (When::AtEnd, _) | (_, None) => true,
            (When::Always, Some(worst)) => margin < worst.margin,
            (When::Once, Some(best)) => margin > best.margin,
        };
        if decides {
            self.decided_by = Some(Measured {
                value,
                margin,
                time,
            });
        }
    }
}
