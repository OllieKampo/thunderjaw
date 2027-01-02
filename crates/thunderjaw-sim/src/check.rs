//! What has to be true for a run to pass, and how it went.

use crate::{Error, Result, Simulation};
use serde::{Deserialize, Serialize};
use std::fmt;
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

/// How a [`Check`] stands while its run still goes on, for somebody who
/// watches.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Standing {
    /// What is still to come decides it.
    Open,
    /// It holds so far, and what is still to come can only spoil it.
    SoFar,
    /// It is met, whatever comes.
    Passed,
    /// It is not met, whatever comes.
    Failed,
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

/// One line for each check, for a person to read.
impl<T: Float> fmt::Display for Verdict<T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let Some((last, others)) = self.results.split_last() else {
            return write!(f, "nothing was checked, so it did not pass");
        };
        others
            .iter()
            .try_for_each(|result| writeln!(f, "{result}"))?;
        write!(f, "{last}")
    }
}

impl<T: Float> CheckResult<T> {
    /// What decided it, in words: `0.0034 at 8.094 s, with 0.0066 to spare`.
    /// This is its line without the name.
    pub fn reason(&self) -> String {
        let Some(Measured {
            value,
            margin,
            time,
        }) = self.decided_by
        else {
            return "never measured".to_owned();
        };
        let seconds = (time - Time::ZERO).as_secs::<f64>();
        let value = format!("{} at {seconds} s", rounded(value.to_f64()));
        match margin.to_f64() {
            // It is not a number, or so large that it has no end.
            margin if !margin.is_finite() => value,
            margin if margin < 0.0 => format!("{value}, which is {} too far", rounded(-margin)),
            margin => format!("{value}, with {} to spare", rounded(margin)),
        }
    }
}

impl<T: Float> fmt::Display for CheckResult<T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let passed = if self.passed { "pass" } else { "FAIL" };
        write!(f, "{passed}  {}: {}", self.name, self.reason())
    }
}

/// A number to three digits that count, which is enough to read.
fn rounded(number: f64) -> String {
    let text = format!("{number:.2e}");
    let digits = text.split_once('e').and_then(|(_, tens)| tens.parse().ok());
    let Some(tens @ -6..) = digits else {
        // It would begin with too many zeros, or it is no number.
        return if number.is_finite() {
            text
        } else {
            format!("{number}")
        };
    };
    let text = format!("{number:.*}", usize::try_from(2 - tens).unwrap_or(0));
    match text.contains('.') {
        true => text.trim_end_matches('0').trim_end_matches('.').to_owned(),
        false => text,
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
            passed: watched.passes(),
            decided_by: watched.decided_by,
        });
        Verdict {
            results: results.collect(),
        }
    }

    /// How each check stands while there is more to come.
    pub(crate) fn standings(&self) -> impl Iterator<Item = Standing> {
        self.0.iter().map(Watched::stands)
    }
}

impl<T: Float> Watched<T> {
    fn passes(&self) -> bool {
        (self.decided_by).is_some_and(|measured| measured.margin >= T::zero())
    }

    fn stands(&self) -> Standing {
        // A count only goes up. So one beyond its limit never comes back, and
        // one that is high enough stays so.
        let is_count = matches!(self.check.measure, Measure::Collisions { .. });
        let count = T::lit(f64::from(self.collisions));
        let is_beyond = is_count && self.check.at_most.is_some_and(|most| count > most);
        let is_safe = is_count && self.check.at_most.is_none();
        match (self.check.when, self.passes()) {
            _ if self.decided_by.is_none() => Standing::Open,
            (When::Once, true) => Standing::Passed,
            (When::Always, false) => Standing::Failed,
            (When::AtEnd | When::Once, false) if is_beyond => Standing::Failed,
            (When::AtEnd | When::Always, true) if is_safe => Standing::Passed,
            (When::Always, true) => Standing::SoFar,
            (When::AtEnd, true) if is_count => Standing::SoFar,
            (When::AtEnd, _) | (When::Once, false) => Standing::Open,
        }
    }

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

#[cfg(test)]
mod tests {
    use super::{Check, CheckResult, Measure, Measured, Standing, Verdict, Watched, When, rounded};
    use thunderjaw_core::Time;

    #[test]
    fn a_number_is_written_short() {
        for (number, text) in [
            (0.0, "0"),
            (2.0, "2"),
            (0.012_345, "0.0123"),
            (0.009_999, "0.01"),
            (-1.999, "-2"),
            (12.05, "12.1"),
            (100.0, "100"),
            (1_234_567.8, "1234568"),
            (1.25e-6, "0.00000125"),
            (1.25e-7, "1.25e-7"),
            (f64::NAN, "NaN"),
            (-f64::INFINITY, "-inf"),
        ] {
            assert_eq!(rounded(number), text);
        }
    }

    #[test]
    fn a_verdict_is_written_line_by_line() {
        let result = |name: &str, passed, decided_by: Option<(f64, f64)>| CheckResult {
            name: name.to_owned(),
            passed,
            decided_by: decided_by.map(|(value, margin)| Measured {
                value,
                margin,
                time: Time::from_nanos(8_094_000_000),
            }),
        };
        let results = vec![
            result("gets there", true, Some((0.0034, 0.0066))),
            result("touches nothing", false, Some((2.0, -2.0))),
            result("keeps away", true, Some((0.5, 0.0))),
            result("is right", false, Some((f64::NAN, -f64::INFINITY))),
            result("is heard", false, None),
        ];
        let wanted = "\
pass  gets there: 0.0034 at 8.094 s, with 0.0066 to spare
FAIL  touches nothing: 2 at 8.094 s, which is 2 too far
pass  keeps away: 0.5 at 8.094 s, with 0 to spare
FAIL  is right: NaN at 8.094 s
FAIL  is heard: never measured";
        assert_eq!(Verdict { results }.to_string(), wanted);
        let results = Vec::new();
        let wanted = "nothing was checked, so it did not pass";
        assert_eq!(Verdict::<f64> { results }.to_string(), wanted);
    }

    /// Every way that up to `steps` more values can go on after `last`. A
    /// count only goes up.
    fn futures(last: f64, is_count: bool, steps: usize) -> Vec<Vec<f64>> {
        if steps == 0 {
            return vec![vec![]];
        }
        let next = (0..5)
            .map(f64::from)
            .filter(|next| !is_count || *next >= last);
        let all = next.flat_map(|next| {
            let rest = futures(next, is_count, steps - 1).into_iter();
            rest.map(move |rest| [vec![next], rest].concat())
        });
        all.collect()
    }

    /// By what the words mean: with everything tried that can still come.
    #[test]
    fn a_standing_is_decided_when_nothing_to_come_changes_it() {
        let after = |check: &Check, values: &[f64]| {
            let mut watched = Watched {
                check: check.clone(),
                robot: None,
                collisions: 0,
                decided_by: None,
            };
            for value in values {
                watched.collisions = *value as u32;
                watched.measured(*value, Time::ZERO);
            }
            watched
        };
        let limits = [None, Some(1.0), Some(2.0), Some(3.0)];
        let limits = limits
            .iter()
            .flat_map(|least| limits.map(|most| (*least, most)));
        let limits: Vec<_> = limits
            .filter(|(least, most)| (*least, *most) != (None, None))
            .filter(|(least, most)| most.is_none_or(|most| least.is_none_or(|least| least <= most)))
            .collect();
        let robot = || "rover".to_owned();
        let mut seen = Vec::new();
        for measure in [
            Measure::Collisions { robot: robot() },
            Measure::Note(robot()),
        ] {
            let is_count = matches!(measure, Measure::Collisions { .. });
            for (when, (at_least, at_most)) in [When::AtEnd, When::Always, When::Once]
                .iter()
                .flat_map(|when| limits.iter().map(move |limits| (*when, *limits)))
            {
                let check = Check {
                    at_least,
                    at_most,
                    when,
                    ..Check::new("it", measure.clone())
                };
                assert_eq!(after(&check, &[]).stands(), Standing::Open);
                for values in [1, 2]
                    .iter()
                    .flat_map(|steps| futures(0.0, is_count, *steps))
                {
                    let last = values[values.len() - 1];
                    let ends = futures(last, is_count, 2);
                    let ends = ends.iter().map(|more| {
                        let all = [&values[..], more].concat();
                        after(&check, &all).passes()
                    });
                    let ends: Vec<_> = ends.collect();
                    let now = after(&check, &values);
                    let wanted = match (ends.contains(&true), ends.contains(&false)) {
                        (true, false) => vec![Standing::Passed],
                        (false, _) => vec![Standing::Failed],
                        (true, true) if now.passes() => vec![Standing::SoFar, Standing::Open],
                        (true, true) => vec![Standing::Open],
                    };
                    let stands = now.stands();
                    assert!(
                        wanted.contains(&stands),
                        "{stands:?}: {check:?}, {values:?}"
                    );
                    // A number can come back within its limits, and then only
                    // the last one counts.
                    if stands == Standing::Open && now.passes() {
                        assert!(!is_count && when == When::AtEnd);
                    }
                    seen.push(stands);
                }
            }
        }
        for stands in [
            Standing::Open,
            Standing::SoFar,
            Standing::Passed,
            Standing::Failed,
        ] {
            assert!(seen.contains(&stands));
        }
    }
}
