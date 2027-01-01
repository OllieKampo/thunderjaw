//! Running a log again, and comparing two.

use super::{Entry, Replay};
use crate::fingerprint::bits;
use crate::record::format::heard;
use crate::{Error, Header, Result, Run, Verdict, World};
use serde::Serialize;
use std::fmt;
use std::io::{Read, Seek};
use thunderjaw_core::{Duration, Float, FrameTree, Time};

/// How two runs compare, down to the last bit of every number.
///
/// It can be printed, as a sentence for a person.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub struct Comparison {
    /// Where they first part. None if they never do, as far as the logs go.
    pub difference: Option<Difference>,
    /// The time up to which they are the same.
    pub until: Time,
    /// Whether the end of a log is missing. Nobody knows then whether the runs
    /// stay the same.
    pub was_cut_off: bool,
    /// The sensors whose readings were not compared, because the scenario does
    /// not have them: a program put them in.
    pub left_out: Vec<String>,
}

/// The first place where two runs part.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub struct Difference {
    /// The time at the end of the step, or zero if it is there from the start.
    pub time: Time,
    /// What is different.
    pub what: What,
}

/// What can be different between two runs.
///
/// If a step differs in more than one of them, the first in this order is
/// told. It is the one that the others can follow from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum What {
    /// How long a step is.
    Step,
    /// The solids, or the heights that a question in 2D looks at.
    World,
    /// The names of the robots, or where they start.
    Robots,
    /// The names of the sensors, or where they sit.
    Sensors,
    /// One run has this step, and the other one ended before it.
    Length,
    /// What the robots were told.
    Orders,
    /// Whether the faults of the sensors were on.
    Faults,
    /// Where the robots are, or how they move.
    Motion,
    /// What the robots ran into.
    Collisions,
    /// What the sensors read.
    Readings,
    /// The numbers that the program noted.
    Notes,
    /// What was measured for a check, or which checks there are.
    Verdict,
}

impl Comparison {
    /// Whether the two are the same run from the first step to the last. They
    /// never are if a log was cut off. Look at [`left_out`](Self::left_out)
    /// for what was not compared.
    pub fn is_same(&self) -> bool {
        self.difference.is_none() && !self.was_cut_off
    }

    fn part(mut self, time: Time, what: What) -> Self {
        self.difference = Some(Difference { time, what });
        self
    }
}

impl fmt::Display for Comparison {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let seconds = |time: Time| (time - Time::ZERO).as_secs::<f64>();
        let until = seconds(self.until);
        match self.difference {
            Some(Difference { time, what }) => {
                write!(f, "the runs part at {} s: {what}", seconds(time))?;
            }
            None if self.was_cut_off => write!(
                f,
                "the runs are the same up to {until} s, where a log was cut off"
            )?,
            None => write!(f, "the runs are the same, up to their end at {until} s")?,
        }
        match &self.left_out[..] {
            [] => Ok(()),
            names => write!(f, "; not compared: `{}`", names.join("`, `")),
        }
    }
}

impl fmt::Display for What {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Step => "their steps are not of one length",
            Self::World => "their worlds are not the same",
            Self::Robots => "the robots are others, or start elsewhere",
            Self::Sensors => "the sensors are others, or sit elsewhere",
            Self::Length => "one of them has ended",
            Self::Orders => "the robots are told something else",
            Self::Faults => "the faults of the sensors are on in only one",
            Self::Motion => "the robots move in another way",
            Self::Collisions => "the robots run into something else",
            Self::Readings => "the sensors read something else",
            Self::Notes => "the program noted something else",
            Self::Verdict => "the checks measured something else",
        })
    }
}

impl<R: Read + Seek, T: Float> Replay<R, T> {
    /// Runs the scenario again, with the orders and the faults that the log
    /// has, and compares every step. So it shows whether this build on this
    /// computer repeats the run.
    ///
    /// A sensor that a program put in is not in the scenario, so its readings
    /// are [left out](Comparison::left_out). If the log did not keep the
    /// readings, those of the other sensors cannot be told from them, and all
    /// are left out.
    ///
    /// Refused are a log without a scenario, and one with a robot that a
    /// program put in. Afterwards the log stands behind the last step that was
    /// compared.
    pub fn rerun(&mut self) -> Result<Comparison> {
        let scenario = self.header.scenario.clone().ok_or(Error::NoScenario)?;
        let mut run = Run::new(scenario)?;
        let simulation = run.simulation();
        for name in &self.header.robots {
            let found = simulation.find_robot(name);
            found.map_err(|error| error.within("the log's scenario".to_owned()))?;
        }
        self.seek(Time::ZERO)?;
        let count = simulation.sensors().len();
        let own = self.header.sensors.get(count..).unwrap_or_default();
        let mut found = Comparison {
            difference: None,
            until: Time::ZERO,
            was_cut_off: self.was_cut_off,
            left_out: match own.is_empty() || self.header.keep.readings {
                true => own.to_vec(),
                false => self.header.sensors.clone(),
            },
        };
        let hears = found.left_out.len() < self.header.sensors.len();
        let robots: Vec<_> = simulation.robots().map(|(_, name)| name).collect();
        let sensors: Vec<_> = simulation.sensors().map(|(_, name)| name).collect();
        let step = simulation.clock().step();
        let (world, frames) = (simulation.world(), simulation.frames());
        if let Some(what) = self.parts_at_start(step, world, &robots, &sensors, frames) {
            return Ok(found.part(Time::ZERO, what));
        }

        // Only a whole run has to follow the script, and to its end.
        let verdict = self.verdict.clone();
        for (name, value) in &self.first_notes {
            run.note(name, *value);
        }
        while let Some(then) = self.step()? {
            let time = then.report.time;
            if verdict.is_some() && run.is_over() {
                return Ok(found.part(time, What::Length));
            }
            let has_script = run.repeat(&then.report)?;
            let now = run.simulation();
            let readings = &now.report().readings;
            let what = if verdict.is_some() && !has_script {
                Some(What::Orders)
            } else if now.fingerprint() != then.fingerprint {
                Some(What::Motion)
            } else if !is_same(&now.report().collisions, &then.report.collisions) {
                Some(What::Collisions)
            } else if hears && heard(readings.iter()) != Self::heard(&then, count) {
                Some(What::Readings)
            } else {
                None
            };
            if let Some(what) = what {
                return Ok(found.part(time, what));
            }
            for (name, value) in &then.notes {
                run.note(name, *value);
            }
            found.until = time;
        }
        match verdict {
            Some(_) if !run.is_over() => {
                let next = found.until + self.header.step;
                Ok(found.part(next, What::Length))
            }
            Some(verdict) if !is_same_verdict(&verdict, &run.verdict()) => {
                let last = found.until;
                Ok(found.part(last, What::Verdict))
            }
            _ => Ok(found),
        }
    }

    /// Compares every step with that of another log, which may be from another
    /// version or another kind of computer.
    ///
    /// The headers are left out, for they say where a log is from. So two runs
    /// with another seed are the same if nothing in them is random. If a log
    /// did not keep the readings, it still has a number for each step that
    /// tells whether they are the same.
    ///
    /// Afterwards both logs stand behind the last step that was compared.
    pub fn compare<S: Read + Seek>(&mut self, other: &mut Replay<S, T>) -> Result<Comparison> {
        let of_the_other = |error: Error| error.within("the other log".to_owned());
        self.seek(Time::ZERO)?;
        other.seek(Time::ZERO).map_err(of_the_other)?;
        let mut found = Comparison {
            difference: None,
            until: Time::ZERO,
            was_cut_off: self.was_cut_off || other.was_cut_off,
            left_out: Vec::new(),
        };
        let Header {
            step,
            robots,
            sensors,
            ..
        } = &other.header;
        let count = sensors.len();
        let what = self.parts_at_start(*step, &other.world, robots, sensors, &other.frames);
        let what = what
            .or_else(|| (self.header.sensors.len() > count).then_some(What::Sensors))
            .or_else(|| {
                (!are_same_notes(&self.first_notes, &other.first_notes)).then_some(What::Notes)
            });
        if let Some(what) = what {
            return Ok(found.part(Time::ZERO, what));
        }
        loop {
            let (one, two) = match (self.step()?, other.step().map_err(of_the_other)?) {
                (Some(one), Some(two)) => (one, two),
                (None, None) => break,
                (Some(next), None) if !other.was_cut_off => {
                    return Ok(found.part(next.report.time, What::Length));
                }
                (None, Some(next)) if !self.was_cut_off => {
                    return Ok(found.part(next.report.time, What::Length));
                }
                _ => return Ok(found),
            };
            let what = if !is_same(&one.report.orders, &two.report.orders) {
                Some(What::Orders)
            } else if one.report.faults_on != two.report.faults_on {
                Some(What::Faults)
            } else if one.fingerprint != two.fingerprint {
                Some(What::Motion)
            } else if !is_same(&one.report.collisions, &two.report.collisions) {
                Some(What::Collisions)
            } else if Self::heard(&one, count) != Replay::<S, T>::heard(&two, count) {
                Some(What::Readings)
            } else if !are_same_notes(&one.notes, &two.notes) {
                Some(What::Notes)
            } else {
                None
            };
            if let Some(what) = what {
                return Ok(found.part(one.report.time, what));
            }
            found.until = one.report.time;
        }
        // A run that was stopped, or stepped by hand, has nothing to compare.
        match (&self.verdict, &other.verdict) {
            (Some(one), Some(two)) if !is_same_verdict(one, two) => {
                let last = found.until;
                Ok(found.part(last, What::Verdict))
            }
            _ => Ok(found),
        }
    }

    /// The number for what the first so many sensors read, or for what all of
    /// them did if the log has nothing else.
    fn heard(entry: &Entry<T>, sensors: usize) -> u64 {
        entry.heard.unwrap_or_else(|| {
            let readings = &entry.report.readings;
            // They are in the order of the sensors.
            let count = readings.partition_point(|(index, _)| usize::from(*index) < sensors);
            heard(readings[..count].iter())
        })
    }

    /// What is different before the first step. This run may have more sensors
    /// than the other one.
    fn parts_at_start<N: AsRef<str>>(
        &self,
        step: Duration,
        world: &World,
        robots: &[N],
        sensors: &[N],
        frames: &FrameTree<T>,
    ) -> Option<What> {
        let header = &self.header;
        let same = |ours: &[String], theirs: &[N]| {
            let theirs = theirs.iter().map(AsRef::as_ref);
            ours.iter().map(String::as_str).eq(theirs)
        };
        let ours = header.sensors.get(..sensors.len());
        let is_same_world =
            self.world.band() == world.band() && self.world.solids().eq(world.solids());
        if header.step != step {
            Some(What::Step)
        } else if !is_same_world {
            Some(What::World)
        } else if !same(&header.robots, robots) {
            Some(What::Robots)
        } else if !ours.is_some_and(|ours| same(ours, sensors)) {
            Some(What::Sensors)
        } else {
            // Each of theirs has to stand where ours does.
            let is_ours = |theirs: &_| self.frames.iter().any(|ours| ours == *theirs);
            let (_, moved, _) = frames.iter().find(|frame| !is_ours(frame))?;
            let is_robot = header.robots.iter().any(|name| name == moved);
            Some(match is_robot {
                true => What::Robots,
                false => What::Sensors,
            })
        }
    }
}

/// Whether both take the same bytes in a log. A robot of somebody's own can be
/// told something that is not a number, and that is never equal to itself.
fn is_same<V: Serialize>(one: &[V], other: &[V]) -> bool {
    let bytes = |value| postcard::to_allocvec(value).expect("a list takes any bytes");
    // Most steps have nothing to compare, and then no memory is taken.
    one.len() == other.len() && (one.is_empty() || bytes(one) == bytes(other))
}

fn are_same_notes<T: Float>(one: &[(String, T)], other: &[(String, T)]) -> bool {
    let is_same = |((name, value), (other, one)): (&(String, T), &(String, T))| {
        name == other && bits(*value) == bits(*one)
    };
    one.len() == other.len() && one.iter().zip(other).all(is_same)
}

fn is_same_verdict<T: Float>(one: &Verdict<T>, other: &Verdict<T>) -> bool {
    let results = |verdict: &Verdict<T>| {
        let results = verdict.results.iter().map(|result| {
            let decided_by = result.decided_by;
            let decided_by = decided_by.map(|by| (bits(by.value), bits(by.margin), by.time));
            (result.name.clone(), result.passed, decided_by)
        });
        results.collect::<Vec<_>>()
    };
    results(one) == results(other)
}
