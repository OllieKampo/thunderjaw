//! What stands still while a scenario is played.

use crate::Live;
use crate::fact::{self, Fact};
use crate::watch::{self, Trail, Watch};
use serde::Serialize;
use thunderjaw_core::{Float, Point3, Shape, Solid, Transform3, Vector3, nalgebra};
use thunderjaw_sim::{Measure, Result, Run, Scenario, SolidSpec, When};

/// Everything about a scenario that does not change while it is played. The
/// window gets it once, as JSON, before the first [`Frame`](crate::Frame).
///
/// `apps/ui/src/stage.ts` has the same fields. Places are measured from the
/// [`origin`](Self::origin), as they are in a frame, and have seven numbers:
/// x, y, z, then the rotation as x, y, z, w.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Stage {
    /// The scenario's name.
    pub name: String,
    /// Its seed, as text, for JavaScript has no whole numbers of 64 bits.
    pub seed: String,
    /// The length of a step, in seconds.
    pub step: f64,
    /// How long the run takes, in seconds.
    pub duration: f64,
    /// The speeds to pick from: [`Live::SPEEDS`](crate::Live::SPEEDS).
    pub speeds: [f64; 7],
    /// The place in the world that what is drawn is measured from. An `f32`
    /// has seven digits, so 1,000 km out it is off by 6 cm, but by no more
    /// than 0.03 mm within 500 m of this place.
    pub origin: [f64; 3],
    /// The corners of the box that holds all there is to see.
    pub bounds: [[f64; 3]; 2],
    /// What stands in the world.
    pub solids: Vec<Part>,
    /// The robots, in the order of the file.
    pub robots: Vec<Robot>,
    /// The sensors of all robots, in the same order.
    pub sensors: Vec<Sensor>,
    /// The script, in the order of its times.
    pub script: Vec<Line>,
    /// What has to be true for the run to pass.
    pub checks: Vec<Condition>,
}

/// A solid, or a part of a robot's body.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Part {
    /// What it looks like.
    pub shape: Shape,
    /// Where it is: for a part of a robot, on the robot.
    pub at: [f64; 7],
}

/// A robot.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Robot {
    /// Its name.
    pub name: String,
    /// What moves it, in words.
    pub kind: &'static str,
    /// What it runs into things with.
    pub body: Vec<Part>,
    /// Its settings.
    pub facts: Vec<Fact>,
    /// The way that the script takes it, if nobody else drives it.
    pub route: Vec<[f64; 3]>,
    /// Where it is on that way as each of its orders comes.
    pub marks: Vec<[f64; 3]>,
}

/// A sensor.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Sensor {
    /// Its name on its robot.
    pub name: String,
    /// The robot that it is on, by its place in the list.
    pub robot: usize,
    /// What it is, in words.
    pub kind: &'static str,
    /// How many readings it gives a second.
    pub hz: f64,
    /// Where it is on the robot.
    pub at: [f64; 7],
    /// Its settings.
    pub facts: Vec<Fact>,
}

/// A line of the script.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Line {
    /// When, in seconds since the start.
    pub time: f64,
    /// For which robot, by its place in the list.
    pub robot: usize,
    /// What it is told, in words.
    pub order: String,
}

/// Something that has to be true for the run to pass.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Condition {
    /// Its name.
    pub name: String,
    /// What is counted or measured, as the words after the number.
    pub unit: String,
    /// The highest value that is within the limit.
    pub at_most: Option<f64>,
    /// The lowest one.
    pub at_least: Option<f64>,
    /// Which moment counts: `at_end`, `always` or `once`.
    pub when: When,
}

/// How many steps are looked ahead for the scripted route, which is ten
/// minutes in steps of 2 ms. The window waits for it: 30 ms for one robot, and
/// 2 s for one that pushes against a wall all the while.
const AHEAD: u64 = 300_000;

impl Stage {
    /// What stands still in this run, which has made no step yet.
    pub(crate) fn new(name: &str, run: &Run) -> Result<Self> {
        let scenario = run.scenario();
        let (trails, marks) = ahead(scenario)?;
        let [from, to] = reach(run, &trails);
        let origin = origin_near(&nalgebra::center(&from, &to));
        let near = |point: &Point3<f64>| -> [f64; 3] { (point - origin).into() };
        let place = |at: Transform3| placed(&at, &origin);
        let fixed = |at: Transform3| placed(&at, &Point3::origin());
        let part = |spec: &SolidSpec, place: &dyn Fn(Transform3) -> [f64; 7]| Part {
            shape: spec.shape,
            at: place(spec.at.transform()),
        };

        let (specs, mut ways) = (&scenario.robots, trails.iter().zip(&marks));
        let robots = specs.iter().map(|spec| {
            let (kind, facts) = fact::robot(&spec.model);
            let (trail, marks) = ways.next().expect("each robot has a way");
            Robot {
                name: spec.name.clone(),
                kind,
                body: vec![part(&spec.body, &fixed)],
                facts,
                route: trail.points().iter().map(near).collect(),
                marks: marks.iter().map(near).collect(),
            }
        });
        let sensors = specs.iter().enumerate().flat_map(|(robot, spec)| {
            spec.sensors.iter().map(move |sensor| {
                let (kind, facts) = fact::sensor(sensor);
                Sensor {
                    name: sensor.name.clone(),
                    robot,
                    kind,
                    hz: sensor.hz,
                    at: fixed(sensor.at.transform()),
                    facts,
                }
            })
        });
        let mut script: Vec<_> = (scenario.script.iter())
            .map(|cue| Line {
                time: cue.time.as_secs(),
                robot: specs
                    .iter()
                    .position(|spec| spec.name == cue.robot)
                    .expect("a run refuses a script with an unknown robot"),
                order: fact::order(&cue.order),
            })
            .collect();
        script.sort_by(|one, other| one.time.total_cmp(&other.time));
        let checks = scenario.pass.iter().map(|check| Condition {
            name: check.name.clone(),
            unit: match &check.measure {
                Measure::Distance { .. } => "m away".to_owned(),
                Measure::Collisions { .. } => "collisions".to_owned(),
                Measure::Note(name) => name.clone(),
                other => format!("{other:?}"),
            },
            at_most: check.at_most,
            at_least: check.at_least,
            when: check.when,
        });

        let step = run.simulation().clock().step();
        Ok(Self {
            name: name.to_owned(),
            seed: scenario.seed.to_string(),
            step: step.as_secs(),
            duration: scenario.duration.as_secs(),
            speeds: Live::SPEEDS,
            origin: origin.coords.into(),
            bounds: [near(&from), near(&to)],
            solids: (scenario.world.solids.iter())
                .map(|spec| part(spec, &place))
                .collect(),
            robots: robots.collect(),
            sensors: sensors.collect(),
            script,
            checks: checks.collect(),
        })
    }
}

/// The place to measure a scene from that lies around `middle`: a whole
/// number of kilometres, so the lines of a grid stay where they are.
fn origin_near(middle: &Point3<f64>) -> Point3<f64> {
    middle.map(|along| (along / 1_000.0).round() * 1_000.0)
}

/// A pose as seven numbers, from the origin.
pub(crate) fn placed(at: &Transform3, origin: &Point3<f64>) -> [f64; 7] {
    let [x, y, z] = (at.translation - origin.coords).into();
    // nalgebra keeps a quaternion as x, y, z, w, and so does three.js.
    let [i, j, k, w] = at.rotation.coords.into();
    [x, y, z, i, j, k, w]
}

/// Where the script takes each robot, and where each is as an order comes.
///
/// It is the same run without its sensors, which change nothing about where a
/// robot goes that no program drives, and take most of the time.
#[allow(clippy::type_complexity, reason = "it is taken apart where it is used")]
fn ahead(scenario: &Scenario) -> Result<(Vec<Trail>, Vec<Vec<Point3<f64>>>)> {
    let mut scenario = scenario.clone();
    scenario.pass.clear();
    for robot in &mut scenario.robots {
        robot.sensors.clear();
    }
    let mut run = Run::new(scenario)?;
    let mut watch = Watch::new(&run)?;
    let mut marks = vec![Vec::new(); watch.robots.len()];
    for _ in 0..AHEAD {
        let before: Vec<_> = watch::poses(&run).collect();
        // One that cannot go on ends there, and will say why as it is played.
        if run.is_over() || run.step().is_err() {
            break;
        }
        for (robot, _) in &run.simulation().report().orders {
            let robot = usize::from(robot.0);
            marks[robot].push(before[robot].translation.into());
        }
        watch.look(&run);
    }
    let trails = watch.robots.into_iter().map(|robot| robot.trail);
    Ok((trails.collect(), marks))
}

/// The corners of the box that holds every solid, every robot at its start
/// and all the ways.
fn reach(run: &Run, trails: &[Trail]) -> [Point3<f64>; 2] {
    let scenario = run.scenario();
    let bodies = watch::poses(run)
        .zip(&scenario.robots)
        .map(|(pose, spec)| Solid {
            shape: spec.body.shape,
            at: pose * spec.body.at.transform(),
        });
    let solids = scenario.world.solids.iter().map(SolidSpec::solid);
    let boxes = solids.chain(bodies).map(|solid| {
        let axes = [Vector3::x(), Vector3::y(), Vector3::z()];
        let half = Vector3::from(axes.map(|axis| solid.extent(&axis)));
        let middle = Point3::from(solid.at.translation);
        [middle - half, middle + half]
    });
    let ways = trails.iter().flat_map(Trail::points);
    boxes
        .chain(ways.map(|point| [*point; 2]))
        .reduce(|[from, to], [other, end]| {
            [
                from.coords.zip_map(&other.coords, Float::smaller).into(),
                to.coords.zip_map(&end.coords, Float::larger).into(),
            ]
        })
        .unwrap_or_default()
}
