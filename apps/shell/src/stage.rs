//! What stands still while a scenario is played.

use crate::ahead::Ways;
use crate::fact::{self, Fact};
use crate::hand::Hands;
use crate::keys::{self, Keys};
use crate::plot::{Plot, Spot};
use crate::setting;
use crate::watch::Trail;
use crate::{Ending, Live, Mark};
use serde::{Deserialize, Serialize};
use thunderjaw_core::{Float, Point3, Shape, Solid, Transform3, Vector3, nalgebra};
use thunderjaw_sim::{Measure, Result, Run, Scenario, SolidSpec, When};

/// Everything about a scenario that does not change while it is played, unless
/// the person changes it. The window gets it as JSON before the first
/// [`Frame`](crate::Frame), and once more after each change.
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
    /// How long the run takes.
    pub length: Fact,
    /// Whether it is all as in the scenario's file, and nobody set anything.
    pub as_in_the_file: bool,
    /// The speeds to pick from: [`Live::SPEEDS`](crate::Live::SPEEDS).
    pub speeds: [f64; 7],
    /// The place in the world that what is drawn is measured from. An `f32`
    /// has seven digits, so 1,000 km out it is off by 6 cm, but by no more
    /// than 0.03 mm within 500 m of this place.
    pub origin: [f64; 3],
    /// The corners of the box that holds all there is to see.
    pub bounds: [[f64; 3]; 2],
    /// The same without the scripted route.
    #[serde(skip)]
    start: [Point3<f64>; 2],
    /// How long, wide and high that box is.
    pub size: [f64; 3],
    /// The middle of its floor, in the world and not from the origin.
    pub middle: [f64; 2],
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
    /// What is known of the recording, if the run is played back from one.
    pub recording: Option<Recording>,
}

/// A recording that is played back, and what its timeline shows.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Recording {
    /// Its file. None if it is the run that the window shows.
    pub file: Option<String>,
    /// The version of Thunderjaw that wrote it.
    pub thunderjaw: String,
    /// What that was built for, such as `x86_64-linux`.
    pub built_for: String,
    /// How many steps it has.
    pub steps: i64,
    /// How far it goes, in seconds.
    pub length: f64,
    /// The round moments in it.
    pub times: Vec<f64>,
    /// How it ends.
    pub is: Ending,
    /// How each condition of the scenario came out. Empty if the run did not
    /// come to its end.
    pub results: Vec<Decided>,
    /// What the robots were told.
    pub orders: Vec<Mark>,
    /// What they ran into.
    pub collisions: Vec<Mark>,
    /// The plots of a robot over all of it, if the window shows them. They
    /// stand still, so no frame has them.
    pub plots: Vec<Plot>,
    /// The points of their lines, those of the first plot first.
    pub lines: Vec<Vec<Spot>>,
}

/// How a condition came out.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Decided {
    /// Whether it was met.
    pub passed: bool,
    /// What the runner says of it, without its name.
    pub reason: String,
    /// When the value was measured that decided it, if there was one.
    pub time: Option<f64>,
    /// After how many steps time can stand still with that behind it.
    pub step: Option<i64>,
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
#[serde(rename_all = "camelCase")]
pub struct Robot {
    /// Its name.
    pub name: String,
    /// What moves it, in words.
    pub kind: &'static str,
    /// Who drives it.
    pub driver: Driver,
    /// When the person took it over from the script, in seconds.
    pub taken_over: Vec<f64>,
    /// What the arrow keys tell it.
    pub keys: Keys,
    /// What it runs into things with.
    pub body: Vec<Part>,
    /// Its settings.
    pub facts: Vec<Fact>,
    /// The way that the script takes it, if nobody else drives it. It is empty
    /// until it is found.
    pub route: Vec<[f64; 3]>,
    /// Where it is on that way as each of its orders comes.
    pub marks: Vec<[f64; 3]>,
}

/// Who drives a robot.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Driver {
    /// The script of the scenario.
    Script,
    /// The person at the window.
    Person,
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
    /// How many readings it gives a second. That is a rate that fits the
    /// steps, which can be up to 5% off the one in the file.
    pub hz: f64,
    /// Where it is on the robot.
    pub at: [f64; 7],
    /// Its settings.
    pub facts: Vec<Fact>,
}

/// A line of the script.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Line {
    /// When, in seconds since the start.
    pub time: f64,
    /// For which robot, by its place in the list.
    pub robot: usize,
    /// What it is told, in words.
    pub order: String,
    /// Whether it does not count, because a person drives the robot then.
    pub left_out: bool,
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

impl Stage {
    /// What stands still in this scenario, which was the other one in its
    /// file, while these hands are in the run of it. The scripted route is not
    /// in it before [`goes`](Self::goes).
    pub(crate) fn new(
        name: &str,
        [scenario, file]: [&Scenario; 2],
        hands: &Hands,
        run: &Run,
    ) -> Result<Self> {
        let clock = run.simulation().clock();
        let start = reach(scenario);
        let origin = origin_near(&nalgebra::center(&start[0], &start[1]));
        let place = |at: Transform3| placed(&at, &origin);
        let fixed = |at: Transform3| placed(&at, &Point3::origin());
        let part = |spec: &SolidSpec, place: &dyn Fn(Transform3) -> [f64; 7]| Part {
            shape: spec.shape,
            at: place(spec.at.transform()),
        };

        let specs = &scenario.robots;
        let both = || specs.iter().zip(&file.robots).enumerate();
        let robots = both().map(|(robot, (spec, in_the_file))| {
            let (kind, facts) = setting::robot(spec, in_the_file);
            Robot {
                name: spec.name.clone(),
                kind,
                driver: match hands.drive(robot) {
                    true => Driver::Person,
                    false => Driver::Script,
                },
                taken_over: hands
                    .taken_over(robot)
                    .map(|steps| (clock.step() * steps).as_secs())
                    .collect(),
                keys: keys::keys(&spec.model),
                body: vec![part(&spec.body, &fixed)],
                facts,
                route: Vec::new(),
                marks: Vec::new(),
            }
        });
        let sensors = both().flat_map(|(robot, (spec, in_the_file))| {
            let both = spec.sensors.iter().zip(&in_the_file.sensors);
            both.map(move |(sensor, in_the_file)| {
                let (kind, facts) = setting::sensor(sensor, in_the_file);
                let every = clock.step() * clock.steps_between(sensor.hz)?;
                Ok(Sensor {
                    name: sensor.name.clone(),
                    robot,
                    kind,
                    hz: 1.0 / every.as_secs::<f64>(),
                    at: fixed(sensor.at.transform()),
                    facts,
                })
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
                left_out: hands.leave_out(cue, scenario),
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

        let mut stage = Self {
            name: name.to_owned(),
            seed: scenario.seed.to_string(),
            step: clock.step().as_secs(),
            length: setting::length(scenario, file),
            as_in_the_file: scenario == file,
            speeds: Live::SPEEDS,
            origin: origin.coords.into(),
            bounds: Default::default(),
            start,
            size: Default::default(),
            middle: Default::default(),
            solids: (scenario.world.solids.iter())
                .map(|spec| part(spec, &place))
                .collect(),
            robots: robots.collect(),
            sensors: sensors.collect::<Result<_>>()?,
            script,
            checks: checks.collect(),
            recording: None,
        };
        stage.holds(start);
        Ok(stage)
    }

    /// Takes the scripted route, and makes room for it.
    pub(crate) fn goes(&mut self, ways: &Ways) {
        let origin = Point3::from(self.origin);
        let near = |points: &[Point3<f64>]| -> Vec<[f64; 3]> {
            points.iter().map(|point| (point - origin).into()).collect()
        };
        let ways_of_robots = ways.trails.iter().zip(&ways.marks);
        for (robot, (trail, marks)) in self.robots.iter_mut().zip(ways_of_robots) {
            (robot.route, robot.marks) = (near(trail.points()), near(marks));
        }
        let points = ways.trails.iter().flat_map(Trail::points);
        self.holds(points.fold(self.start, |bounds, point| around(bounds, [*point; 2])));
    }

    /// Notes how far all reaches, by its corners in the world.
    fn holds(&mut self, [from, to]: [Point3<f64>; 2]) {
        let origin = Point3::from(self.origin);
        self.bounds = [(from - origin).into(), (to - origin).into()];
        self.size = (to - from).into();
        let middle = nalgebra::center(&from, &to);
        self.middle = [middle.x, middle.y];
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

/// The corners of the box that holds every solid, and every robot where it
/// starts.
fn reach(scenario: &Scenario) -> [Point3<f64>; 2] {
    let bodies = scenario.robots.iter().map(|spec| Solid {
        shape: spec.body.shape,
        at: spec.start.transform() * spec.body.at.transform(),
    });
    let solids = scenario.world.solids.iter().map(SolidSpec::solid);
    let boxes = solids.chain(bodies).map(|solid| {
        let axes = [Vector3::x(), Vector3::y(), Vector3::z()];
        let half = Vector3::from(axes.map(|axis| solid.extent(&axis)));
        let middle = Point3::from(solid.at.translation);
        [middle - half, middle + half]
    });
    boxes.reduce(around).unwrap_or_default()
}

/// The corners of the box around two.
fn around([from, to]: [Point3<f64>; 2], [other, end]: [Point3<f64>; 2]) -> [Point3<f64>; 2] {
    [
        from.coords.zip_map(&other.coords, Float::smaller).into(),
        to.coords.zip_map(&end.coords, Float::larger).into(),
    ]
}
