//! What the window shows at one moment, packed into bytes.

use crate::fact::Fact;
use crate::plot::{Plot, Spot};
use crate::stage::placed;
use crate::watch::{Scan, Watch};
use crate::{Compared, Event, Stage};
use serde::Serialize;
use thunderjaw_core::{Point3, Transform3};
use thunderjaw_sim::Standing;

/// What changes while a scenario is played, at one moment. What stands still
/// is in the [`Stage`](crate::Stage).
///
/// Packed, it has what is read as JSON and what is drawn as numbers.
/// `apps/ui/src/frame.ts` reads them at the same places. Every number is
/// little-endian:
///
/// | Number | What |
/// | --- | --- |
/// | `u32` | The layout's [version](Self::VERSION) |
/// | `u32` | The bytes of the text, a multiple of four |
/// | text | [`Values`] as JSON, in UTF-8, with spaces at its end |
/// | 7 `f32` each | The robots: x, y, z, then the rotation x, y, z, w |
/// | 3 `f32` each | The points of the first robot's path, then of the next |
/// | 3 `f32` each | For each scan: where it was taken, the hits, the misses |
/// | 2 `f32` each | The points of the first line of the plots, then of the next |
///
/// The text says how many there are of each. So what is read is exact, in
/// `f64`, and what is drawn is `f32`, measured from the stage's origin. The
/// places are such that a typed array can lie over the bytes.
#[derive(Clone, Debug, PartialEq)]
pub struct Frame<'a> {
    /// What is read.
    pub values: Values,
    /// The place in the world that what is drawn is measured from.
    pub origin: Point3<f64>,
    /// Where each robot is, and which way it faces, in the world.
    pub robots: Vec<Transform3>,
    /// The way that each robot went. It is drawn on to where the robot is.
    pub paths: Vec<&'a [Point3<f64>]>,
    /// What each lidar saw last.
    pub scans: Vec<&'a Scan>,
    /// The lines of the plots, those of the first one first.
    pub lines: Vec<Vec<Spot>>,
}

/// What is read at one moment. Times are in seconds since the start.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Values {
    /// The frame's number, by which the window says that it was drawn.
    pub number: u64,
    /// How many steps were made since the start.
    pub step: u64,
    /// The moment that it shows.
    pub time: f64,
    /// How many seconds pass in a real one, when time passes.
    pub speed: f64,
    /// Whether time passes.
    pub state: State,
    /// How each robot moves.
    pub robots: Vec<Moving>,
    /// The last that came from each sensor. None before the first.
    pub sensors: Vec<Option<Read>>,
    /// How each condition of the scenario stands.
    pub checks: Vec<Judged>,
    /// How many lines of the script are behind it.
    pub given: usize,
    /// The newest of what happened, the last of it at the end.
    pub events: Vec<Event>,
    /// Where the recording of this run is kept, if it is.
    pub recording: Option<String>,
    /// The plots of a robot, if the window shows them and they go on. Those of
    /// a recording are in its [stage](crate::Recording::plots).
    pub plots: Vec<Plot>,
    /// What came of running it again without the window, if the person asked.
    pub compared: Option<Compared>,
    /// What went wrong, for the person to read.
    pub problem: Option<String>,
}

/// Whether time passes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum State {
    /// It does.
    Running,
    /// It stands still until somebody says otherwise.
    Paused,
    /// The run was started again, and makes the steps that the person has seen
    /// already as fast as it can.
    Behind,
    /// The scenario's time is over, and what had to be true was.
    Passed,
    /// It is over, and something was not true.
    Failed,
    /// It is over, and the scenario asks for nothing.
    Over,
    /// A step could not be made, so there is no other.
    Broken,
}

/// How a robot moves.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Moving {
    /// Where it is in the world.
    pub place: [f64; 3],
    /// Which way it faces, in radians.
    pub yaw: f64,
    /// How fast it goes, whichever way, in m/s.
    pub speed: f64,
    /// How fast it turns, in rad/s.
    pub turn: f64,
    /// Its last order, in words. None before the first.
    pub order: Option<String>,
    /// When that came.
    pub since: f64,
    /// How often it ran into something.
    pub collisions: u32,
}

/// What came from a sensor.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Read {
    /// When it was measured.
    pub time: f64,
    /// What it read.
    pub facts: Vec<Fact>,
}

/// How a condition stands.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Judged {
    /// Whether it is decided.
    pub is: Standing,
    /// The value that counts so far. None if nothing was measured yet.
    pub value: Option<f64>,
    /// What the runner says of it at the end, without its name.
    pub answer: Option<String>,
}

impl<'a> Frame<'a> {
    /// What is read, and what is drawn of a run as it was seen so far.
    pub(crate) fn new(
        values: Values,
        stage: &Stage,
        watch: &'a Watch,
        lines: Vec<Vec<Spot>>,
    ) -> Self {
        let sensors = watch.sensors.iter();
        Self {
            values,
            origin: stage.origin.into(),
            robots: watch.states.iter().map(|state| state.pose).collect(),
            paths: (watch.robots.iter())
                .map(|robot| robot.trail.points())
                .collect(),
            scans: sensors.filter_map(|sensor| sensor.seen.as_ref()).collect(),
            lines,
        }
    }

    /// The layout that [`pack`](Self::pack) writes. The front end refuses
    /// any other, so it goes up with every change to the layout.
    pub const VERSION: u32 = 3;

    /// The frame as bytes.
    pub fn pack(&self) -> Vec<u8> {
        /// How many there are of everything that is drawn.
        #[derive(Serialize)]
        struct Counts {
            robots: usize,
            paths: Vec<usize>,
            /// Of each scan: the sensor, the hits and the misses.
            scans: Vec<[usize; 3]>,
            lines: Vec<usize>,
        }
        #[derive(Serialize)]
        struct Text<'a> {
            #[serde(flatten)]
            values: &'a Values,
            counts: Counts,
        }
        let scans = self.scans.iter();
        let counts = Counts {
            robots: self.robots.len(),
            paths: self.paths.iter().map(|path| path.len() + 1).collect(),
            scans: scans
                .map(|scan| [scan.sensor, scan.hits.len(), scan.misses.len()])
                .collect(),
            lines: self.lines.iter().map(Vec::len).collect(),
        };
        let points = counts.paths.iter().sum::<usize>()
            + (counts.scans.iter())
                .map(|[_, hits, misses]| 1 + hits + misses)
                .sum::<usize>();
        let spots: usize = counts.lines.iter().sum();
        let values = &self.values;
        let mut text = serde_json::to_vec(&Text { values, counts }).expect("it is plain data");
        text.resize(text.len().next_multiple_of(4), b' ');

        let drawn = 7 * self.robots.len() + 3 * points + 2 * spots;
        let mut bytes = Vec::with_capacity(8 + text.len() + 4 * drawn);
        bytes.extend(Self::VERSION.to_le_bytes());
        bytes.extend((text.len() as u32).to_le_bytes());
        bytes.extend(text);
        let mut draw = |numbers: &[f64]| {
            for number in numbers {
                bytes.extend((*number as f32).to_le_bytes());
            }
        };
        for robot in &self.robots {
            draw(&placed(robot, &self.origin));
        }
        let mut point = |point: &Point3<f64>| draw((point - self.origin).as_slice());
        for (path, robot) in self.paths.iter().zip(&self.robots) {
            path.iter().for_each(&mut point);
            point(&robot.translation.into());
        }
        for scan in &self.scans {
            point(&scan.from);
            scan.hits.iter().chain(&scan.misses).for_each(&mut point);
        }
        for spot in self.lines.iter().flatten() {
            draw(spot);
        }
        bytes
    }
}
