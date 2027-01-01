//! What goes to the window, held to the simulation, and to a stored stage and
//! frame that the front end reads in tests of its own (`apps/ui`).

use std::fs;
use std::path::PathBuf;

use serde_json::{Value, json};
use thunderjaw_core::{Duration, LaserScan, Point3, Time, Transform3};
use thunderjaw_shell::{Decided, Frame, Live, State};
use thunderjaw_sim::{Run, Scenario};

fn stored(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/stored")
        .join(name)
}

/// Something of everything.
fn example() -> Live {
    Live::open(&stored("example.toml")).unwrap()
}

/// The same run without anything around it, which is what the other is held
/// to.
fn truth() -> Run {
    Run::new(Scenario::load(stored("example.toml")).unwrap()).unwrap()
}

/// Goes ahead by whole steps.
fn pass(live: &mut Live, seconds: f64) {
    let slices = (seconds / 0.02).round() as usize;
    for _ in 0..slices {
        live.pass(Duration::from_millis(20));
    }
}

/// A packed frame, taken apart as the front end does it.
struct Packed {
    text: Value,
    drawn: Vec<f64>,
}

impl Packed {
    fn new(frame: &Frame) -> Self {
        let bytes = frame.pack();
        let number = |at: usize| u32::from_le_bytes(bytes[at..at + 4].try_into().unwrap());
        assert_eq!(number(0), Frame::VERSION);
        let drawn = 8 + number(4) as usize;
        let (numbers, rest) = bytes[drawn..].as_chunks::<4>();
        assert!(rest.is_empty());
        Self {
            text: serde_json::from_slice(&bytes[8..drawn]).unwrap(),
            drawn: numbers
                .iter()
                .map(|number| f64::from(f32::from_le_bytes(*number)))
                .collect(),
        }
    }

    fn count(&self, of: &str, which: usize) -> usize {
        self.text["counts"][of][which].as_u64().unwrap() as usize
    }

    /// Takes so many points from the front, and puts them into the world.
    fn points(&mut self, count: usize, origin: Point3<f64>) -> Vec<Point3<f64>> {
        let numbers: Vec<_> = self.drawn.drain(..3 * count).collect();
        let points = numbers.as_chunks::<3>().0.iter();
        points
            .map(|[x, y, z]| origin + Point3::new(*x, *y, *z).coords)
            .collect()
    }
}

/// How far off what is drawn may be, in metres.
const CLOSE: f64 = 1e-4;

#[test]
fn everything_is_drawn_where_the_simulation_has_it() {
    let (mut live, mut truth) = (example(), truth());
    let lidar = truth
        .simulation()
        .find_sensor::<LaserScan>("rover/lidar")
        .unwrap();
    let mount = truth.scenario().robots[0].sensors[1].at.transform();
    let origin = Point3::from(live.stage().origin);
    assert_eq!(origin, Point3::new(5_000.0, -4_000.0, 0.0));

    // Where the lidar was at each time, and when its last scan was taken.
    let (mut places, mut scanned) = (Vec::<(Time, Transform3)>::new(), None);
    for number in 1..=200 {
        live.pass(Duration::from_millis(20));
        for _ in 0..10 {
            let report = truth.step().unwrap();
            scanned = report
                .readings_of(lidar)
                .last()
                .map(|scan| scan.time)
                .or(scanned);
            let (id, _) = truth.simulation().robots().next().unwrap();
            let rover = truth.simulation().robot(id).unwrap().state().pose;
            places.push((truth.simulation().clock().now(), rover * mount));
        }

        let mut packed = Packed::new(&live.frame(number));
        let robots = truth.simulation().robots();
        let robots: Vec<_> = robots
            .map(|(id, _)| truth.simulation().robot(id).unwrap().state().pose)
            .collect();
        let poses: Vec<_> = packed.drawn.drain(..21).collect();
        for (drawn, pose) in poses.chunks(7).zip(&robots) {
            let place = origin + Point3::new(drawn[0], drawn[1], drawn[2]).coords;
            assert!((place.coords - pose.translation).norm() < CLOSE);
            let turn = pose.rotation.coords;
            for (drawn, turn) in drawn[3..].iter().zip(turn.iter()) {
                assert!((drawn - turn).abs() < 1e-6);
            }
        }
        for (which, robot) in robots.iter().enumerate() {
            let path = packed.points(packed.count("paths", which), origin);
            let (first, last) = (path[0].coords, path[path.len() - 1].coords);
            let start = truth.scenario().robots[which].start.transform();
            assert!((first - start.translation).norm() < CLOSE);
            assert!((last - robot.translation).norm() < CLOSE);
        }

        let scans = packed.text["counts"]["scans"].as_array().unwrap().len();
        let Some(time) = scanned else {
            assert_eq!(scans, 0);
            continue;
        };
        let counts: Vec<u64> =
            serde_json::from_value(packed.text["counts"]["scans"][0].clone()).unwrap();
        assert_eq!(counts[0], 1, "it is the second sensor");
        let place = places.iter().find(|(then, _)| *then == time).unwrap().1;
        let from = packed.points(1, origin)[0];
        assert!((from.coords - place.translation).norm() < CLOSE);
        let world = truth.simulation().world();
        for (count, met) in [(counts[1], true), (counts[2], false)] {
            for end in packed.points(count as usize, origin) {
                // It has no noise, so a beam ends on what it met.
                let way = end - from;
                let hit = world.cast_ray(&from, &way, 4.0).unwrap();
                let range = hit.map_or(4.0, |hit| hit.range);
                assert!((way.norm() - range).abs() < CLOSE, "{way:?}, {hit:?}");
                assert_eq!(hit.is_some(), met);
            }
        }
        assert!(packed.drawn.is_empty());
    }
    assert!(scanned.is_some());

    // And what stands still.
    let stage = live.stage();
    let solids = truth.simulation().world().solids();
    for (part, (_, solid)) in stage.solids.iter().zip(solids) {
        assert_eq!(part.shape, solid.shape);
        let place = origin + Point3::new(part.at[0], part.at[1], part.at[2]).coords;
        assert!((place.coords - solid.at.translation).norm() < 1e-9);
    }
    let lidar = &stage.sensors[1];
    assert_eq!((&*lidar.name, lidar.robot), ("lidar", 0));
    assert_eq!(lidar.at[..3], [0.1, 0.0, 0.3]);
}

#[test]
fn the_robots_drive_along_the_scripted_route() {
    let mut live = example();
    while !live.has_ended() {
        live.pass(Duration::from_millis(100));
    }
    let stage = live.stage().clone();
    let origin = Point3::from(stage.origin);
    let frame = live.frame(1);
    for (robot, path) in stage.robots.iter().zip(&frame.paths) {
        let path: Vec<[f64; 3]> = path.iter().map(|point| (point - origin).into()).collect();
        assert_eq!(robot.route, path, "of {}", robot.name);
        assert!(path.len() > 10, "{} drove", robot.name);
    }
    let orders = stage.robots.iter().map(|robot| robot.marks.len());
    assert_eq!(orders.collect::<Vec<_>>(), [1, 1, 2]);
    // The platform has its first order at its start, and the other at its end.
    let platform = &stage.robots[2];
    assert_eq!(platform.marks[0], platform.route[0]);
    let times = stage.script.iter().map(|line| line.time);
    assert_eq!(times.collect::<Vec<_>>(), [0.0, 0.5, 1.0, 3.0]);
}

#[test]
fn the_values_are_those_of_the_simulation() {
    let (mut live, mut truth) = (example(), truth());
    pass(&mut live, 2.0);
    for _ in 0..1_000 {
        truth.step().unwrap();
    }
    let values = live.frame(7).values;
    assert_eq!((values.number, values.step, values.time), (7, 1_000, 2.0));
    assert_eq!((values.state, values.speed), (State::Running, 1.0));
    let simulation = truth.simulation();
    for (robot, (id, _)) in values.robots.iter().zip(simulation.robots()) {
        let state = simulation.robot(id).unwrap().state();
        assert_eq!(robot.place, <[f64; 3]>::from(state.pose.translation));
        assert!((robot.yaw - state.pose.to_planar().angle).abs() < 1e-12);
        assert_eq!(robot.velocity[0], state.twist.linear.x);
        assert_eq!(robot.turn, state.twist.angular.z);
    }
    let rover = &values.robots[0];
    assert_eq!(rover.order.as_deref(), Some("1 m/s, turn 0.1 rad/s"));
    let platform = &values.robots[2];
    assert_eq!(platform.order.as_deref(), Some("0.2 m/s, sideways 0.4 m/s"));
    assert_eq!(platform.since, 0.5);
    // What came last from each sensor. The lidar's comes late.
    let times = values
        .sensors
        .iter()
        .map(|read| read.as_ref().unwrap().time);
    let times: Vec<_> = times.collect();
    assert_eq!((times[0], times[2], times[3]), (2.0, 2.0, 2.0));
    assert!(times[1] < 1.9, "{times:?}");
}

#[test]
fn a_condition_ends_in_the_words_of_the_runner() {
    use Decided::{Failed, Open, Passed, SoFar};
    let mut live = example();
    let mut seen = vec![Vec::new(); 5];
    let mut look = |live: &mut Live| {
        let checks = live.frame(1).values.checks;
        for (seen, check) in seen.iter_mut().zip(&checks) {
            if seen.last() != Some(&check.is) {
                seen.push(check.is);
            }
        }
    };
    look(&mut live);
    while !live.has_ended() {
        pass(&mut live, 0.1);
        look(&mut live);
    }
    assert_eq!(
        seen,
        [
            vec![Open, Passed],
            vec![Open, SoFar, Failed],
            vec![Open, Passed],
            // The rover drives into the box at its right.
            vec![Open, SoFar, Failed],
            // No program is there to note it.
            vec![Open, Failed],
        ]
    );
    let values = live.frame(2).values;
    assert_eq!(values.state, State::Failed);
    let answer = truth().finish().unwrap().to_string();
    let checks = live.stage().checks.iter().zip(&values.checks);
    for (line, (check, standing)) in answer.lines().zip(checks) {
        let told = standing.answer.as_ref().unwrap();
        assert!(line.ends_with(&format!("{}: {told}", check.name)), "{line}");
    }
}

#[test]
fn what_happened_is_told_in_words() {
    let mut live = example();
    while !live.has_ended() {
        live.pass(Duration::from_millis(100));
    }
    let events = live.frame(1).values.events;
    let told: Vec<_> = events.iter().map(|event| &*event.what).collect();
    assert_eq!(told[0], "1 m/s, turn 0.1 rad/s");
    assert_eq!(told[3], "stop");
    assert!(
        told[4].starts_with("ran into a box at 5002.90, "),
        "{told:?}"
    );
}

/// The numbers of a frame by name, as the front end should find them.
fn named(frame: &Frame) -> Value {
    let drawn = |point: &Point3<f64>| -> [f64; 3] {
        let near: [f64; 3] = (point - frame.origin).into();
        near.map(|number| f64::from(number as f32))
    };
    let robot = |pose: &Transform3| {
        let turn: [f64; 4] = pose.rotation.coords.into();
        let turn = turn.map(|number| f64::from(number as f32));
        [&drawn(&pose.translation.into())[..], &turn].concat()
    };
    let paths = frame.paths.iter().zip(&frame.robots).map(|(path, robot)| {
        let end = Point3::from(robot.translation);
        path.iter()
            .chain([&end])
            .flat_map(drawn)
            .collect::<Vec<_>>()
    });
    let scans = frame.scans.iter().map(|scan| {
        let points = [&scan.from]
            .into_iter()
            .chain(&scan.hits)
            .chain(&scan.misses);
        json!({
            "sensor": scan.sensor,
            "hits": scan.hits.len(),
            "points": points.flat_map(drawn).collect::<Vec<_>>(),
        })
    });
    let mut named = serde_json::to_value(&frame.values).unwrap();
    named["poses"] = json!(frame.robots.iter().flat_map(robot).collect::<Vec<_>>());
    named["paths"] = json!(paths.collect::<Vec<_>>());
    named["scans"] = json!(scans.collect::<Vec<_>>());
    named
}

/// The run that is stored, after 2.4 s.
fn to_store() -> Live {
    let mut live = example();
    pass(&mut live, 2.4);
    live
}

#[test]
fn a_stage_and_a_frame_are_as_they_are_stored() {
    let mut live = to_store();
    let advice = "if that is meant, change apps/ui/src/stage.ts or frame.ts too, give \
                  Frame::VERSION the next number there and here if the layout changed, and \
                  store both again with `cargo test -p thunderjaw-shell -- --ignored`";
    let read = |name| -> Value {
        serde_json::from_str(&fs::read_to_string(stored(name)).unwrap()).unwrap()
    };
    let stage = serde_json::to_value(live.stage()).unwrap();
    assert_eq!(stage, read("stage.json"), "the stage changed: {advice}");
    let frame = live.frame(41);
    assert_eq!(
        named(&frame),
        read("frame.json"),
        "the frame changed: {advice}"
    );
    let bytes = fs::read(stored("frame.bin")).unwrap();
    assert!(frame.pack() == bytes, "the layout changed: {advice}");
}

#[test]
#[ignore = "writes the stored stage and frame, which a change of either needs"]
fn store() {
    let mut live = to_store();
    let write = |name: &str, value: &Value| {
        let text = serde_json::to_string_pretty(value).unwrap();
        fs::write(stored(name), text + "\n").unwrap();
    };
    write("stage.json", &serde_json::to_value(live.stage()).unwrap());
    let frame = live.frame(41);
    write("frame.json", &named(&frame));
    fs::write(stored("frame.bin"), frame.pack()).unwrap();
}
