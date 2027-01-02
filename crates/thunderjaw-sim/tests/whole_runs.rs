//! Two whole scenarios give the same run on every platform, to the last bit:
//! the route of release 0.2.0's gate, and one with every robot, sensor, fault
//! and shape. CI plays them on Linux, macOS and Windows, on Intel and on ARM,
//! and in WebAssembly.

mod common;

use common::Shared;
use common::bits::{fold, fold_bits, hold, numbers};
use common::played::millis;
use std::collections::BTreeSet;
use std::path::{Path, PathBuf};
use thunderjaw_core::{Duration, Float, Shape, Time};
use thunderjaw_sim::{Keep, Run, Scenario};
use toml::Value;

const ROUTE: &str = include_str!("../../../scenarios/route.toml");
const EVERYTHING: &str = include_str!("../../../scenarios/everything.toml");

/// What each run gave when it was stored, in `f32` and in `f64`: where its
/// robots were after each step, what they ran into and what the sensors read.
#[rustfmt::skip]
const STORED: &[(&str, u64, u64)] = &[
    ("route moved", 0x39b3bf065ac12839, 0x2acb68d84f0ea3a4),
    ("route met", 0x0000000000000000, 0x0000000000000000),
    ("route read", 0x4aab0bf86ae30a90, 0xcbf430ee3f9c6125),
    ("everything moved", 0xcc31f6146b9c9903, 0x90d048ee8f7baa17),
    ("everything met", 0xc1f134e18167dd19, 0x5c4d9a0510242970),
    ("everything read", 0x36067e007944d162, 0x1c0912ec652939b4),
];

/// The three numbers of a run, and its log.
fn played<T: Float>(text: &str) -> ([u64; 3], Vec<u8>) {
    let scenario = Scenario::<T>::from_toml(text).unwrap_or_else(|error| panic!("{error}"));
    let mut run = Run::new(scenario).expect("it makes sense");
    // For a log that is run again, a number for what was read is enough.
    let keep = Keep {
        readings: false,
        ..Keep::default()
    };
    let log = Shared::default();
    run.record(log.clone(), keep).expect("there is room");
    let (mut moved, mut met, mut read) = (vec![], vec![], vec![]);
    while !run.is_over() {
        let report = run.step().expect("nothing goes wrong");
        let when = |time: Time| (time - Time::ZERO).as_secs::<T>();
        for collision in &report.collisions {
            let touch = &collision.touch;
            let (robot, solid) = (collision.robot.0, touch.solid.as_u32());
            met.extend([f64::from(robot), f64::from(solid)].map(T::lit));
            met.extend([when(collision.time), touch.speed]);
            met.extend(touch.point.iter().chain(touch.normal.iter()).copied());
        }
        for (sensor, reading) in &report.readings {
            read.extend([T::lit(f64::from(*sensor)), when(reading.time)]);
            read.extend([when(report.time)]);
            read.extend(numbers(&reading.value));
        }
        moved.push(run.simulation().fingerprint());
    }
    run.close_log().expect("there is room");
    let all = [fold_bits(moved.into_iter()), fold(&met), fold(&read)];
    (all, log.taken())
}

/// Keeps a log for whoever looks for the step at which two systems part.
fn keep(log: &[u8], name: &str) -> std::io::Result<PathBuf> {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join("whole_runs");
    std::fs::create_dir_all(&folder)?;
    let path = folder.join(name);
    std::fs::write(&path, log)?;
    Ok(path)
}

#[test]
fn whole_runs_give_the_stored_numbers() {
    let (mut found, mut more) = (Vec::new(), String::new());
    for (name, parts, text) in [
        ("route", ["route moved", "route met", "route read"], ROUTE),
        (
            "everything",
            ["everything moved", "everything met", "everything read"],
            EVERYTHING,
        ),
    ] {
        let ((single, short), (double, long)) = (played::<f32>(text), played::<f64>(text));
        let numbers = single.into_iter().zip(double);
        let rows = parts.into_iter().zip(numbers);
        let rows: Vec<_> = rows
            .map(|(part, (single, double))| (part, single, double))
            .collect();
        if rows.iter().any(|row| !STORED.contains(row)) {
            for (log, number) in [(short, "f32"), (long, "f64")] {
                more += &match keep(&log, &format!("{name}-{number}.tjlog")) {
                    Ok(path) => format!("    just run --again {}\n", path.display()),
                    Err(error) => format!("    (no log of {name} in {number}: {error})\n"),
                };
            }
        }
        found.extend(rows);
    }
    let more =
        format!("On a system that gives the stored numbers, these say where they part:\n{more}");
    hold(&found, STORED, &more);
}

/// The words that a file can have where this one has such a part. The error
/// about a word that it cannot have lists them, so a new one is known here.
fn words(part: &str) -> BTreeSet<String> {
    let text = EVERYTHING.replacen(part, &part.replace(char::is_alphabetic, "x"), 1);
    let error = Scenario::<f64>::from_toml(&text).expect_err("there is no such word");
    let error = error.to_string();
    // Each stands between two backticks, and the first is the one that is not.
    let words: BTreeSet<_> = error
        .split('`')
        .skip(3)
        .step_by(2)
        .map(String::from)
        .collect();
    assert!(words.len() > 1, "{error}");
    words
}

/// The names of the kinds of some things, which are the keys of their tables.
fn kinds<'a>(things: impl IntoIterator<Item = &'a Value>) -> BTreeSet<String> {
    let names = things.into_iter().flat_map(|thing| match thing {
        Value::String(name) => vec![name.clone()],
        Value::Table(table) => table.keys().cloned().collect(),
        other => panic!("it is no kind: {other}"),
    });
    names.collect()
}

/// A list of tables, or none.
fn list<'a>(table: &'a Value, name: &str) -> &'a [Value] {
    table
        .get(name)
        .and_then(Value::as_array)
        .map_or(&[], Vec::as_slice)
}

#[test]
fn the_second_run_has_every_kind_there_is() {
    let file = Value::Table(EVERYTHING.parse().expect("it is TOML"));
    let solids = list(&file["world"], "solids");
    let robots = list(&file, "robots");
    assert_eq!(
        kinds(solids.iter().map(|solid| &solid["shape"])),
        words("sphere = {")
    );
    assert_eq!(
        kinds(robots.iter().map(|robot| &robot["model"])),
        words("diff_drive = {")
    );
    let orders = list(&file, "script").iter().map(|cue| &cue["order"]);
    assert_eq!(kinds(orders), words("\"stop\""));

    let sensors = words("imu = {");
    for robot in robots {
        let its = list(robot, "sensors")
            .iter()
            .map(|sensor| &sensor["sensor"]);
        assert_eq!(kinds(its), sensors, "{}", robot["name"]);
    }
    // One sensor of each kind or another has each of the faults.
    let all = || robots.iter().flat_map(|robot| list(robot, "sensors"));
    for kind in sensors {
        let its = all().filter(|sensor| sensor["sensor"].get(&kind).is_some());
        let faults = its.filter_map(|sensor| sensor.get("faults"));
        assert_eq!(kinds(faults), words("jitter = "), "{kind}");
    }
    let outages = all().filter_map(|sensor| sensor["sensor"].get("gps"));
    let outages = outages.flat_map(|gps| list(gps, "outages"));
    assert_eq!(kinds(outages), words("during = {"));
}

/// What the file has is no use if nothing comes of it.
#[test]
fn all_of_it_happens_in_the_second_run() {
    fn check<T: Float>() {
        let scenario = Scenario::<T>::from_toml(EVERYTHING).expect("it is a scenario");
        let mut run = Run::new(scenario.clone()).expect("it makes sense");
        let (mut into, mut who) = (BTreeSet::new(), BTreeSet::new());
        // When each reading came, and how late.
        let mut came = vec![Vec::new(); 12];
        while !run.is_over() {
            let report = run.step().expect("nothing goes wrong");
            for collision in &report.collisions {
                who.insert(collision.robot.0);
                into.insert(
                    match scenario.world.solids[collision.touch.solid.as_u32() as usize].shape {
                        Shape::Box { .. } => "box",
                        Shape::Sphere { .. } => "sphere",
                        Shape::Cylinder { .. } => "cylinder",
                        Shape::Capsule { .. } => "capsule",
                    },
                );
            }
            for (sensor, reading) in &report.readings {
                came[usize::from(*sensor)].push((report.time, report.time - reading.time));
            }
        }
        let verdict = run.verdict();
        assert!(verdict.passed(), "{verdict}");
        assert_eq!((into.len(), who.len()), (4, 3), "{into:?} {who:?}");

        let sensors = scenario.robots.iter().flat_map(|robot| &robot.sensors);
        for (i, (sensor, came)) in sensors.zip(&came).enumerate() {
            let (count, all) = (came.len(), (12.0 * sensor.hz) as usize);
            let late: BTreeSet<_> = came.iter().map(|(_, late)| *late).collect();
            let told = format!("{i}: {count} of {all}, late by {late:?}");
            let is_late = late.iter().any(|late| *late > Duration::ZERO);
            match i / 4 {
                0 => assert!(!is_late, "{told}"),
                1 => assert!(is_late && late.len() > 2, "{told}"),
                _ => assert!(!is_late && count < all && count > all / 2, "{told}"),
            }
        }
        // The rover's has none for a second, and the car's none in a place.
        let longest = |came: &[(Time, Duration)]| {
            let gaps = came.windows(2).map(|two| two[1].0 - two[0].0);
            gaps.max().expect("there are some")
        };
        assert!(longest(&came[2]) > millis(1000) && longest(&came[6]) > millis(900));
    }
    check::<f32>();
    check::<f64>();
}
