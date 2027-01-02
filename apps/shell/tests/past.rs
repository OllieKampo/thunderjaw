//! Runs that are played back, held to what somebody saw who watched them.

mod common;

use std::fs;
use std::io::Cursor;
use std::path::{Path, PathBuf};
use std::time::Instant;

use common::{ROVER, advance, arrive, go, open, run_alone, scenario, steps, tell};
use thunderjaw_core::{ClockCommand, Duration, Float, Point3, Rng, RobotId, Time, Transform3};
use thunderjaw_shell::{
    Driver, Ending, Event, File, Frame, Jump, Library, List, Live, Mark, Moving, Outcome, Past,
    Read, Scan, Show, State, Written,
};
use thunderjaw_sim::{Keep, Lidar2, Recorder, Replay, RobotSpec, Run, Scenario, Simulation, World};

const STEP: Duration = Duration::from_millis(2);
const EXAMPLES: [&str; 4] = [
    "route.toml",
    "everything.toml",
    "late_lidar.toml",
    "parking.toml",
];

/// What somebody sees at a moment.
struct Seen {
    robots: Vec<Moving>,
    sensors: Vec<Option<Read>>,
    events: Vec<Event>,
    poses: Vec<Transform3>,
    scans: Vec<Scan>,
    paths: Vec<Vec<Point3<f64>>>,
}

fn seen(frame: &Frame) -> Seen {
    let values = frame.values.clone();
    Seen {
        robots: values.robots,
        sensors: values.sensors,
        events: values.events,
        poses: frame.robots.clone(),
        scans: frame.scans.iter().copied().cloned().collect(),
        paths: frame.paths.iter().map(|path| path.to_vec()).collect(),
    }
}

/// A run to its end, and what was seen after each step.
fn watched(name: &str) -> (Live, Vec<Seen>) {
    let mut live = open(name);
    live.tell(&thunderjaw_core::Command::Clock(ClockCommand::Pause))
        .unwrap();
    let mut all = vec![seen(&live.frame(0))];
    while !live.has_ended() {
        advance(&mut live, 1);
        all.push(seen(&live.frame(0)));
    }
    (live, all)
}

/// The same without anybody who looks.
fn played(name: &str) -> Live {
    let mut live = open(name);
    live.play_to_end();
    arrive(&mut live);
    live
}

/// The same run from its start, where it stands still.
fn past(live: &Live) -> Past {
    let mut past = Past::new(live.written()).unwrap();
    past.jump(Jump::To(0));
    assert_eq!(step(&mut past), 0);
    past
}

fn step(past: &mut Past) -> i64 {
    past.frame(0).values.step as i64
}

fn state(past: &mut Past) -> State {
    past.frame(0).values.state
}

#[test]
fn at_every_step_it_shows_what_the_live_run_showed() {
    for name in EXAMPLES {
        let (live, all) = watched(name);
        let mut past = past(&live);
        past.pace(ClockCommand::Resume).unwrap();
        let mut furthest: f64 = 0.0;
        for (number, then) in all.iter().enumerate() {
            let now = seen(&past.frame(0));
            let about = format!("{name}, step {number}");
            assert_eq!(now.sensors, then.sensors, "{about}");
            assert_eq!(now.events, then.events, "{about}");
            // The log has the places every 20 ms.
            if number % 10 == 0 {
                assert_eq!(now.robots, then.robots, "{about}");
                assert_eq!(now.poses, then.poses, "{about}");
            }
            for (now, then) in now.robots.iter().zip(&then.robots) {
                assert_eq!(now.order, then.order, "{about}");
                assert_eq!(now.since, then.since, "{about}");
                assert_eq!(now.collisions, then.collisions, "{about}");
            }
            let poses = now.poses.iter().zip(&then.poses);
            let off = poses.map(|(now, then)| (now.translation - then.translation).norm());
            // Where a lidar was that measured in between.
            assert_eq!(now.scans.len(), then.scans.len(), "{about}");
            let scans = now.scans.iter().zip(&then.scans);
            let scans = scans.map(|(now, then)| (now.from - then.from).norm());
            furthest = off.chain(scans).fold(furthest, Float::larger);
            past.pass(STEP);
            // The way so far has places from in between.
            if number % 97 == 0 || number == all.len() - 1 {
                for (now, then) in now.paths.iter().zip(&then.paths) {
                    // One may have its next point a step before the other.
                    assert!(now.len().abs_diff(then.len()) <= 1, "{about}");
                    let off = now.iter().zip(then).map(|(now, then)| (now - then).norm());
                    furthest = off.fold(furthest, Float::larger);
                }
            }
        }
        assert!(furthest <= 0.005, "{name}: {furthest} m");
        assert_eq!(state(&mut past), State::Paused);
    }
}

#[test]
fn a_moment_is_the_same_however_somebody_comes_there() {
    for name in EXAMPLES {
        let live = played(name);
        let mut past = past(&live);
        let last = steps(&live);
        let mut walked = Vec::new();
        loop {
            walked.push(past.frame(7).pack());
            let before = step(&mut past);
            past.jump(Jump::By(1));
            if step(&mut past) == before {
                break;
            }
        }
        assert_eq!(walked.len() as i64, last / 10 + 1);
        let mut random = Rng::new(5);
        for _ in 0..50 {
            let to = random.below(last as u64) as i64;
            past.jump(Jump::To(to));
            // The first saved one from there on.
            let stop = (to + 9) / 10;
            assert_eq!(step(&mut past), 10 * stop, "{name}, to {to}");
            assert!(
                past.frame(7).pack() == walked[stop as usize],
                "{name}, {to}"
            );
            // And on from there.
            let by = random.below(9) as i64 - 4;
            past.jump(Jump::By(by));
            let stop = (stop + by).clamp(0, last / 10);
            assert!(
                past.frame(7).pack() == walked[stop as usize],
                "{name}, {to}"
            );
        }
        for (jump, stop) in [
            (Jump::To(i64::MIN), 0),
            (Jump::To(i64::MAX), last / 10),
            (Jump::By(i64::MIN), 0),
            (Jump::By(i64::MAX), last / 10),
        ] {
            past.jump(jump);
            assert_eq!(step(&mut past), 10 * stop, "{jump:?}");
        }
    }
}

#[test]
fn time_passes_as_it_is_told_and_stands_still_only_where_the_log_has_the_places() {
    let live = played("late_lidar.toml");
    let mut past = past(&live);
    past.pace(ClockCommand::Resume).unwrap();
    past.pass(STEP * 7);
    assert_eq!((step(&mut past), state(&mut past)), (7, State::Running));
    past.pace(ClockCommand::Pause).unwrap();
    assert_eq!((step(&mut past), state(&mut past)), (10, State::Paused));
    past.changed();
    past.pass(STEP * 50);
    assert_eq!(step(&mut past), 10);
    assert!(!past.changed());

    // One that is told to go by moments stops.
    past.pace(ClockCommand::Resume).unwrap();
    past.pass(STEP * 3);
    past.jump(Jump::By(-1));
    assert_eq!((step(&mut past), state(&mut past)), (10, State::Paused));
    // Time goes on after any other jump.
    past.pace(ClockCommand::Resume).unwrap();
    past.pace(ClockCommand::Speed(10.0)).unwrap();
    past.jump(Jump::To(5_000));
    assert_eq!(state(&mut past), State::Running);
    past.pass(Duration::from_millis(100));
    assert_eq!(step(&mut past), 5_500);

    // At the end it stops, and begins again from the start.
    past.jump(Jump::To(8_990));
    past.pass(Duration::from_millis(100));
    assert_eq!((step(&mut past), state(&mut past)), (9_000, State::Paused));
    past.pace(ClockCommand::Resume).unwrap();
    assert_eq!((step(&mut past), state(&mut past)), (0, State::Running));
    let wrong = past.pace(ClockCommand::Speed(-1.0));
    assert!(wrong.is_err());
    assert_eq!(past.frame(0).values.speed, 10.0);
}

#[test]
fn the_run_somebody_watches_is_played_back_up_to_its_last_step() {
    let mut random = Rng::new(3);
    for extra in [3, 8] {
        let mut live = open("everything.toml");
        live.tell(&thunderjaw_core::Command::Clock(ClockCommand::Pause))
            .unwrap();
        live.hand_over(ROVER, Driver::Person).unwrap();
        for _ in 0..4 {
            advance(&mut live, 1 + random.below(600));
            tell(&mut live, ROVER, go(random.uniform::<f64>() - 0.5, 0.4));
        }
        arrive(&mut live);
        // Where a log alone does not have the places.
        let extra = (extra - steps(&live)).rem_euclid(10);
        advance(&mut live, extra as u64);
        let (now, then) = (steps(&live), seen(&live.frame(0)));
        let (log, print) = (live.tape().bytes(), live.run().simulation().fingerprint());

        let mut past = Past::new(live.written()).unwrap();
        // It stands where the other one does.
        assert_eq!((step(&mut past), state(&mut past)), (now, State::Paused));
        let there = seen(&past.frame(0));
        assert_eq!(there.sensors, then.sensors);
        assert_eq!(there.events, then.events);
        assert_eq!(there.robots, then.robots, "after {now} steps");
        assert_eq!(there.poses, then.poses);
        let recording = past.stage().recording.as_ref().unwrap();
        assert_eq!((recording.is, recording.steps), (Ending::Open, now));
        assert_eq!(recording.file, None);
        assert!(recording.results.is_empty());
        assert_eq!(past.stage().name, "everything");
        past.compare();
        past.wait_for_comparison();
        let found = past.frame(0).values.compared.unwrap();
        assert_eq!((found.is, found.step), (Outcome::Same, now));

        assert!(live.tape().bytes() == log);
        assert_eq!(live.run().simulation().fingerprint(), print);
        // And to its end, with the verdict.
        while !live.has_ended() {
            advance(&mut live, 1_000);
        }
        let past = Past::new(live.written()).unwrap();
        let recording = past.stage().recording.as_ref().unwrap();
        let verdict = live.run().verdict();
        let is = match verdict.passed() {
            true => Ending::Passed,
            false => Ending::Failed,
        };
        assert_eq!((recording.is, recording.steps), (is, steps(&live)));
        for (found, result) in recording.results.iter().zip(&verdict.results) {
            assert_eq!(found.passed, result.passed);
            assert_eq!(found.reason, result.reason());
        }
        assert_eq!(recording.results.len(), verdict.results.len());
    }
}

#[test]
fn what_a_sensor_reads_between_two_saved_places_is_drawn_close_by() {
    let mut scenario: Scenario = Scenario::load(scenario("route.toml")).unwrap();
    scenario.duration = Duration::from_millis(4_000);
    (scenario.script, scenario.pass) = (Vec::new(), Vec::new());
    for sensor in &mut scenario.robots[0].sensors {
        // Every 5 and every 25 steps, where the log has each tenth.
        sensor.hz = match &*sensor.name {
            "lidar" => 20.0,
            _ => 100.0,
        };
    }
    let mut live = Live::new("between", scenario).unwrap();
    live.tell(&thunderjaw_core::Command::Clock(ClockCommand::Pause))
        .unwrap();
    live.hand_over(ROVER, Driver::Person).unwrap();
    tell(&mut live, ROVER, go(0.3, 1.5));
    let mut all = vec![seen(&live.frame(0))];
    while !live.has_ended() {
        advance(&mut live, 1);
        all.push(seen(&live.frame(0)));
    }
    let mut past = past(&live);
    let (mut furthest, mut others) = (0.0, 0);
    for then in all.iter().step_by(10) {
        let now = seen(&past.frame(0));
        assert_eq!(now.sensors, then.sensors);
        for (now, then) in now.scans.iter().zip(&then.scans) {
            others += usize::from(now != then);
            let ends = now.hits.iter().zip(&then.hits);
            let off = ends.map(|(now, then)| (now - then).norm());
            furthest = off.fold(furthest, Float::larger);
        }
        past.jump(Jump::By(1));
    }
    assert!(others > 50 && furthest < 0.005, "{others}, {furthest} m");

    // How far a sensor is off is told only where that is known.
    live.plot(Some(ROVER)).unwrap();
    past.plot(Some(ROVER)).unwrap();
    let frame = live.frame(0);
    let recording = past.stage().recording.as_ref().unwrap();
    assert_eq!(recording.plots[2].name, "Off the true place");
    let (then, now) = (&frame.lines[4], &recording.lines[4]);
    assert_eq!((then.len(), now.len()), (400, 200));
    assert!(now.iter().all(|spot| then.contains(spot)));
}

/// A place for files that is empty.
fn folder(name: &str) -> PathBuf {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR"))
        .join("past")
        .join(name);
    _ = fs::remove_dir_all(&folder);
    fs::create_dir_all(&folder).unwrap();
    folder
}

#[test]
fn a_recording_opens_as_far_as_it_goes_or_says_why_not() {
    let place = folder("files");
    let recordings = place.join("recordings");
    fs::create_dir(&recordings).unwrap();
    let whole = common::log(Scenario::load(scenario("route.toml")).unwrap(), &[]);
    let (_, stopped) = run_alone(Scenario::load(scenario("route.toml")).unwrap(), &[], 1_234);
    let mut damaged = whole.clone();
    let middle = damaged.len() / 2;
    damaged[middle] ^= 1;
    // One that was cut off behind its last step, as it was being closed.
    let ends = |length: &usize| {
        let log: Result<Replay<_>, _> = Replay::open(Cursor::new(&stopped[..*length]));
        log.unwrap().ends() == Time::ZERO + STEP * 1_234
    };
    let closing = (stopped.len() - 600..stopped.len()).find(ends).unwrap();
    // Those of a program, with other numbers and with no scenario.
    let keep = Keep::default();
    let simulation = Simulation::<f32>::new(World::new(), STEP, 1).unwrap();
    let single = Recorder::new(Vec::new(), keep, &simulation, None).unwrap();
    let single = single.finish(None).unwrap();
    let simulation = Simulation::<f64>::new(World::new(), STEP, 1).unwrap();
    let program = Recorder::new(Vec::new(), keep, &simulation, None).unwrap();
    let program = program.finish(None).unwrap();
    for (name, log) in [
        ("whole", &whole[..]),
        ("stopped", &stopped),
        ("cut", &whole[..middle]),
        ("damaged", &damaged),
        ("none", b"no log"),
        ("single", &single),
        ("program", &program),
        ("closing", &stopped[..closing]),
    ] {
        fs::write(recordings.join(format!("{name}.tjlog")), log).unwrap();
    }
    let library = Library::new(place);
    let written = |name: &str, open: Option<&Path>| {
        let (list, name) = (List::Recordings, format!("{name}.tjlog"));
        library.written(&File { list, name }, open)
    };
    let end = |name: &str, open| {
        let mut past = Past::new(written(name, open).unwrap()).unwrap();
        // One that is opened plays from its start.
        assert_eq!((step(&mut past), state(&mut past)), (0, State::Running));
        past.jump(Jump::To(i64::MAX));
        let recording = past.stage().recording.clone().unwrap();
        assert_eq!(step(&mut past), recording.steps);
        let file = recordings.join(format!("{name}.tjlog"));
        assert_eq!(recording.file, Some(file.display().to_string()));
        assert_eq!(recording.length, recording.steps as f64 / 500.0);
        assert_eq!(recording.thunderjaw, env!("CARGO_PKG_VERSION"));
        assert_eq!(past.stage().name, name);
        (recording.is, recording.steps, recording.results.len())
    };
    assert_eq!(end("whole", None), (Ending::Passed, 8_000, 2));
    assert_eq!(end("stopped", None), (Ending::Stopped, 1_234, 0));
    let (is, steps, _) = end("cut", None);
    assert_eq!((is, steps % 500), (Ending::CutOff, 0));
    assert!((3_000..5_000).contains(&steps), "{steps}");
    // It ends at the last moment for which it has the places.
    assert_eq!(end("closing", None), (Ending::CutOff, 1_230, 0));
    // The same file while it is still written.
    let path = recordings.join("cut.tjlog");
    assert_eq!(end("cut", Some(&path)).0, Ending::Open);

    for (name, why) in [
        ("damaged", "was damaged"),
        ("none", "log"),
        ("single", "f32"),
        ("program", "scenario"),
        ("gone", "gone"),
    ] {
        let found = written(name, None).and_then(|written| {
            let refused = Past::new(written).err().expect("it is no recording");
            Err::<(), _>(refused.to_string())
        });
        let refused = found.unwrap_err();
        assert!(refused.contains(&format!("{name}.tjlog")), "{refused}");
        assert!(refused.contains(why), "{refused}");
    }
    let (list, name) = (List::Examples, "route.toml".to_owned());
    let refused = library.written(&File { list, name }, None);
    assert_eq!(refused.unwrap_err(), "route.toml is no recording");
}

#[test]
fn a_timeline_has_what_happened_at_the_first_moment_with_it() {
    let (live, all) = watched("everything.toml");
    let mut past = past(&live);
    let recording = past.stage().recording.clone().unwrap();
    let events = &all.last().unwrap().events;
    let count = |marks: &[Mark]| marks.iter().map(|mark| mark.count).sum::<usize>();
    assert!(recording.orders.len() > 3 && recording.collisions.len() > 1);
    let (orders, collisions) = (count(&recording.orders), count(&recording.collisions));
    assert_eq!(orders + collisions, events.len());
    for mark in recording.orders.iter().chain(&recording.collisions) {
        let is_it = |event: &Event| event.robot == mark.robot && event.time == mark.time;
        assert!(events.iter().any(is_it), "{mark:?}");
        past.jump(Jump::To(mark.step));
        let there = past.frame(0).values;
        assert_eq!(there.step as i64, mark.step);
        assert!(there.events.iter().any(is_it), "{mark:?}");
        past.jump(Jump::By(-1));
        let before = past.frame(0).values;
        assert!(
            !before.events.iter().any(is_it) || mark.step == 0,
            "{mark:?}"
        );
    }
    // The place of each order on the way.
    for (robot, about) in past.stage().robots.iter().enumerate() {
        let orders = recording.orders.iter().filter(|mark| mark.robot == robot);
        assert_eq!(about.marks.len(), orders.count());
        assert!(!about.route.is_empty());
    }
    for (result, check) in recording.results.iter().zip(&past.stage().checks) {
        let (time, step) = (result.time.unwrap(), result.step.unwrap());
        let after = step as f64 / 500.0 - time;
        assert!((0.0..0.02).contains(&after), "{}: {after}", check.name);
    }
}

#[test]
fn a_timeline_has_all_that_happens_in_one_step() {
    let mut scenario = Scenario::load(scenario("route.toml")).unwrap();
    let robot = scenario.robots[0].clone();
    // More than the log of the dock shows.
    scenario.robots = (0..60)
        .map(|number| RobotSpec {
            name: format!("robot{number}"),
            sensors: Vec::new(),
            ..robot.clone()
        })
        .collect();
    (scenario.script, scenario.pass) = (Vec::new(), Vec::new());
    // They all stand in one place, so they meet the wall together.
    let orders = (0..60).map(|robot| (5, RobotId(robot), go(1.0, 0.0)));
    let path = folder("many").join("many.tjlog");
    fs::write(&path, common::log(scenario, &orders.collect::<Vec<_>>())).unwrap();
    let mut past = Past::new(Written::in_file(&path, None)).unwrap();
    let recording = past.stage().recording.clone().unwrap();
    for (marks, what) in [
        (&recording.orders, "1 m/s"),
        (&recording.collisions, "ran into"),
    ] {
        let robots: Vec<_> = marks.iter().map(|mark| mark.robot).collect();
        assert!(robots.into_iter().eq(0..60), "{what}");
        assert!(marks.iter().all(|mark| mark.what.contains(what)));
        assert!(marks.iter().all(|mark| mark.time == marks[0].time));
    }
    past.jump(Jump::To(i64::MAX));
    let events = past.frame(0).values.events;
    assert!(events.iter().all(|event| event.what.contains("ran into")));
}

#[test]
fn a_timeline_stays_small_however_much_happened() {
    let scenario = Scenario::load(scenario("route.toml")).unwrap();
    // Somebody's program steers 50 times a second.
    let orders: Vec<_> = (0..780)
        .map(|number| (10 * number, ROVER, go(0.1, 0.001 * (number % 7) as f64)))
        .collect();
    let steers = common::log(scenario.clone(), &orders);
    let path = folder("small").join("steers.tjlog");
    fs::write(&path, steers).unwrap();
    let past = Past::new(Written::in_file(&path, None)).unwrap();
    let recording = past.stage().recording.as_ref().unwrap();
    // 16 s in thousandths are less than 20 ms, so each is there.
    let all = recording.orders.len();
    assert!(all >= 780, "{all}");

    let orders: Vec<_> = (0..7_800)
        .map(|number| (number, ROVER, go(0.1, 0.001 * (number % 7) as f64)))
        .collect();
    fs::write(&path, common::log(scenario, &orders)).unwrap();
    let past = Past::new(Written::in_file(&path, None)).unwrap();
    let recording = past.stage().recording.as_ref().unwrap();
    let few = recording.orders.len();
    assert!((800..=1_001).contains(&few), "{few}");
    let count: usize = recording.orders.iter().map(|mark| mark.count).sum();
    assert!(count >= 7_800, "{count}");
    assert_eq!(past.stage().robots[0].marks.len(), few);
}

#[test]
fn the_plots_are_of_the_whole_run_wherever_it_stands() {
    let mut live = played("route.toml");
    let mut past = past(&live);
    let plotted = |past: &Past| {
        let recording = past.stage().recording.clone().unwrap();
        (recording.plots, recording.lines)
    };
    assert!(plotted(&past).1.is_empty() && !past.has_new_stage());
    past.plot(Some(ROVER)).unwrap();
    // They go to the window once, and no frame has them.
    assert!(past.has_new_stage() && !past.has_new_stage());
    past.plot(Some(ROVER)).unwrap();
    past.jump(Jump::To(4_000));
    assert!(past.frame(0).lines.is_empty() && !past.has_new_stage());
    let (plots, lines) = plotted(&past);
    for line in &lines {
        assert!(line[line.len() - 1][0] > 15.9);
    }
    // The heights and the times are those that World ends with.
    live.plot(Some(ROVER)).unwrap();
    let end = live.frame(0).values.plots;
    assert_eq!(plots.len(), end.len());
    for (one, other) in plots.iter().zip(&end) {
        assert_eq!((one.name, &one.times), (other.name, &other.times));
        assert_eq!(one.heights, other.heights);
    }
    let count = 1;
    let robot = RobotId(1);
    let refused = past.plot(Some(robot));
    let expected = thunderjaw_sim::Error::NoSuchRobot { robot, count };
    assert_eq!(refused, Err(expected));
    past.plot(None).unwrap();
    assert!(past.has_new_stage() && plotted(&past).0.is_empty());
}

#[test]
fn a_recording_is_compared_with_a_new_run_and_with_another_log() {
    let place = folder("compare");
    let route = Scenario::load(scenario("route.toml")).unwrap();
    let write = |name: &str, log: &[u8]| {
        let path = place.join(name);
        fs::write(&path, log).unwrap();
        path
    };
    let one = write("one.tjlog", &common::log(route.clone(), &[]));
    let same = write("same.tjlog", &fs::read(&one).unwrap());
    let orders = [(3_001, ROVER, go(0.3, 0.0))];
    let other = write("other.tjlog", &common::log(route.clone(), &orders));
    let longer = Scenario {
        duration: route.duration + STEP,
        ..route.clone()
    };
    let longer = write("longer.tjlog", &common::log(longer, &[]));
    let none = write("none.tjlog", b"no log");

    let mut past = Past::new(Written::in_file(&one, None)).unwrap();
    let mut compare = |with: Option<&Path>| {
        match with {
            Some(path) => past.compare_with(path),
            None => past.compare(),
        }
        let busy = past.frame(0).values.compared.unwrap();
        assert!(past.wait_for_comparison() && past.changed());
        let found = past.frame(0).values.compared.unwrap();
        let named = with.map(|path| path.display().to_string());
        assert_eq!((&busy.with, &found.with), (&named, &named));
        found
    };
    for with in [None, Some(&*same)] {
        let found = compare(with);
        assert_eq!((found.is, found.step), (Outcome::Whole, 8_000));
        assert_eq!((found.time, found.why), (16.0, None));
    }
    let found = compare(Some(&other));
    // That is the first moment after step 3,002 at which time can stand still.
    assert_eq!((found.is, found.step), (Outcome::Different, 3_010));
    assert_eq!(found.time, 6.004);
    assert_eq!(found.why.unwrap(), "the robots are told something else");
    let found = compare(Some(&longer));
    assert_eq!((found.is, found.step), (Outcome::Different, 8_000));
    assert_eq!(found.time, 16.002);
    let found = compare(Some(&none));
    assert_eq!(found.is, Outcome::Failed);
    assert!(found.why.is_some());
}

#[test]
fn what_was_not_compared_is_told() {
    let scenario: Scenario = Scenario::load(scenario("route.toml")).unwrap();
    let mut simulation = scenario.build().unwrap();
    let (at, lidar) = (Transform3::identity(), Lidar2::default());
    simulation.mount(ROVER, "mine", at, 4.0, lidar).unwrap();
    let mut run = Run::with_simulation(scenario, simulation).unwrap();
    let path = folder("mine").join("mine.tjlog");
    let file = fs::File::create(&path).unwrap();
    run.record(file, Keep::default()).unwrap();
    run.finish().unwrap();
    drop(run);
    let mut past = Past::new(Written::in_file(&path, None)).unwrap();
    past.compare();
    assert!(past.wait_for_comparison());
    let found = past.frame(0).values.compared.unwrap();
    assert_eq!(found.is, Outcome::Whole);
    assert_eq!(found.left_out, ["rover/mine"]);
}

/// Prints how long a recording takes to open and a moment to be found.
#[test]
#[ignore = "it measures, and has to be built with --release"]
fn how_long_an_hour_takes() {
    let path = folder("long").join("long.tjlog");
    for (name, minutes) in [
        ("route.toml", 10),
        ("everything.toml", 10),
        ("route.toml", 60),
    ] {
        let mut scenario: Scenario = Scenario::load(scenario(name)).unwrap();
        scenario.duration = Duration::from_millis(60_000 * minutes);
        let mut run = Run::new(scenario).unwrap();
        let file = fs::File::create(&path).unwrap();
        run.record(file, Keep::default()).unwrap();
        run.finish().unwrap();
        drop(run);
        let before = Instant::now();
        let mut past = Past::new(Written::in_file(&path, None)).unwrap();
        let opened = before.elapsed();
        let mut random = Rng::new(1);
        let mut longest = std::time::Duration::ZERO;
        for number in 0..600 {
            let jump = match number % 2 {
                0 => Jump::To(random.below(30_000 * minutes as u64) as i64),
                _ => Jump::By(-1),
            };
            let before = Instant::now();
            past.jump(jump);
            past.frame(0).pack();
            longest = longest.max(before.elapsed());
        }
        println!("{name}, {minutes} min: opens in {opened:?}, a moment in {longest:?}");
    }
}
