//! Scenario files, scripts, pass conditions and logs.
use std::io::{Cursor, Write};
use std::sync::{Arc, Mutex};
use thunderjaw_core::*;
use thunderjaw_sim::{Error, *};
use thunderjaw_sim_check::everything;

const ROUTE: &str = r#"
format = 1
seed = 7
duration = 8.0

[world]
solids = [
    { shape = { box = { size = [4.0, 0.2, 1.0] } }, at = { x = 2.0, y = 1.5, z = 0.5 } },
]

[[robots]]
name = "rover"
model = { diff_drive = {} }

[[robots.sensors]]
name = "lidar"
hz = 10.0
at = { x = 0.1, z = 0.3 }
sensor = { lidar2 = { beams = 181 } }

[[script]]
time = 0.0
robot = "rover"
order = { velocity = { forward = 0.5 } }

[[script]]
time = 6.0
robot = "rover"
order = "stop"

[[pass]]
name = "gets there"
measure = { distance = { robot = "rover", to = [3.0, 0.0, 0.0] } }
at_most = 0.05

[[pass]]
name = "touches nothing"
measure = { collisions = { robot = "rover" } }
at_most = 0.0
"#;

/// A place to write to that the test can look into afterwards.
#[derive(Clone, Default)]
struct Shared(Arc<Mutex<Vec<u8>>>);

impl Write for Shared {
    fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> { self.0.lock().unwrap().write(bytes) }
    fn flush(&mut self) -> std::io::Result<()> { Ok(()) }
}

impl Shared {
    fn bytes(&self) -> Vec<u8> { self.0.lock().unwrap().clone() }
}

fn log<T: Float>(scenario: &Scenario<T>, keep: Keep) -> (Vec<u8>, Verdict<T>) {
    let to = Shared::default();
    let mut run = Run::new(scenario.clone()).unwrap();
    run.record(to.clone(), keep).unwrap();
    let verdict = run.finish().unwrap();
    (to.bytes(), verdict)
}

fn open<T: Float>(bytes: &[u8]) -> Replay<Cursor<Vec<u8>>, T> { Replay::open(Cursor::new(bytes.to_vec())).unwrap() }

#[test]
fn a_route_passes() {
    let scenario = Scenario::<f64>::from_toml(ROUTE).unwrap();
    let verdict = Run::new(scenario.clone()).unwrap().finish().unwrap();
    println!("{verdict}");
    assert!(verdict.passed());
    assert_eq!(verdict.results[0].time, Time::from_nanos(8_000_000_000));
    // Left out in the file, so the defaults.
    assert_eq!(scenario.step, Duration::from_millis(2));
    // A limit it cannot keep.
    let mut strict = scenario;
    strict.pass[0].measure = Measure::Distance { robot: "rover".into(), to: Point3::new(3.1, 0.0, 0.0) };
    let verdict = Run::new(strict).unwrap().finish().unwrap();
    assert!(!verdict.passed() && verdict.results[1].passed && verdict.results[0].margin.unwrap() < 0.0);
}

fn round_trip<T: Float>() {
    let built = everything::<T>();
    let text = built.to_toml().unwrap();
    let loaded = Scenario::<T>::from_toml(&text).unwrap();
    assert_eq!(built, loaded, "{text}");
    assert_eq!(text, loaded.to_toml().unwrap());
    let ((a, _), (b, _)) = (log(&built, Keep::default()), log(&loaded, Keep::default()));
    assert!(a == b, "the logs differ");
    println!("{} bytes of TOML, {} bytes of log for {:?}", text.len(), a.len(), built.duration);
    assert_eq!(open::<T>(&a).rerun().unwrap(), None);
    assert_eq!(open::<T>(&a).compare(&mut open(&b)).unwrap(), None);
}

#[test]
fn built_in_code_or_loaded_is_the_same_run_f64() { round_trip::<f64>(); }
#[test]
fn built_in_code_or_loaded_is_the_same_run_f32() { round_trip::<f32>(); }

#[test]
fn mistakes_are_told_with_their_line() {
    let wrong = |from: &str, to: &str| {
        assert!(ROUTE.contains(from));
        let error = Scenario::<f64>::from_toml(&ROUTE.replacen(from, to, 1)).unwrap_err().to_string();
        println!("{error}\n---");
        error
    };
    assert!(wrong("beams = 181", "beems = 181").contains("line 19"));
    assert!(wrong("diff_drive", "tank").contains("line 13"));
    assert!(wrong("forward = 0.5", "forwards = 0.5").contains("line 24"));
    assert!(wrong("hz = 10.0", "").contains("hz"));
    assert!(wrong("at_most = 0.05", "at_most = \"near\"").contains("at_most"));
    assert!(wrong("format = 1\n", "").contains("format"));
    let newer = Scenario::<f64>::from_toml("format = 9\nweather = \"rain\"").unwrap_err();
    assert!(matches!(newer, Error::TooNew { found: 9, known: 1 }));
    // Names are checked before the first step.
    let run = |from: &str, to: &str| Run::new(Scenario::<f64>::from_toml(&ROUTE.replacen(from, to, 1)).unwrap()).map(|_| ());
    assert!(matches!(run("robot = \"rover\"\norder = \"stop\"", "robot = \"rovr\"\norder = \"stop\""), Err(Error::NoSuchName(_))));
    assert!(matches!(run("robot = \"rover\", to", "robot = \"rovr\", to"), Err(Error::NoSuchName(_))));
}

#[test]
fn cues_act_on_the_step_that_begins_with_them() {
    let mut run = Run::new(Scenario::<f64>::from_toml(ROUTE).unwrap()).unwrap();
    let mut told = vec![];
    while !run.done() {
        let report = run.step().unwrap();
        told.extend(report.orders.iter().map(|(_, order)| (report.time, order.clone())));
    }
    assert_eq!(told.len(), 2);
    assert_eq!((told[0].0, told[1].0), (Time::from_nanos(2_000_000), Time::from_nanos(6_002_000_000)));
    assert_eq!(told[1].1, Action::Stop);
}

#[test]
fn goals_wait_for_a_navigator() {
    let mut scenario = Scenario::<f64>::from_toml(ROUTE).unwrap();
    scenario.script.truncate(1);
    let place = At::new(3.0, 0.0, 1.5);
    let goal = Action::Goal(place.transform());
    scenario.cue(Duration::from_millis(1000), "rover", Order::Goal(place));
    let again = Scenario::from_toml(&scenario.to_toml().unwrap()).unwrap();
    assert_eq!(scenario, again);
    assert!(matches!(Run::new(scenario.clone()).unwrap().finish(), Err(Error::NeedsNavigator)));
    let mut run = Run::new(scenario).unwrap();
    let rover = run.simulation().find_robot("rover").unwrap();
    let mut asked = vec![];
    while !run.done() {
        let report = run.step().unwrap();
        if report.asked.is_empty() { continue }
        asked.extend(report.asked.clone());
        run.send(rover, Action::Stop).unwrap(); // where a navigator would plan
    }
    assert_eq!(asked, vec![(rover, goal)]);
}

#[test]
fn checks_keep_the_moment_that_decides() {
    let mut scenario = Scenario::<f64>::from_toml(ROUTE).unwrap();
    let near = |name: &str, when, at_least, at_most, x| Check {
        name: name.into(),
        measure: Measure::Distance { robot: "rover".into(), to: Point3::new(x, 0.0, 0.0) },
        at_least, at_most, when, because: None,
    };
    let note = |name: &str| Check { name: name.into(), measure: Measure::Note(name.into()), at_least: None, at_most: Some(1.0), when: When::Always, because: Some("made up".into()) };
    scenario.pass = vec![
        near("passes 1.5 m", When::Once, None, Some(0.01), 1.5),
        near("never far from 1.5 m", When::Always, None, Some(1.6), 1.5),
        near("keeps off 1.5 m", When::Always, Some(0.2), None, 1.5),
        note("error"), note("never given"),
    ];
    let mut run = Run::new(scenario).unwrap();
    while !run.done() {
        run.step().unwrap();
        let x = run.simulation().robot(RobotId(0)).unwrap().state().pose.translation.x;
        run.note("error", x / 4.0).unwrap();
    }
    let verdict = run.verdict().unwrap();
    println!("{verdict}");
    assert_eq!(verdict.results.iter().map(|r| r.passed).collect::<Vec<_>>(), [true, true, false, true, false]);
    assert_eq!(verdict.results[4].value, None);
    assert!(verdict.results[2].value.unwrap() < 0.01);
}

#[test]
fn bumps_count_against_a_run() {
    let mut scenario = Scenario::<f64>::from_toml(ROUTE).unwrap();
    scenario.world.add(Shape::Box { size: Vector3::new(0.2, 1.0, 1.0) }, At { x: 2.0, z: 0.5, ..At::default() });
    let verdict = Run::new(scenario).unwrap().finish().unwrap();
    assert_eq!(verdict.results.iter().map(|r| r.passed).collect::<Vec<_>>(), [false, false]);
    assert_eq!(verdict.results[1].value, Some(1.0));
}

#[test]
fn a_log_gives_back_the_same_reports() {
    let scenario = everything::<f64>();
    let to = Shared::default();
    let mut run = Run::new(scenario.clone()).unwrap();
    run.record(to.clone(), Keep::default()).unwrap();
    let mut live = vec![];
    while !run.done() {
        live.push(run.step().unwrap().clone());
        if live.len() % 100 == 0 {
            run.note("steps", live.len() as f64).unwrap();
        }
    }
    run.verdict().unwrap();
    let mut replay = open::<f64>(&to.bytes());
    assert_eq!(replay.header().scenario.as_ref(), Some(&scenario));
    let text = |report: &Report| format!("{report:?}"); // a lost beam is NaN, which equals nothing
    let (mut count, mut notes, mut truths) = (0, 0, 0);
    while let Some(entry) = replay.step().unwrap() {
        assert!(text(&entry.report) == text(&live[count]), "step {count}");
        count += 1;
        notes += entry.notes.iter().filter(|(name, value)| name == "steps" && *value == count as f64).count();
        truths += usize::from(entry.truth.is_some());
    }
    assert_eq!((count, notes), (live.len(), live.len() / 100));
    assert_eq!(truths, 1 + live.len() / 10); // the first, then every 20 ms of 2 ms steps

    // Seeking lands on the same steps as reading from the start.
    for wanted in [0, 1, 499, 500, 501, 1234, count - 1] {
        replay.seek(live[wanted].time).unwrap();
        let entry = replay.step().unwrap().unwrap();
        assert_eq!(entry.report.time, live[wanted].time);
        assert!(text(&entry.report) == text(&live[wanted]));
    }
    replay.seek(live[count - 1].time + Duration::from_millis(1)).unwrap();
    assert!(replay.step().unwrap().is_none());
}

#[test]
fn the_smallest_log_still_runs_again() {
    let scenario = everything::<f64>();
    let (small, _) = log(&scenario, Keep { truth_every: Duration::from_millis(1_000_000), readings: false });
    let (usual, _) = log(&scenario, Keep::default());
    let (all, _) = log(&scenario, Keep { truth_every: Duration::ZERO, readings: true });
    println!("small {} usual {} all {}", small.len(), usual.len(), all.len());
    assert!(small.len() * 5 < usual.len());
    assert_eq!(open::<f64>(&small).rerun().unwrap(), None);
    assert_eq!(open::<f64>(&small).compare(&mut open(&usual)).unwrap(), None);
}

#[test]
fn outside_orders_and_faults_are_in_the_log() {
    let to = Shared::default();
    let mut run = Run::new(everything::<f64>()).unwrap();
    run.record(to.clone(), Keep::default()).unwrap();
    let rover = run.simulation().find_robot("rover").unwrap();
    let mut step = 0;
    while !run.done() {
        step += 1;
        if step % 300 == 0 {
            run.send(rover, Action::Velocity(VelocityCommand { forward: 0.2, turn: 0.5, ..Default::default() })).unwrap();
        }
        if step == 700 { run.simulation_mut().switch_faults(false); }
        if step == 900 { run.simulation_mut().switch_faults(true); }
        run.step().unwrap();
    }
    run.verdict().unwrap();
    let mut driven = open::<f64>(&to.bytes());
    assert_eq!(driven.rerun().unwrap(), None);
    let (left, _) = log(&everything::<f64>(), Keep::default());
    let parted = driven.compare(&mut open(&left)).unwrap().unwrap();
    assert_eq!(parted, Difference { time: Time::from_nanos(600_000_000), what: What::Orders });
}

#[test]
fn another_build_is_found_out() {
    // The nearest thing to a changed build: a log whose scenario has one number changed.
    let scenario = everything::<f64>();
    let (log, _) = log(&scenario, Keep::default());
    let edit = |from: &str, to: &str| {
        let at = log.windows(from.len()).position(|w| w == from.as_bytes()).unwrap();
        let mut log = log.clone();
        log[at..at + from.len()].copy_from_slice(to.as_bytes());
        open::<f64>(&log).rerun().unwrap()
    };
    let noise = edit("range_noise = 0.1", "range_noise = 0.2");
    assert!(matches!(noise, Some(Difference { what: What::Readings, .. })), "{noise:?}");
    let base = edit("acceleration = 2.0", "acceleration = 1.5");
    assert!(matches!(base, Some(Difference { what: What::Truth, .. })), "{base:?}");
    let world = edit("crates = 20", "crates = 21");
    assert!(matches!(world, Some(Difference { what: What::World, .. })), "{world:?}");
}

#[test]
fn cut_off_and_damaged_logs() {
    let (log, _) = log(&everything::<f64>(), Keep::default());
    let count = |bytes: &[u8]| {
        let (mut replay, mut n) = (open::<f64>(bytes), 0);
        while replay.step().unwrap().is_some() { n += 1 }
        n
    };
    let whole = count(&log);
    let header = u32::from_le_bytes(log[9..13].try_into().unwrap()) as usize + 13;
    let mut seen = vec![];
    for tenth in 1..10 {
        let cut = header + (log.len() - header) * tenth / 10;
        match Replay::<_, f64>::open(Cursor::new(log[..cut].to_vec())) {
            Ok(_) => seen.push(count(&log[..cut])),
            Err(error) => panic!("{error:?}"),
        }
    }
    println!("{whole} steps, cut: {seen:?}");
    assert!(seen.is_sorted() && seen.iter().all(|n| *n < whole && (*n == 0 || (n + 1) % 500 == 0)));
    assert_eq!(count(&log[..log.len() - 1]), whole); // only the index is lost

    let mut damaged = log.clone();
    damaged[log.len() / 2] ^= 1;
    let mut replay = open::<f64>(&damaged);
    let error = loop { if let Err(error) = replay.step() { break error } };
    assert!(matches!(error, Error::Damaged { .. }));
    assert!(matches!(Replay::<_, f64>::open(Cursor::new(b"PNG".to_vec())), Err(Error::NotALog)));
    assert!(matches!(Replay::<_, f32>::open(Cursor::new(log.clone())), Err(Error::OtherNumber { .. })));
    let mut newer = log.clone();
    newer[5] = 9;
    assert!(matches!(Replay::<_, f64>::open(Cursor::new(newer)), Err(Error::TooNew { found: 9, .. })));
}

/// A sensor that no file can hold.
struct Height;
impl<T: Float> Sensor<T> for Height {
    type State = ();
    type Output = Vec<T>;
    fn sense(&self, _: &mut (), scene: &Scene<'_, T>, _: &mut Rng, _: Option<&mut Rng>) -> thunderjaw_sim::Result<Option<Vec<T>>> {
        Ok(Some(vec![scene.pose().translation.z]))
    }
}

#[test]
fn a_sensor_of_ones_own() {
    let to = Shared::default();
    let mut run = Run::new(everything::<f64>()).unwrap();
    let rover = run.simulation().find_robot("rover").unwrap();
    run.simulation_mut().mount(rover, "height", Transform3::from_translation(0.0, 0.0, 0.5), 10.0, Height).unwrap();
    let lidar = run.simulation().find_sensor::<LaserScan>("rover/lidar").unwrap();
    assert!(matches!(run.simulation().find_sensor::<Odometry>("rover/lidar"), Err(Error::GivesSomethingElse(_))));
    assert!(matches!(run.simulation().find_sensor::<Odometry>("rover/lidr"), Err(Error::NoSuchName(_))));
    run.record(to.clone(), Keep::default()).unwrap();
    assert!(matches!(run.simulation_mut().add_robot("late", Kinematic::new(Omni::default(), Transform3::identity())), Err(Error::Recording)));
    let mut scans = 0;
    while !run.done() { scans += run.advance(Duration::from_millis(20)).unwrap().readings_of(lidar).count(); }
    run.verdict().unwrap();
    let mut replay = open::<f64>(&to.bytes());
    assert_eq!(replay.header().sensors.last().unwrap(), "rover/height");
    assert_eq!(replay.rerun().unwrap(), None);
    replay.seek(Time::ZERO).unwrap();
    let mut again = 0;
    while let Some(entry) = replay.step().unwrap() { again += entry.report.readings_of(lidar).count(); }
    assert_eq!(scans, again);
}

#[test]
fn a_log_without_a_scenario() {
    let mut s = Simulation::<f64>::new(World::new(), Duration::from_millis(2), 1);
    let r = s.add_robot("rover", Kinematic::new(DiffDrive::default(), Transform3::identity())).unwrap();
    let to = Shared::default();
    s.record(to.clone(), Keep::default()).unwrap();
    s.send(r, Action::Velocity(VelocityCommand { forward: 0.5, ..Default::default() })).unwrap();
    s.run(Duration::from_millis(1500)).unwrap();
    s.stop_recording().unwrap();
    let mut replay = open::<f64>(&to.bytes());
    assert!(matches!(replay.rerun(), Err(Error::NoScenario)));
    replay.seek(Time::from_nanos(1_400_000_000)).unwrap();
    assert!(replay.step().unwrap().unwrap().truth.is_some());
}
