//! A robot's own loop in lockstep with the simulator, and how its walk is judged.
#![cfg(feature = "dynamics")]
#[path = "../../thunderjaw-dynamics/tests/common.rs"]
mod common;
use common::Trot;
use std::io::Cursor;
use std::sync::{Arc, Mutex};
use thunderjaw_core::{Action, Duration, JointCommand, RobotId, Vector3, VelocityCommand};
use thunderjaw_dynamics::{ArticulatedBody, Gains, Scratch, State};
use thunderjaw_sim::*;

const MODEL: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../thunderjaw-dynamics/tests/models/quadruped.xml");

fn walker() -> Dynamic {
    let gains = Some(Gains { stiffness: 60.0, damping: 0.5 });
    Dynamic { posture: Some("stand".into()), gains, ..Dynamic::from_file(MODEL, &["own contact"]).unwrap() }
}

/// Six seconds on a flat floor, asked to go forward from the first second on.
fn scenario(robot: Dynamic, speed: f64) -> Scenario {
    let mut s = Scenario { duration: Duration::from_secs(6.0), ..Scenario::default() };
    let on = s.add_robot("walker", robot, At::default().raised(-0.013));
    on.mount("knees", JointEncoders { resolution: 0.001, velocity_noise: 0.01 }, 50.0, At::default());
    on.mount("imu", Imu::default(), 50.0, At::default());
    on.mount("feet", FootSwitches { threshold: 1.0 }, 50.0, At::default());
    s.cue(Duration::from_secs(1.0), "walker", Order::Velocity(VelocityCommand { forward: speed, ..VelocityCommand::default() }));
    s
}

/// The plain trot, at whatever speed it is asked for.
fn trotting() -> impl FnMut(&Senses) -> Result<JointCommand> + Send {
    let robot = walker().robot::<f64>(Default::default(), &[]).unwrap();
    let (body, stand): (ArticulatedBody, State) = (robot.machine.body().clone(), robot.motion().state.clone());
    let (mut trot, mut scratch) = (Trot::new(&body, &stand, 0.0), Scratch::default());
    let mut since = None;
    move |senses| {
        if senses.command.forward == 0.0 { return Ok(common::targets(&stand.positions)) }
        trot.speed = senses.command.forward;
        let begin = *since.get_or_insert(senses.time);
        Ok(trot.at((senses.time - begin).as_secs(), &body, &mut scratch))
    }
}

/// A file that can still be read after the run has it.
#[derive(Clone, Default)]
struct Shared(Arc<Mutex<Vec<u8>>>);
impl std::io::Write for Shared {
    fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> { self.0.lock().unwrap().write(bytes) }
    fn flush(&mut self) -> std::io::Result<()> { Ok(()) }
}
impl Shared { fn read(&self) -> Replay<Cursor<Vec<u8>>> { Replay::open(Cursor::new(self.0.lock().unwrap().clone())).unwrap() } }

fn walk(s: Scenario) -> (Verdict, GaitReport, Shared) {
    let (mut run, log) = (Run::new(s).unwrap(), Shared::default());
    run.record(log.clone(), Keep::default()).unwrap();
    let mut robot = Lockstep::new(run, "walker").unwrap();
    let verdict = robot.drive(&mut trotting()).unwrap();
    (verdict, robot.gait(), log)
}

fn expect(s: &mut Scenario, name: &str, measure: Measure, at_most: f64, when: When) {
    s.pass.push(Check { name: name.into(), measure, at_most: Some(at_most), at_least: None, when, because: None });
}

#[test]
fn a_plain_trot_keeps_its_speed_and_stands() {
    let mut s = scenario(walker(), 0.3);
    let robot = || "walker".to_owned();
    expect(&mut s, "speed", Measure::SpeedError { robot: robot() }, 0.06, When::AtEnd);
    expect(&mut s, "upright", Measure::Fallen { robot: robot() }, 0.0, When::Always);
    expect(&mut s, "motors", Measure::AtLimit { robot: robot() }, 0.2, When::AtEnd);
    let (verdict, gait, _) = walk(s);
    println!("{verdict}{gait:?}");
    assert!(verdict.passed() && gait.fall.is_none());
    assert_eq!(verdict.results[0].value, gait.speed_error);
    assert_eq!(verdict.results[2].value, Some(gait.busiest()));
    assert!(gait.speed_error.unwrap() > 0.005, "it is not that good");
}

#[test]
fn it_comes_out_the_same_however_slow_the_loop_is() {
    let (a, b) = (walk(scenario(walker(), 0.3)).2, {
        let (mut run, log) = (Run::new(scenario(walker(), 0.3)).unwrap(), Shared::default());
        run.record(log.clone(), Keep::default()).unwrap();
        let mut trot = trotting();
        Lockstep::new(run, "walker").unwrap().drive(&mut |senses: &Senses| {
            if senses.time.as_nanos() % 7 == 0 { std::thread::sleep(std::time::Duration::from_millis(3)) }
            trot(senses)
        }).unwrap();
        log
    });
    assert_eq!(a.read().compare(&mut b.read()).unwrap(), None);
    assert_eq!(a.read().rerun().unwrap(), None); // the orders are in the log, so it needs no loop
}

#[test]
fn a_log_run_again_shows_what_is_not_the_same_robot() {
    let (_, _, file) = walk(scenario(walker(), 0.3));
    let log = RobotLog::from_file(&mut file.read(), "walker").unwrap();
    assert_eq!(log.moments.len(), 299); // the first period has no order yet
    assert_eq!(log.moments[60].0.command.forward, 0.3);
    let again = |robot: Dynamic| log.again(&mut Lockstep::new(Run::new(scenario(robot, 0.3)).unwrap(), "walker").unwrap()).unwrap();
    let same = again(walker());
    assert_eq!((same.count, same.worst.2), (299, 0.0));
    assert!(same.positions.iter().chain(&same.velocities).all(|&off| off == 0.0));

    let soft = again(Dynamic { gains: Some(Gains { stiffness: 30.0, damping: 0.5 }), ..walker() });
    let loaded = again(Dynamic { load: Some(Load { mass: 0.5, at: [0.0, 0.0, 0.05], ..Load::default() }), ..walker() });
    println!("half the stiffness {:.4?}\nhalf a kilogram {:.4?}", soft.positions, loaded.positions);
    assert!(soft.worst.2 > 0.05 && loaded.worst.2 > 0.01 && loaded.positions[2] < soft.positions[2]);
}

#[test]
fn a_loop_keeps_its_own_log() {
    let mut trot = trotting();
    let mut kept = Kept::new(&mut trot);
    let file = Shared::default();
    let mut run = Run::new(scenario(walker(), 0.3)).unwrap();
    run.record(file.clone(), Keep::default()).unwrap();
    Lockstep::new(run, "walker").unwrap().drive(&mut kept).unwrap();
    same(&kept.log, &RobotLog::from_file(&mut file.read(), "walker").unwrap());
}

/// Without printing two whole logs if they are not.
fn same(a: &RobotLog, b: &RobotLog) {
    let first = a.moments.iter().zip(&b.moments).position(|(a, b)| a != b);
    if let Some(i) = first { panic!("moment {i}:\n{:?}\n{:?}", a.moments[i], b.moments[i]) }
    assert_eq!(a.moments.len(), b.moments.len());
}

#[test]
fn what_is_in_its_way_shows() {
    let gait = |s: Scenario| walk(s).1;
    let (fair, all) = (gait(scenario(walker(), 0.3)).speed_error.unwrap(), Duration::from_secs(6.0));

    // Ice in its way, and it slides on the spot.
    let mut ice = scenario(walker(), 0.3);
    ice.world.patches.push(Patch { center: [2.3, 0.0], size: [4.0, 2.0], yaw: 0.0, friction: 0.02 });
    let ice = gait(ice);
    assert!(ice.speed_error.unwrap() > 2.0 * fair, "{ice:?}, {fair}");

    // Pushed over sideways, it falls, and only then.
    let mut shoved = scenario(walker(), 0.3);
    shoved.duration = all;
    shoved.cue(Duration::from_secs(3.0), "walker", Order::Push(Shove { force: Vector3::new(0.0, 120.0, 0.0), time: Duration::from_millis(100), on: None }));
    let (when, how) = gait(shoved).fall.unwrap();
    assert!((3.0..4.5).contains(&(when.as_nanos() as f64 * 1e-9)) && how == Fall::Tipped, "{when:?} {how:?}");

    // Twice its weight on its back is more than its motors like.
    let load = Load { mass: 2.8, at: [0.0, 0.0, 0.05], ..Load::default() };
    let (light, heavy) = (gait(scenario(walker(), 0.3)), gait(scenario(Dynamic { load: Some(load), ..walker() }, 0.3)));
    assert!(heavy.busiest() > light.busiest() || heavy.fall.is_some(), "{light:?} {heavy:?}");

    // No motors at all, and it sinks to the floor without tipping.
    let mut limp = Lockstep::new(Run::new(scenario(walker(), 0.0)).unwrap(), "walker").unwrap();
    limp.drive(&mut |_: &Senses| Ok(JointCommand::Torques(vec![0.0; 12]))).unwrap();
    assert!(matches!(limp.gait().fall, Some((_, Fall::Dropped))), "{:?}", limp.gait().fall);
}

#[test]
fn a_speed_needs_a_loop() {
    let id = RobotId(0);
    let mut run = Run::new(scenario(walker(), 0.3)).unwrap();
    let walk = Action::Velocity(VelocityCommand { forward: 0.1, ..VelocityCommand::default() });
    assert!(matches!(run.send(id, walk.clone()), Err(Error::NeedsLoop)));
    let error = run.finish().unwrap_err();
    assert!(matches!(error, Error::NeedsLoop), "{error}");
    assert_eq!(error.to_string(), "a robot on legs needs its control loop to walk at a speed: run it in a Lockstep");
    // The loop hears of a speed from the script, and of one asked for while it runs.
    let mut robot = Lockstep::new(Run::new(scenario(walker(), 0.3)).unwrap(), "walker").unwrap();
    let hold = robot.senses().joints.positions.clone();
    let mut heard = vec![];
    for i in 0..100 {
        if i == 80 { robot.walk(VelocityCommand { turn: 0.5, ..VelocityCommand::default() }) }
        let command = robot.step(common::targets(&hold)).unwrap().command;
        if heard.last() != Some(&command) { heard.push(command) }
    }
    assert_eq!(heard.iter().map(|c| (c.forward, c.turn)).collect::<Vec<_>>(), [(0.0, 0.0), (0.3, 0.0), (0.0, 0.5)]);
}

#[test]
fn it_needs_joints_and_an_imu() {
    let mut bare = scenario(walker(), 0.3);
    bare.robots[0].sensors.remove(1);
    let error = Lockstep::new(Run::new(bare).unwrap(), "walker").err().unwrap();
    assert_eq!(error.to_string(), "there are no IMU readings here to read");
}

#[test]
fn a_run_from_elsewhere_becomes_a_log_like_any_other() {
    let (_, _, file) = walk(scenario(walker(), 0.3));
    // As if another simulator had made these numbers, and knew where the robot was only now and then.
    let elsewhere = Shared::default();
    let mut from = file.read();
    let world = scenario(walker(), 0.3).world.build().unwrap();
    let mut to = LogWriter::new(elsewhere.clone(), &world, &["walker"], &["walker/knees", "walker/imu", "walker/feet"], Some(scenario(walker(), 0.3))).unwrap();
    let mut steps = 0;
    while let Some(entry) = from.step().unwrap() {
        steps += 1;
        to.step(entry.report, entry.truth).unwrap();
    }
    to.note("made in", 1.0).unwrap();
    to.finish().unwrap();
    assert_eq!(steps, 3000);
    let mut read = elsewhere.read();
    let log = RobotLog::from_file(&mut read, "walker").unwrap();
    same(&log, &RobotLog::from_file(&mut file.read(), "walker").unwrap());
}
