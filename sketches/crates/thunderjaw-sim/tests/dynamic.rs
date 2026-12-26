//! A robot of links in the simulator: from a file, in a scenario, in a log and back.
#![cfg(feature = "dynamics")]
use thunderjaw_core::{Action, Duration, FootContacts, GRAVITY, JointCommand, Time, Vector3};
use thunderjaw_dynamics::Gains;
use thunderjaw_dynamics::contact::Soft;
use thunderjaw_sim::*;

const MODEL: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../thunderjaw-dynamics/tests/models/quadruped.xml");
const HEAVY: f64 = 2.8 * GRAVITY; // N

fn walker() -> Dynamic {
    let gains = Some(Gains { stiffness: 60.0, damping: 0.5 });
    Dynamic { posture: Some("stand".into()), gains, ..Dynamic::from_file(MODEL, &["own contact"]).unwrap() }
}

fn dropped(from: f64) -> Scenario {
    let mut s = Scenario { duration: Duration::from_millis(1000), ..Scenario::default() };
    let robot = s.add_robot("walker", walker(), At::new(1.0, 2.0, 0.0).raised(from));
    robot.mount("knees", JointEncoders { resolution: 0.001, velocity_noise: 0.01 }, 500.0, At::default());
    robot.mount("imu", Imu::<f64>::perfect(), 250.0, At::default());
    robot.mount("feet", FootSwitches { threshold: 1.0 }, 100.0, At::default());
    s
}

#[test]
fn it_falls_as_physics_says_and_then_stands() {
    let mut s = dropped(3.0).build().unwrap();
    let id = s.find_robot("walker").unwrap();
    let from = s.robot(id).unwrap().state().pose.translation;
    assert_eq!(from, Vector3::new(1.0, 2.0, 3.21));
    for _ in 0..250 { s.step().unwrap(); }
    // Semi-implicit Euler falls one half step further than ½gt².
    let fallen = from.z - s.robot(id).unwrap().state().pose.translation.z;
    assert!((fallen - GRAVITY * 0.5 * 0.5 * 0.502).abs() < 1e-9, "{fallen}");
    assert!((s.robot(id).unwrap().state().acceleration + Vector3::z() * GRAVITY).norm() < 1e-9);

    let mut s = dropped(0.0).build().unwrap();
    let mut heard: Vec<FootContacts> = vec![];
    let feet = s.find_sensor::<FootContacts>("walker/feet").unwrap();
    for _ in 0..1000 { heard.extend(s.step().unwrap().readings_of(feet).map(|reading| reading.value.clone())) }
    assert!(!heard[0].touching.contains(&true) && heard.last().unwrap().touching == [true; 4], "{:?} {:?}", heard[0], heard.last());
    let robot = s.robot(id).unwrap();
    let up: f64 = robot.feet().unwrap().forces.iter().map(|force| force.z).sum();
    assert!((up - HEAVY).abs() < 1e-3 && robot.state().acceleration.norm() < 1e-3, "{up} {}", robot.state().acceleration);
}

#[test]
fn it_takes_torques_and_targets_and_no_wrong_orders() {
    let mut s = dropped(0.0).build().unwrap();
    let id = s.find_robot("walker").unwrap();
    s.run(Duration::from_millis(500)).unwrap();
    let mut crouch = s.robot(id).unwrap().joints().unwrap().positions.clone();
    let high = s.robot(id).unwrap().state().pose.translation.z;
    for leg in 0..4 { (crouch[3 * leg + 1], crouch[3 * leg + 2]) = (crouch[3 * leg + 1] * 1.5, crouch[3 * leg + 2] * 1.5) }
    s.send(id, Action::Joints(JointCommand::Targets { positions: crouch, feed_forward: None })).unwrap();
    assert!(s.run(Duration::from_millis(500)).unwrap().collisions.is_empty());
    let low = s.robot(id).unwrap().state().pose.translation.z;
    assert!(low < high - 0.02, "{high} {low}");

    let said = s.send(id, Action::Joints(JointCommand::Torques(vec![0.0; 3]))).unwrap_err().to_string();
    assert!(said.contains("3 torques given, and the body has 12"), "{said}");
    // Stopping holds it where it is, and no torque lets it fall on its belly.
    s.send(id, Action::Stop).unwrap();
    s.run(Duration::from_millis(500)).unwrap();
    assert!((s.robot(id).unwrap().state().pose.translation.z - low).abs() < 0.005);
    s.send(id, Action::Joints(JointCommand::Torques(vec![0.0; 12]))).unwrap();
    let report = s.run(Duration::from_millis(1000)).unwrap();
    assert!(!report.collisions.is_empty() && report.collisions.iter().all(|hit| hit.touch.solid == SolidId::GROUND));
    let end = s.robot(id).unwrap().state().pose.translation.z;
    assert!(end < 0.1, "{end} {:?}", report.collisions);
}

#[test]
fn walls_are_hit_and_steps_are_stood_on() {
    // One robot stands on a low block, and one is pushed against a high one.
    let mut s = Scenario { duration: Duration::from_millis(1500), ..Scenario::default() };
    s.world.add(Shape::Box { size: Vector3::new(1.0, 1.0, 0.2) }, At::default());
    s.world.add(Shape::Box { size: Vector3::new(0.2, 1.0, 1.0) }, At::new(2.4, 0.0, 0.0));
    s.add_robot("tall", walker(), At::default().raised(0.1));
    s.add_robot("shy", walker(), At::new(2.0, 0.0, 0.0));
    let shove = Shove { force: Vector3::new(60.0, 0.0, 0.0), time: Duration::from_millis(100), on: None };
    s.cue(Duration::from_millis(500), "shy", Order::Push(shove.clone()));
    s.pass.push(Check { name: "steps are no walls".into(), measure: Measure::Collisions { robot: "tall".into() }, at_most: Some(0.0), at_least: None, when: When::Always, because: None });
    let text = s.to_toml().unwrap();
    assert_eq!(Scenario::from_toml(&text).unwrap(), s, "{text}");

    let mut run = Run::new(s).unwrap();
    let (mut hits, mut pushed) = (vec![], vec![]);
    while !run.done() {
        let report = run.step().unwrap();
        hits.extend(report.collisions.iter().copied());
        pushed.extend(report.shoves.iter().map(|(robot, shove)| (report.time, *robot, shove.clone())));
    }
    let shy = run.simulation().find_robot("shy").unwrap();
    assert_eq!(pushed, [(Time::ZERO + Duration::from_millis(502), shy, shove)]);
    assert!(hits.iter().any(|hit| hit.robot == shy && hit.touch.solid == SolidId(1) && hit.touch.normal.x < -0.99), "{hits:?}");
    assert!(run.verdict().unwrap().passed());
    let stood = run.simulation().robot(run.simulation().find_robot("tall").unwrap()).unwrap();
    assert!(stood.feet().unwrap().touching == [true; 4] && stood.state().pose.translation.z > 0.28, "{:?}", stood.state().pose.translation);

    // Wheels have no mass here, so nothing can push them.
    let mut s = Scenario::<f64>::default();
    s.add_robot("rover", DiffDrive::default(), At::default());
    s.cue(Duration::ZERO, "rover", Order::Push(Shove { force: Vector3::x(), time: Duration::from_millis(1), on: None }));
    assert!(matches!(Run::new(s).unwrap().step(), Err(Error::CannotObey { action: "push", .. })));
}

#[test]
fn a_place_is_pushed_by_name() {
    let mut s = dropped(0.0).build().unwrap();
    let id = s.find_robot("walker").unwrap();
    s.run(Duration::from_millis(400)).unwrap();
    let shove = |on: &str| Shove { force: Vector3::new(0.0, 15.0, 0.0), time: Duration::from_millis(200), on: Some(on.into()) };
    s.push(id, shove("FL hip")).unwrap();
    s.run(Duration::from_millis(200)).unwrap();
    let turned = s.robot(id).unwrap().state().pose.rotation.euler_angles().2;
    assert!(turned > 0.002, "{turned}");
    s.push(id, shove("tail")).unwrap();
    assert!(s.step().unwrap_err().to_string().contains("tail"));
}

#[test]
fn a_scenario_and_its_log_hold_the_whole_robot_and_its_ground() {
    let dir = std::env::temp_dir().join(format!("tj-dynamic-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::copy(MODEL, dir.join("walker.xml")).unwrap();
    let whole = || {
        let mut s = dropped(0.3);
        s.world.terrain = Some(Terrain::rough([3.0, 4.0], 0.1, 0.5, 2));
        s.world.friction = Some(0.7);
        s.cue(Duration::from_millis(600), "walker", Order::Push(Shove { force: Vector3::new(0.0, 30.0, 0.0), time: Duration::from_millis(100), on: None }));
        let RobotModel::Dynamic(model) = &mut s.robots[0].model else { panic!() };
        model.contact = ContactModel::Soft(Soft { time: 0.01, ..Soft::default() });
        s
    };
    let mut text = whole();
    let RobotModel::Dynamic(model) = &mut text.robots[0].model else { panic!() };
    (model.text, model.file) = (None, Some("walker.xml".into()));
    let text = text.to_toml().unwrap();
    assert!(text.contains("file = \"walker.xml\"") && text.contains("contact.soft]"), "{text}");
    std::fs::write(dir.join("thrown.toml"), &text).unwrap();
    // From the text alone nobody knows where the robot's file is.
    assert!(Scenario::<f64>::from_toml(&text).unwrap().build().err().unwrap().to_string().contains("walker.xml"));

    let scenario = Scenario::<f64>::load(dir.join("thrown.toml")).unwrap();
    assert_eq!(scenario, whole());
    let log = dir.join("thrown.tjlog");
    let mut run = Run::new(scenario).unwrap();
    run.record(std::fs::File::create(&log).unwrap(), Keep::default()).unwrap();
    while !run.done() { run.step().unwrap(); }
    drop(run.finish().unwrap());
    // The robot's file is gone, and the log still runs again to the last bit.
    std::fs::remove_file(dir.join("walker.xml")).unwrap();
    let mut log = Replay::<_, f64>::open(std::io::BufReader::new(std::fs::File::open(&log).unwrap())).unwrap();
    assert_eq!(log.rerun().unwrap(), None);
    assert_eq!(log.world().terrain(), whole().world.terrain.as_ref());
    log.seek(Time::ZERO).unwrap();
    let truth = log.step().unwrap().unwrap().truth.unwrap();
    assert_eq!(truth.joints[0].1.positions.len(), 12);
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn open_country_is_level_where_it_begins_and_ends() {
    let place = WorldGen { place: Place::Field { height: 0.2, spacing: 0.8 }, size: [8.0, 5.0], seed: 4, robot_radius: 0.3 };
    let (one, two) = (place.build().unwrap(), place.build().unwrap());
    assert_eq!(one.world.terrain(), two.world.terrain());
    assert!([one.start, one.goal].iter().all(|at| one.world.ground_at(at).0 == 0.0));
    let highest = one.world.terrain().unwrap().heights.iter().flatten().fold(0.0_f64, |most, &height| most.max(height));
    assert!((0.12..0.2).contains(&highest), "{highest}");
    // Wheels, which stay on the floor here, are stopped by a hill, and a scanner sees it.
    let mut world = World::new();
    world.set_terrain(Terrain { heights: vec![vec![0.4; 11]; 11], cell: 0.1, corner: [1.0, -0.5] }).unwrap();
    let mut s = Simulation::<f64>::new(world, Duration::from_millis(10), 1);
    let id = s.add_robot("rover", Kinematic::new(DiffDrive::default(), At::default().transform())).unwrap();
    s.send(id, Action::Velocity(thunderjaw_core::VelocityCommand { forward: 0.5, ..Default::default() })).unwrap();
    let hits = s.run(Duration::from_millis(4000)).unwrap().collisions;
    assert!(hits.len() == 1 && hits[0].touch.solid == SolidId::GROUND, "{hits:?}");
    let seen = s.world().cast_ray(&thunderjaw_core::Point3::new(0.0_f64, 0.0, 0.2), &Vector3::x(), 5.0).unwrap();
    assert!((seen.range - 0.95).abs() < 1e-9, "{seen:?}");
}
