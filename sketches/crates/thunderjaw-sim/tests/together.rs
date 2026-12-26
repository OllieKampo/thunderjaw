//! Several robots in one place: they see one another and run into each other.
use thunderjaw_core::*;
use thunderjaw_sim::*;

fn at(x: f64, y: f64, yaw: f64) -> Transform3<f64> {
    Transform3::new(Rotation::from_euler_angles(0.0, 0.0, yaw), Vector3::new(x, y, 0.0))
}

fn two(apart: f64) -> (Simulation, RobotId, RobotId) {
    let mut s = Simulation::<f64>::new(World::new(), Duration::from_millis(10), 1);
    let a = s.add_robot("a", Kinematic::new(DiffDrive::default(), at(0.0, 0.0, 0.0))).unwrap();
    let b = s.add_robot("b", Kinematic::new(DiffDrive::default(), at(apart, 0.0, std::f64::consts::PI))).unwrap();
    (s, a, b)
}

fn forward(speed: f64) -> Action { Action::Velocity(VelocityCommand { forward: speed, ..Default::default() }) }

#[test]
fn a_lidar_sees_the_other_robot_and_not_its_own() {
    let (mut s, a, b) = two(3.0);
    let none = Transform3::from_translation(0.0, 0.0, 0.2); // in the middle of its own body
    let exact = Lidar2 { beam: Beam { noise: 0.0, ..Lidar2::default().beam }, ..Default::default() };
    let lidar = s.mount(a, "lidar", none, 10.0, exact).unwrap();
    s.send(b, forward(1.0)).unwrap();
    for wanted in [2.71, 2.61] {
        let report = s.run(Duration::from_millis(100)).unwrap();
        let scan = report.readings_of(lidar).next().unwrap().value.clone();
        let hits: Vec<_> = scan.ranges.iter().copied().filter(|r| r.is_finite()).collect();
        assert!(!hits.is_empty() && hits.iter().all(|r| *r > 2.0), "only the other one");
        let nearest = hits.into_iter().fold(f64::INFINITY, f64::min);
        let there = s.robot(b).unwrap().state().pose.translation.x - 0.2;
        assert!((nearest - there).abs() < 1e-3, "{nearest} and {there}, about {wanted}");
    }
    // Who asks the world from outside is told about the place only.
    assert!(s.world().cast_ray(&Point3::new(0.0, 0.0, 0.2), &Vector3::x(), 10.0).is_none());
}

#[test]
fn two_that_meet_head_on_stop() {
    let (mut s, a, b) = two(2.0);
    s.send(a, forward(0.5)).unwrap();
    s.send(b, forward(0.5)).unwrap();
    let report = s.run(Duration::from_millis(4000)).unwrap();
    let hit: Vec<_> = report.collisions.iter().map(|c| (c.robot, c.touch.solid.as_robot())).collect();
    assert_eq!(hit.len(), 2, "{hit:?}");
    assert!(hit.contains(&(a, Some(b))) && hit.contains(&(b, Some(a))));
    let [x, y] = [a, b].map(|r| s.robot(r).unwrap().state().pose.translation.x);
    assert!((0.4..0.42).contains(&(y - x)), "{} m apart", y - x);
}

#[test]
fn a_robot_that_stands_is_in_the_way_and_nothing_else_changes() {
    let (mut s, a, b) = two(2.0);
    s.send(a, forward(0.5)).unwrap();
    let report = s.run(Duration::from_millis(5000)).unwrap();
    assert_eq!(report.collisions.iter().map(|c| c.robot).collect::<Vec<_>>(), [a]);
    assert_eq!(s.robot(b).unwrap().state().pose, at(2.0, 0.0, std::f64::consts::PI));
    // One that is too high or too low is not.
    let mut s = Simulation::<f64>::new(World::new(), Duration::from_millis(10), 1);
    let a = s.add_robot("a", Kinematic::new(DiffDrive::default(), at(0.0, 0.0, 0.0))).unwrap();
    s.add_robot("drone", Flying::new(Quadrotor::default(), Transform3::from_translation(1.0, 0.0, 1.5))).unwrap();
    s.send(a, forward(0.5)).unwrap();
    assert!(s.run(Duration::from_millis(5000)).unwrap().collisions.is_empty());
    assert!(s.robot(a).unwrap().state().pose.translation.x > 2.0);
}

#[test]
fn numbers_of_robots_are_none_of_a_solid() {
    for id in [0, 1, u16::MAX] { assert_eq!(SolidId::robot(RobotId(id)).as_robot(), Some(RobotId(id))) }
    for solid in [SolidId(0), SolidId(1_000_000), SolidId::GROUND, SolidId(u32::MAX - 2 - u32::from(u16::MAX))] { assert_eq!(solid.as_robot(), None) }
}

#[cfg(feature = "dynamics")]
#[test]
fn a_robot_on_legs_is_seen_leg_by_leg_and_runs_into_others() {
    use thunderjaw_dynamics::Gains;
    const MODEL: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../thunderjaw-dynamics/tests/models/quadruped.xml");
    let gains = Some(Gains { stiffness: 60.0, damping: 0.5 });
    let walker = Dynamic { posture: Some("stand".into()), gains, ..Dynamic::from_file(MODEL, &["own contact"]).unwrap() };
    let mut scene = Scenario { step: Duration::from_millis(2), ..Scenario::default() };
    scene.add_robot("walker", walker, At::new(0.0, 0.0, 0.0));
    let mut s = scene.build().unwrap();
    let cart = s.add_robot("cart", Kinematic::new(DiffDrive::default(), at(1.5, 0.0, std::f64::consts::PI))).unwrap();
    let low = Transform3::from_translation(0.0, 0.0, 0.1);
    let lidar = s.mount(cart, "lidar", low, 10.0, Lidar2 { beams: 1440, beam: Beam { noise: 0.0, ..Lidar2::default().beam }, ..Default::default() }).unwrap();
    let report = s.run(Duration::from_millis(500)).unwrap();
    let scan = report.readings_of(lidar).last().unwrap().value.clone();
    // Down here it sees legs and the gaps between them.
    let seen: Vec<bool> = scan.ranges.iter().map(|r| r.is_finite()).collect();
    let legs = seen.windows(2).filter(|w| !w[0] && w[1]).count();
    assert!((2..=4).contains(&legs), "{legs} legs");
    let walker = s.find_robot("walker").unwrap();
    let stood = s.robot(walker).unwrap().state().pose.translation;
    s.send(cart, forward(0.3)).unwrap();
    let report = s.run(Duration::from_millis(5000)).unwrap();
    assert!(report.collisions.iter().any(|c| c.robot == cart && c.touch.solid.as_robot() == Some(walker)));
    let moved = (s.robot(walker).unwrap().state().pose.translation - stood).norm();
    println!("pushed by {moved:.3} m");
}
