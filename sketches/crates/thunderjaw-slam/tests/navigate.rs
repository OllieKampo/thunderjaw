//! A robot that knows neither the place nor its own pose, and drives on what SLAM says.
mod common;
use common::*;
use thunderjaw_control::PurePursuit;
use thunderjaw_core::*;
use thunderjaw_mapping::*;
use thunderjaw_nav::{Around, Goal, Navigator, State};
use thunderjaw_planning::DStarLite;
use thunderjaw_sim::*;
use thunderjaw_slam::*;

const RADIUS: f64 = 0.3;

#[derive(Debug)]
struct Crossed { state: State, seconds: f64, long: f64, touches: usize, off: f64, room: f64, closed: usize, wheels: f64 }

/// To the goal, and `back` to the start again.
fn cross(made: &Generated, size: [f64; 2], seed: u64, back: bool, wheels_only: bool) -> Crossed {
    let start = Transform3::new(Rotation::from_euler_angles(0.0, 0.0, 0.7), Vector3::new(made.start.x, made.start.y, 0.0));
    let mut s = Simulation::<f64>::new(made.world.clone(), Duration::from_millis(5), seed);
    let body = Solid::new(Shape::Cylinder { radius: RADIUS, height: 0.3 }, Transform3::from_translation(0.0, 0.0, 0.2));
    let rover = s.add_robot("rover", Kinematic::new(DiffDrive::default(), start).with_body(body)).unwrap();
    let rig = rig();
    s.mount(rover, "lidar", rig.lidar, 10.0, Lidar2::default()).unwrap();
    s.mount(rover, "wheels", Transform3::identity(), 50.0, WheelOdometry::default()).unwrap();
    s.mount(rover, "imu", Transform3::identity(), 100.0, Imu::default()).unwrap();

    let slam = Slam2d { rig, ..Default::default() };
    let mut survey = slam.start().unwrap();
    // The map begins where the robot does, and nobody knows how far the place goes.
    let far = size[0] + 6.0;
    let area = Bounds::new([-far, -far], [far, far]);
    let mut field = DistanceField::new(&survey.map().hopeful(), survey.map().grid_over(&area), 1.0).unwrap();
    let navigator = Navigator::new(DStarLite { cell: 0.1 }, PurePursuit::default(), RADIUS, area);
    // It stands still until its first scan, because that is where the map begins.
    while survey.graph().poses.is_empty() { for (_, reading) in &s.step().unwrap().readings { slam.hear(&mut survey, reading).unwrap(); } }
    let home = s.robot(rover).unwrap().state().pose.to_planar();
    let mut goals = vec![home.to_child(made.goal)];
    if back { goals.push(Point2::origin()) }
    let mut told = Crossed { state: State::Arrived, seconds: 0.0, long: 0.0, touches: 0, off: 0.0, room: f64::INFINITY, closed: 0, wheels: 0.0 };
    let mut changed = vec![];
    let mut wheels = Transform2::identity();
    for goal in goals {
        let mut trip = navigator.start(Goal::at([goal.x, goal.y])).unwrap();
        while !trip.state().is_over() && told.seconds < 300.0 {
            let pose = if wheels_only { wheels } else { survey.pose() };
            let order = navigator.step(&mut trip, &pose.to_spatial(0.0), &Around::new(&field).changed(&changed), Duration::from_millis(20)).unwrap();
            changed.clear();
            s.send(rover, Action::Velocity(order)).unwrap();
            for _ in 0..4 {
                let before = s.robot(rover).unwrap().state().pose;
                let report = s.step().unwrap();
                told.touches += report.collisions.len();
                let readings: Vec<_> = report.readings.iter().map(|reading| reading.1.clone()).collect();
                told.seconds = (report.time - Time::ZERO).as_secs();
                for reading in &readings {
                    if let Reading::Odometry(o) = &reading.value { wheels = o.pose.to_planar() }
                    let news = slam.hear(&mut survey, reading).unwrap();
                    told.closed += usize::from(news.closed.is_some());
                    field.update(&survey.map().hopeful(), &news.changed);
                    changed.extend(news.changed);
                }
                let now = s.robot(rover).unwrap().state().pose;
                told.long += (now.translation - before.translation).norm();
                told.room = told.room.min(Occupancy::<2>::clearance(&made.world, &now.translation.xy().into()).unwrap());
                let truth = home.inverse() * now.to_planar();
                told.off = told.off.max(survey.pose().minus(&truth).linear.norm());
                told.wheels = told.wheels.max((wheels.translation - truth.translation).norm());
            }
        }
        told.state = trip.state();
        if told.state != State::Arrived { break }
    }
    told
}

/// The wheels alone get no robot to its goal and back: they are a metre and more off by then.
#[test]
fn it_crosses_an_unknown_place_and_comes_back() {
    std::thread::scope(|threads| for kind in 0..3 { threads.spawn(move || {
        let (made, size) = made(kind, kind).unwrap();
        let told = cross(&made, size, kind, true, false);
        assert!(told.state == State::Arrived && told.touches == 0 && told.off < 0.5, "{kind} {told:.2?}");
        assert_ne!(cross(&made, size, kind, true, true).state, State::Arrived);
    }); });
}

#[test]
#[ignore]
fn many() {
    for (name, back, wheels_only) in [("SLAM", false, false), ("SLAM, and back", true, false), ("wheels only, and back", true, true)] {
        let all: Vec<_> = std::thread::scope(|threads| {
            let jobs: Vec<_> = (0..4u64).map(|worker| threads.spawn(move || {
                (0..12u64).filter(|i| i % 4 == worker).filter_map(|i| { let (made, size) = made(i % 3, i)?; Some((i, cross(&made, size, i, back, wheels_only))) }).collect::<Vec<_>>()
            })).collect();
            jobs.into_iter().flat_map(|job| job.join().unwrap()).collect()
        });
        let n = all.len() as f64;
        let good = all.iter().filter(|c| c.1.state == State::Arrived).count();
        println!("{name}: {good} of {n} arrive, {} touches, {:.1} s, {:.1} m, most off {:.1} cm (wheels {:.0}), {:.1} loops, least room {:.1} cm", all.iter().map(|c| c.1.touches).sum::<usize>(), all.iter().map(|c| c.1.seconds).sum::<f64>() / n, all.iter().map(|c| c.1.long).sum::<f64>() / n, all.iter().map(|c| c.1.off).fold(0.0, f64::max) * 100.0, all.iter().map(|c| c.1.wheels).fold(0.0, f64::max) * 100.0, all.iter().map(|c| c.1.closed as f64).sum::<f64>() / n, (all.iter().map(|c| c.1.room).fold(9.0, f64::min) - RADIUS) * 100.0);
        for (i, c) in all.iter().filter(|c| c.1.state != State::Arrived || c.1.off > 0.3) { println!("   {i} {c:.2?}") }
    }
}
