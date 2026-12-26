//! The messages themselves, and the host without a simulation behind it.
use std::io::Read;
use std::thread;
use std::time::Duration as Wait;
use thunderjaw_core::*;
use thunderjaw_link::{Error, *};

const SECOND: Duration = Duration::from_millis(1000);

fn scan(ranges: Vec<f64>) -> LaserScan { LaserScan { start_angle: -1.0, angle_step: 0.5, min_range: 0.1, max_range: 9.0, ranges, sweep: SECOND } }

/// One of each, with a number of its own in every place.
fn all() -> (Vec<Ask>, Vec<Tell>) {
    let pose = Transform3::from_translation(1.5, -2.0, 0.25);
    let (time, robot, by) = (Time::ZERO + SECOND * 3, RobotId(2), Vector3::new(0.5, 0.25, -1.0));
    let speed = VelocityCommand { forward: 0.5, sideways: 0.1, up: 0.2, turn: -0.3 };
    let mut tile = Tile::new([-1, 2]);
    tile.set([-64, 128], CellState::Occupied);
    tile.set([-63, 128], CellState::Free);
    let post = Post { robot, time, pose, velocity: by, radius: 0.3, way: vec![Point2::new(2.0, 3.0)], claim: Some(Claim { place: Point2::new(4.0, 5.0), away: 6.0 }), tiles: vec![tile] };
    let joints = JointState { positions: vec![0.1], velocities: vec![0.2], efforts: vec![0.3] };
    let actions = [
        Action::Velocity(speed), Action::Joints(JointCommand::Torques(vec![1.0, 2.0])), Action::Joints(JointCommand::Targets { positions: vec![1.0], feed_forward: Some(vec![2.0]) }),
        Action::Thrusts([1.0, 2.0, 3.0, 4.0]), Action::Waypoint(Point3::new(1.0, 2.0, 3.0)), Action::Goal(pose), Action::Explore, Action::Stop,
    ];
    let clocks = [ClockCommand::Pause, ClockCommand::Resume, ClockCommand::Advance(SECOND), ClockCommand::Speed(2.0)];
    let wants = [Readings::None, Readings::All, Readings::Of(vec!["red/lidar".into()])].map(|readings| Wants { readings, truth: Some(SECOND), clock: true });
    let mut asks: Vec<_> = wants.into_iter().map(|wants| Ask::Hello(Hello { name: "x".into(), wants })).collect();
    asks.extend(actions.into_iter().map(|action| Ask::Command(Command::Robot { robot, action })));
    asks.extend(clocks.map(|clock| Ask::Command(Command::Clock(clock))));
    asks.extend([Ask::Allow(time), Ask::Post(post.clone())]);

    let readings = [
        Reading::Odometry(Odometry { pose, twist: Twist3::planar(1.0, 2.0, 3.0), twist_covariance: Matrix::identity() }),
        Reading::Imu(ImuSample { angular_velocity: by, acceleration: by }),
        Reading::Position(PositionFix { position: Point3::new(1.0, 2.0, 3.0), covariance: Matrix::identity() }),
        Reading::Detections(vec![Detection { position: Point3::new(1.0, 2.0, 3.0), covariance: Matrix::identity() }]),
        Reading::Beacons(vec![RangeBearing { landmark: 3, range: 1.0, bearing: 2.0, range_deviation: 3.0, bearing_deviation: 4.0 }]),
        Reading::Scan(scan(vec![1.0, f64::INFINITY])),
        Reading::Joints(joints.clone()), Reading::Feet(FootContacts { touching: vec![true, false], forces: vec![by] }),
        Reading::Cloud(PointCloud { points: vec![[1.0, 2.0, 3.0].into()], normals: Some(vec![by]), intensity: Some(vec![1.0]), ages: Some(vec![2.0]), ..Default::default() }),
        Reading::Depth(DepthImage { camera: CameraIntrinsics { width: 1, height: 2, focal: [3.0, 4.0], centre: [5.0, 6.0] }, depths: vec![1.0, 2.0] }), Reading::Numbers(vec![7.0]),
    ];
    let activities = [
        Activity::Idle, Activity::Steered, Activity::Driving { left: 2.0, time: Some(SECOND) }, Activity::Blocked { left: 1.0 }, Activity::Arrived,
        Activity::Exploring { places: 3 }, Activity::Explored, Activity::Failed("no way".into()),
    ];
    let sensor = SensorInfo { name: "red/lidar".into(), robot, body_to_sensor: pose, every: SECOND };
    let mut tells = vec![Tell::Welcome(Welcome { time, step: SECOND, robots: vec!["red".into()], sensors: vec![sensor] }), Tell::Refused("no".into())];
    tells.extend(activities.map(|activity| Tell::Telemetry(Telemetry { robot, time, pose, velocity: speed, activity })));
    tells.extend(readings.map(|value| Tell::Reading(4, Stamped { time, frame: FrameId::named("red/lidar"), value })));
    tells.extend([
        Tell::Truth(GroundTruth { time, robots: vec![(pose, Twist3::planar(1.0, 2.0, 3.0))], movers: vec![(SolidId(5), pose)], targets: vec![(Point3::new(1.0, 2.0, 3.0), by)], joints: vec![(robot, joints)], fingerprint: 6 }),
        Tell::Bump(time, robot, SolidId::GROUND), Tell::Post(post), Tell::Reached(time), Tell::LeftOut(8), Tell::Over,
    ]);
    (asks, tells)
}

/// If this fails, what goes over the wire has changed. Programs of the last release then no longer
/// understand this one: raise `SCHEMA`, and write the new number here.
#[test]
fn the_messages_are_those_of_this_version() {
    let (asks, tells) = all();
    let bytes: Vec<u8> = asks.iter().map(|ask| postcard::to_stdvec(ask).unwrap()).chain(tells.iter().map(|tell| postcard::to_stdvec(tell).unwrap())).flatten().collect();
    let sum = bytes.iter().fold(0xcbf2_9ce4_8422_2325_u64, |sum, byte| (sum ^ u64::from(*byte)).wrapping_mul(0x0100_0000_01b3));
    assert_eq!((SCHEMA, bytes.len(), format!("{sum:016x}")), (1, 3059, "89fa635970470a0c".into()));
    for ask in asks { assert_eq!(postcard::from_bytes::<Ask>(&postcard::to_stdvec(&ask).unwrap()).unwrap(), ask) }
    for tell in tells { assert_eq!(postcard::from_bytes::<Tell>(&postcard::to_stdvec(&tell).unwrap()).unwrap(), tell) }
}

/// Whatever comes over the wire, it is a message or it is refused.
#[test]
fn broken_bytes_do_no_harm() {
    let (asks, tells) = all();
    let mut draws = Rng::new(3);
    let mut understood = 0;
    for i in 0..200_000 {
        let whole = if i % 2 == 0 { postcard::to_stdvec(&asks[i / 2 % asks.len()]) } else { postcard::to_stdvec(&tells[i / 2 % tells.len()]) };
        let mut bytes = whole.unwrap();
        for _ in 0..1 + draws.below(3) { let place = draws.below(bytes.len() as u64) as usize; bytes[place] = draws.below(256) as u8 }
        if draws.below(4) == 0 { bytes.truncate(draws.below(bytes.len() as u64) as usize) }
        understood += if i % 2 == 0 { usize::from(postcard::from_bytes::<Ask>(&bytes).is_ok()) } else { usize::from(postcard::from_bytes::<Tell>(&bytes).is_ok()) };
    }
    assert!((20_000..180_000).contains(&understood), "{understood}");
}

fn real_robots(rules: Rules) -> Host { Host::new(rules, Welcome { robots: vec!["red".into(), "blue".into()], ..Default::default() }) }

fn join(host: &mut Host, name: &'static str, wants: Wants) -> (u32, Session) {
    let [here, there] = Wire::pair().unwrap();
    host.add(here);
    let session = thread::spawn(move || Session::over(there, name, wants).unwrap());
    let Some(Heard::Joined(number, hello)) = host.hear(Wait::from_secs(5)) else { panic!() };
    assert_eq!(hello.name, name);
    (number, session.join().unwrap())
}

#[test]
fn the_driver_of_a_real_robot_speaks_it_too() {
    let mut host = real_robots(Rules { truth: false, clock: false, ..Default::default() });
    let telemetry = |x: f64, activity| Telemetry { robot: RobotId(1), time: Time::ZERO + SECOND, pose: Transform3::from_translation(x, 0.0, 0.0), velocity: VelocityCommand::default(), activity };
    host.tell_all(telemetry(1.0, Activity::Idle));
    host.tell_all(telemetry(2.0, Activity::Explored));
    let (number, mut session) = join(&mut host, "station", Wants::default());
    // One that comes late hears the last of every robot.
    assert_eq!(session.next(SECOND).unwrap(), Some(Tell::Telemetry(telemetry(2.0, Activity::Explored))));
    let blue = session.robot("blue").unwrap();
    session.send(blue, Action::Explore).unwrap();
    assert_eq!(host.hear(Wait::from_secs(5)), Some(Heard::Asked(number, Ask::Command(Command::Robot { robot: blue, action: Action::Explore }))));
    session.clock(ClockCommand::Pause).unwrap();
    assert_eq!(host.hear(Wait::from_millis(100)), None);
    assert_eq!(session.next(SECOND).unwrap(), Some(Tell::Refused("nobody may change the clock here".into())));
    drop(session);
    assert_eq!(host.hear(Wait::from_secs(5)), Some(Heard::Left(number)));
}

#[test]
fn posts_reach_the_others_and_those_who_come_later() {
    let mut host = real_robots(Rules::default());
    let post = |seconds: i64, square: [i32; 2]| {
        let mut tile = Tile::new(Tile::of(square));
        tile.set(square, CellState::Occupied);
        Post { robot: RobotId(0), time: Time::ZERO + SECOND * seconds, pose: Transform3::identity(), velocity: Vector3::zeros(), radius: 0.3, way: vec![], claim: None, tiles: vec![tile] }
    };
    let ((_, mut red), (_, mut blue)) = (join(&mut host, "red", Wants::default()), join(&mut host, "blue", Wants::default()));
    for (seconds, square) in [(1, [3, 3]), (2, [100, 3])] {
        red.post(post(seconds, square)).unwrap();
        assert!(matches!(host.hear(Wait::from_secs(5)), Some(Heard::Asked(_, Ask::Post(_)))));
        assert_eq!(blue.next(SECOND).unwrap(), Some(Tell::Post(post(seconds, square))));
    }
    let (_, mut late) = join(&mut host, "late", Wants::default());
    let Some(Tell::Post(whole)) = late.next(SECOND).unwrap() else { panic!() };
    assert!(whole.time == Time::ZERO + SECOND * 2 && [[3, 3], [100, 3]].iter().all(|square| whole.seen(*square) == CellState::Occupied));
    assert_eq!(red.next(Duration::from_millis(50)).unwrap(), None);
    // What no robot can have said goes no further.
    let mut wrong = post(3, [0, 0]);
    wrong.radius = f64::NAN;
    assert!(matches!(red.post(wrong), Err(Error::NotFinite)));
}

#[test]
fn one_that_does_not_read_misses_readings_and_no_answers() {
    let mut host = real_robots(Rules { waiting: 200_000, ..Default::default() });
    let (slow, mut session) = join(&mut host, "slow", Wants { readings: Readings::All, ..Default::default() });
    let reading = |i: i64| Tell::Reading(0, Stamped { time: Time::ZERO + SECOND * i, frame: FrameId::WORLD, value: Reading::Scan(scan(vec![1.0; 360])) });
    for i in 0..5000 {
        host.tell(slow, &reading(i));
        if i % 100 == 0 { host.refuse(slow, &format!("{i}")) }
    }
    let (mut missed, mut answers, mut times) = (0, vec![], vec![]);
    while let Some(tell) = session.next(Duration::from_millis(200)).unwrap() {
        match tell { Tell::LeftOut(count) => missed += count, Tell::Refused(why) => answers.push(why), Tell::Reading(_, reading) => times.push(reading.time), other => panic!("{other:?}") }
    }
    assert!(missed > 1000 && missed as usize + times.len() == 5000 && times.is_sorted() && times.last() == Some(&(Time::ZERO + SECOND * 4999)), "{missed} {}", times.len());
    assert_eq!(answers, (0..50).map(|i| format!("{}", i * 100)).collect::<Vec<_>>());
    // One that reads nothing at all is let go before it fills the memory.
    for i in 0..200_000 { host.refuse(slow, &format!("{i}, and a few words more")) }
    assert_eq!(host.hear(Wait::from_secs(5)), Some(Heard::Left(slow)));
}

#[test]
fn a_program_that_ends_says_so() {
    let mut host = real_robots(Rules::default());
    let (_, mut session) = join(&mut host, "x", Wants::default());
    host.post(&Post { robot: RobotId(0), time: Time::ZERO, pose: Transform3::identity(), velocity: Vector3::zeros(), radius: 0.3, way: vec![], claim: None, tiles: vec![] });
    drop(host);
    assert!(matches!(session.next(SECOND), Ok(Some(Tell::Post(_)))));
    for _ in 0..2 { assert!(matches!(session.next(SECOND), Err(Error::Over))) }
    // One whose program dies is cut off without a word.
    let [mut here, there] = Wire::pair().unwrap();
    let client = thread::spawn(move || Session::over(there, "x", Wants::default()).map(|_| ()).unwrap_err());
    here.read.read_exact(&mut [0; 6]).unwrap();
    drop(here);
    assert!(matches!(client.join().unwrap(), Error::Lost(_)));
}
