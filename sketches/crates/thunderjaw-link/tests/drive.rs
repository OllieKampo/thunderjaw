//! Another program drives a simulation.
use std::io::{Cursor, Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::process::{Command as Process, Stdio};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration as Wait, Instant};
use thunderjaw_core::*;
use thunderjaw_link::{Error, *};
use thunderjaw_sim::*;

const SECOND: Duration = Duration::from_millis(1000);
const TICK: Duration = Duration::from_millis(100);

/// Two rovers with lidars in a hall with crates.
fn hall(seconds: i64) -> Scenario {
    let mut hall = Scenario { duration: SECOND * seconds, step: Duration::from_millis(10), ..Scenario::default() };
    for (x, y, long, wide) in [(5.0, 0.0, 10.4, 0.2), (5.0, 8.0, 10.4, 0.2), (0.0, 4.0, 0.2, 8.0), (10.0, 4.0, 0.2, 8.0), (5.0, 4.0, 1.0, 1.0), (3.0, 6.0, 0.6, 0.6), (7.0, 2.0, 0.6, 0.6)] {
        hall.world.add(Shape::Box { size: Vector3::new(long, wide, 1.0) }, At::new(x, y, 0.0).raised(0.5));
    }
    for (name, x, y) in [("red", 1.5, 1.5), ("blue", 8.5, 6.5)] {
        hall.add_robot(name, DiffDrive::default(), At::new(x, y, 0.4)).mount("lidar", Lidar2::default(), 10.0, At::default().raised(0.3));
    }
    hall
}

/// Drives where the lidar sees the most room. Any program could do this with what the link tells it.
fn wander(scan: &LaserScan) -> Action {
    let ahead = (0..scan.ranges.len()).filter(|&beam| scan.angle(beam).abs() < 0.4).map(|beam| scan.ranges[beam]).fold(f64::INFINITY, f64::min);
    let side = |sign: f64| (0..scan.ranges.len()).filter(|&beam| (0.2..1.6).contains(&(scan.angle(beam) * sign))).map(|beam| scan.ranges[beam].min(6.0)).sum::<f64>();
    let turn = if side(1.0) > side(-1.0) { 1.0 } else { -1.0 };
    let forward = (ahead - 0.8).clamp(0.0, 0.5);
    Action::Velocity(VelocityCommand { forward, turn: turn * (1.0 - forward), ..Default::default() })
}

/// The same two robots with no link in between: this is what the others are compared with.
fn in_one_program(seconds: i64) -> u64 {
    let mut run = Run::new(hall(seconds)).unwrap();
    let ids: Vec<_> = run.simulation().robot_names().map(|name| run.simulation().find_sensor::<LaserScan>(&format!("{name}/lidar")).unwrap()).collect();
    for _ in 0..seconds * 10 {
        let report = run.advance(TICK).unwrap();
        for (robot, id) in ids.iter().enumerate() {
            if let Some(scan) = report.readings_of(*id).last() { run.send(RobotId(robot as u16), wander(scan.value)).unwrap() }
        }
    }
    run.simulation().fingerprint()
}

/// Drives some of the robots by their lidars for a while, and gives the last fingerprint that it was told.
fn drive_from_afar(at: SocketAddr, name: &str, robots: &[u16], seconds: i64) -> u64 {
    let wants = Wants { readings: Readings::All, truth: Some(SECOND), clock: true };
    let mut session = Session::connect(at, name, wants).unwrap();
    let mut last = 0;
    for _ in 0..seconds * 10 {
        let mut orders = vec![];
        for tell in session.advance(TICK).unwrap() {
            match tell {
                Tell::Reading(sensor, Stamped { value: Reading::Scan(scan), .. }) if robots.contains(&sensor) => orders.push((session.welcome().sensors[usize::from(sensor)].robot, wander(&scan))),
                Tell::Truth(truth) => last = truth.fingerprint,
                Tell::Refused(why) => panic!("{why}"),
                _ => {}
            }
        }
        for (robot, order) in orders { session.send(robot, order).unwrap() }
    }
    last
}

/// Not a test of its own: the other program that the test below starts.
#[test]
#[ignore = "another test starts this as a program of its own"]
fn the_other_program() {
    let at = std::env::var("DRIVE_AT").unwrap().parse().unwrap();
    println!("fingerprint {:016x}", drive_from_afar(at, "wanderer", &[0, 1], 60));
}

#[derive(Clone, Default)]
struct Log(Arc<Mutex<Vec<u8>>>);
impl Write for Log {
    fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> { self.0.lock().unwrap().extend(bytes); Ok(bytes.len()) }
    fn flush(&mut self) -> std::io::Result<()> { Ok(()) }
}

#[test]
fn a_program_that_holds_the_clock_drives_as_if_it_were_in_ours() {
    let log = Log::default();
    let mut run = Run::new(hall(60)).unwrap();
    run.record(log.clone(), Keep::default()).unwrap();
    let mut server = Server::listen("127.0.0.1:0", Rules::default(), &run).unwrap();
    let other = Process::new(std::env::current_exe().unwrap()).args(["the_other_program", "--exact", "--ignored", "--nocapture"])
        .env("DRIVE_AT", server.address().unwrap().to_string()).stdout(Stdio::piped()).spawn().unwrap();
    assert!(server.wait_for(1, &run, Wait::from_secs(20)));
    let begin = Instant::now();
    while !run.done() { assert!(server.step(&mut run, Wait::from_secs(20)).unwrap().is_some()) }
    // It is told that the last second has passed, and what the state is.
    assert!(server.step(&mut run, Wait::from_millis(500)).unwrap().is_none() || run.simulation().clock().now() > Time::ZERO + SECOND * 60);
    println!("a minute took {:.2?}", begin.elapsed());
    let said = String::from_utf8(other.wait_with_output().unwrap().stdout).unwrap();
    let told = said.split("fingerprint ").nth(1).and_then(|rest| rest.split_whitespace().next()).unwrap_or_else(|| panic!("{said}")).to_owned();
    assert_eq!(told, format!("{:016x}", in_one_program(60)));
    // Its orders are in the log, so the run can be done again without it.
    run.verdict().unwrap();
    let bytes = log.0.lock().unwrap().clone();
    assert!(Replay::<_, f64>::open(Cursor::new(bytes)).unwrap().rerun().unwrap().is_none());
}

#[test]
fn two_programs_hold_the_clock_together() {
    let alone = in_one_program(20);
    // Whichever comes first, and whichever is slower, the run is the same.
    for slow in [0, 1] {
        let mut run = Run::new(hall(20)).unwrap();
        let mut server = Server::listen("127.0.0.1:0", Rules::default(), &run).unwrap();
        let at = server.address().unwrap();
        let drivers = [0, 1].map(|robot| thread::spawn(move || {
            if robot == slow { thread::sleep(Wait::from_millis(50)) }
            drive_from_afar(at, &format!("driver {robot}"), &[robot], 20)
        }));
        assert!(server.wait_for(2, &run, Wait::from_secs(20)));
        while !run.done() { assert!(server.step(&mut run, Wait::from_secs(20)).unwrap().is_some()) }
        server.step(&mut run, Wait::from_millis(100)).unwrap();
        assert_eq!(drivers.map(|driver| driver.join().unwrap()), [alone; 2]);
    }
}

/// Runs a server on a thread of its own until told to stop, and gives the run back.
struct Hosted { at: SocketAddr, stop: Arc<std::sync::atomic::AtomicBool>, thread: thread::JoinHandle<Run> }

impl Hosted {
    fn new(rules: Rules, speed: f64) -> Self {
        let mut run = Run::new(hall(100_000)).unwrap();
        let mut server = Server::listen("127.0.0.1:0", rules, &run).unwrap();
        server.pacer().speed = speed;
        let (at, stop) = (server.address().unwrap(), Arc::<std::sync::atomic::AtomicBool>::default());
        let ends = stop.clone();
        let thread = thread::spawn(move || {
            while !ends.load(std::sync::atomic::Ordering::Relaxed) { server.step(&mut run, Wait::from_millis(20)).unwrap(); }
            run
        });
        Self { at, stop, thread }
    }
    fn end(self) -> Run { self.stop.store(true, std::sync::atomic::Ordering::Relaxed); self.thread.join().unwrap() }
}

fn go(forward: f64) -> Action { Action::Velocity(VelocityCommand { forward, ..Default::default() }) }

#[test]
fn a_robot_stops_when_nobody_steers_it_any_more() {
    let hosted = Hosted::new(Rules::default(), 1.0);
    let wants = Wants { truth: Some(TICK), ..Default::default() };
    let mut watcher = Session::connect(hosted.at, "watcher", wants).unwrap();
    let mut speeds = |least: Wait| {
        let end = Instant::now() + least;
        let mut last = [0.0; 2];
        while Instant::now() < end {
            if let Some(Tell::Truth(truth)) = watcher.next(Wait::from_millis(20).as_nanos().try_into().map(Duration::from_nanos).unwrap()).unwrap() { last = [0, 1].map(|i| truth.robots[i].1.linear.norm()) }
        }
        last
    };
    let mut driver = Session::connect(hosted.at, "driver", Wants::default()).unwrap();
    // It says one thing only, and is still there.
    driver.send(RobotId(0), go(0.4)).unwrap();
    assert!(speeds(Wait::from_millis(350))[0] > 0.2);
    assert_eq!(speeds(Wait::from_millis(900)), [0.0; 2]);
    // One that leaves takes its hands off at once, and a stop of another program counts as much.
    let mut brief = Session::connect(hosted.at, "brief", Wants::default()).unwrap();
    for _ in 0..4 { driver.send(RobotId(0), go(0.2)).unwrap(); brief.send(RobotId(1), go(0.2)).unwrap(); assert!(speeds(Wait::from_millis(200)).iter().all(|v| *v > 0.05)) }
    drop(brief);
    driver.send(RobotId(0), Action::Stop).unwrap();
    let [red, blue] = speeds(Wait::from_millis(450));
    assert!(red == 0.0 && blue == 0.0, "{red} {blue}");
    hosted.end();
    let over = loop { if let Err(error) = watcher.next(SECOND) { break error } };
    assert!(matches!(over, Error::Over), "{over}");
}

#[test]
fn the_clock_can_be_paused_and_hurried_from_outside() {
    let hosted = Hosted::new(Rules::default(), 1.0);
    let mut session = Session::connect(hosted.at, "clock", Wants { truth: Some(Duration::from_millis(10)), ..Default::default() }).unwrap();
    let passes = |session: &mut Session, real: u64| {
        session.news().unwrap();
        let (begin, start) = (Instant::now(), session.time());
        while begin.elapsed() < Wait::from_millis(real) { session.next(Duration::from_millis(5)).unwrap(); }
        (session.time() - start).as_secs::<f64>() / begin.elapsed().as_secs_f64()
    };
    let usual = passes(&mut session, 400);
    session.clock(ClockCommand::Speed(5.0)).unwrap();
    let fast = passes(&mut session, 400);
    session.clock(ClockCommand::Pause).unwrap();
    passes(&mut session, 50);
    let paused = passes(&mut session, 200);
    session.clock(ClockCommand::Advance(SECOND)).unwrap();
    let moved = passes(&mut session, 200) * 0.2;
    assert!((0.7..1.3).contains(&usual) && (3.5..6.5).contains(&fast) && paused == 0.0 && (0.98..1.05).contains(&moved), "{usual} {fast} {paused} {moved}");
    hosted.end();
}

#[test]
fn what_cannot_be_done_is_said() {
    let hosted = Hosted::new(Rules { truth: false, most: 2, ..Default::default() }, 1.0);
    let refused = |wants| match Session::connect(hosted.at, "x", wants) { Err(Error::Refused(why)) => why, other => panic!("{:?}", other.map(|_| ())) };
    assert_eq!(refused(Wants { truth: Some(SECOND), ..Default::default() }), "nobody is told the truth here");
    let mut one = Session::connect(hosted.at, "one", Wants::default()).unwrap();
    let _two = Session::connect(hosted.at, "two", Wants::default()).unwrap();
    assert_eq!(refused(Wants::default()), "there is no room for another session");

    let mut why = |action| { one.send(one.robot("blue").unwrap(), action).unwrap(); match one.next(SECOND * 2).unwrap() { Some(Tell::Refused(why)) => why, other => panic!("{other:?}") } };
    assert_eq!(why(Action::Thrusts([1.0; 4])), "blue: a differential-drive robot cannot obey a thrust command");
    assert_eq!(why(Action::Goal(Transform3::identity())), "blue: waypoints, goals and exploring need a navigator, and nothing here has one");
    // What is wrong in itself is not even sent.
    assert!(matches!(one.send(RobotId(0), go(f64::NAN)), Err(Error::NotFinite)));
    assert!(matches!(one.send(RobotId(7), go(0.0)), Err(Error::NoSuchRobot(7))));
    assert!(matches!(one.robot("green"), Err(Error::NoSuchName(_))));
    assert!(matches!(one.advance(TICK), Err(Error::NotHoldingTheClock)));
    hosted.end();
}

#[test]
fn a_stranger_is_shown_out_and_harms_nothing() {
    let hosted = Hosted::new(Rules::default(), 1.0);
    let says = |bytes: &[u8]| {
        let mut stream = TcpStream::connect(hosted.at).unwrap();
        stream.write_all(bytes).unwrap();
        let mut back = vec![];
        let _ = stream.read_to_end(&mut back);
        back
    };
    assert_eq!(says(b"GET / HTTP/1.1\r\nHost: localhost\r\n\r\n"), b"TJLK\x01\x00");
    says(b"TJLK\x02\x00");
    // A message that says it is four gigabytes long.
    says(b"TJLK\x01\x00\xff\xff\xff\xff");
    // A server of another release is named as such, and one that is none too.
    let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
    for (greeting, theirs) in [(b"TJLK\x09\x00", Some(9)), (b"HTTP/1", None)] {
        let at = listener.local_addr().unwrap();
        let client = thread::spawn(move || Session::connect(at, "x", Wants::default()).map(|_| ()).unwrap_err());
        let (mut stream, _) = listener.accept().unwrap();
        stream.write_all(greeting).unwrap();
        match (client.join().unwrap(), theirs) {
            (Error::OtherSchema { ours: SCHEMA, theirs: 9 }, Some(9)) | (Error::NotALink, None) => {}
            (error, _) => panic!("{error}"),
        }
    }
    assert!(Session::connect(hosted.at, "one of us", Wants::default()).is_ok());
    hosted.end();
}

#[test]
fn a_pipe_does_as_well_as_a_socket() {
    let mut run = Run::new(hall(5)).unwrap();
    let mut server = Server::new(Rules::default(), &run);
    let [here, there] = Wire::pair().unwrap();
    server.host().add(here);
    let client = thread::spawn(move || {
        let mut session = Session::over(there, "inside", Wants { readings: Readings::All, clock: true, ..Default::default() }).unwrap();
        session.advance(SECOND * 5).unwrap().iter().filter(|tell| matches!(tell, Tell::Reading(..))).count()
    });
    assert!(server.wait_for(1, &run, Wait::from_secs(20)));
    while !run.done() { assert!(server.step(&mut run, Wait::from_secs(20)).unwrap().is_some()) }
    server.step(&mut run, Wait::from_millis(100)).unwrap();
    assert_eq!(client.join().unwrap(), 100);
}

/// How long a round trip takes, and how much goes through.
#[test]
#[ignore = "measures"]
fn speed() {
    let mut run = Run::new(hall(600)).unwrap();
    let mut server = Server::listen("127.0.0.1:0", Rules::default(), &run).unwrap();
    let at = server.address().unwrap();
    let program = thread::spawn(move || {
        let mut session = Session::connect(at, "clock", Wants { truth: Some(TICK), clock: true, ..Default::default() }).unwrap();
        let mut trips: Vec<_> = (0..20_000).map(|_| {
            let begin = Instant::now();
            session.send(RobotId(0), go(0.1)).unwrap();
            session.advance(Duration::from_millis(10)).unwrap();
            begin.elapsed()
        }).collect();
        trips.sort_unstable();
        println!("order, step and answer: {:?} in the middle, 99 of 100 within {:?}", trips[10_000], trips[19_800]);
    });
    server.wait_for(1, &run, Wait::from_secs(5));
    let mut steps = Duration::ZERO;
    while !program.is_finished() { if server.step(&mut run, Wait::from_millis(20)).unwrap().is_some() { steps = steps + Duration::from_millis(10) } }
    program.join().unwrap();
    // The same steps without a link.
    let mut alone = Run::new(hall(600)).unwrap();
    let begin = Instant::now();
    for _ in 0..20_000 { alone.send(RobotId(0), go(0.1)).unwrap(); alone.step().unwrap(); }
    println!("the step alone: {:?}", begin.elapsed() / 20_000);

    // Clouds of 16 rings and 28,800 points, as fast as they can go.
    let info = SensorInfo { name: "red/top".into(), robot: RobotId(0), body_to_sensor: Transform3::identity(), every: TICK };
    let mut host = Host::listen("127.0.0.1:0", Rules { waiting: 256 << 20, ..Default::default() }, Welcome { robots: vec!["red".into()], sensors: vec![info], ..Default::default() }).unwrap();
    let at = host.address().unwrap();
    let mut draws = Rng::new(1);
    let points = (0..28_800).map(|_| Point3::new(draws.uniform(), draws.uniform(), draws.uniform())).collect();
    let cloud = Tell::Reading(0, Stamped { time: Time::ZERO, frame: FrameId::named("top"), value: Reading::Cloud(PointCloud { points, ..Default::default() }) });
    let program = thread::spawn(move || {
        let mut session = Session::connect(at, "clouds", Wants { readings: Readings::All, ..Default::default() }).unwrap();
        let (mut begin, mut count) = (None, 0);
        while count < 300 { if let Some(Tell::Reading(..)) = session.next(SECOND).unwrap() { begin.get_or_insert_with(Instant::now); count += 1 } }
        begin.unwrap().elapsed()
    });
    let Some(Heard::Joined(number, _)) = host.hear(Wait::from_secs(5)) else { panic!() };
    for _ in 0..300 { host.tell(number, &cloud) }
    let took = program.join().unwrap();
    println!("{:.0} clouds a second, {:.0} MB/s", 299.0 / took.as_secs_f64(), 299.0 * 28_800.0 * 24.0 / took.as_secs_f64() / 1e6);
}
