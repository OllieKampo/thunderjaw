//! Goals and exploring, ordered from another program.
use std::time::Duration as Wait;
use std::thread;
use thunderjaw_control::PurePursuit;
use thunderjaw_core::*;
use thunderjaw_link::*;
use thunderjaw_mapping::{DistanceField, MapSettings, OccupancyGrid};
use thunderjaw_nav::{Among, Around, FrontierBoard, Navigator, Pilot, Shift};
use thunderjaw_planning::{DStarLite, DynamicWindow};
use thunderjaw_sim::*;

const RADIUS: f64 = 0.3;
const TICK: Duration = Duration::from_millis(20);
/// So many rooms in a row, each 4.6 m by 9 m.
fn area(rooms: usize) -> Bounds<2> { Bounds::new([-0.5; 2], [4.6 * rooms as f64 + 0.5, 9.5]) }

/// Rooms side by side with a door from each to the next, and rovers at both ends and in the middle.
fn site(rooms: usize, robots: usize) -> Scenario {
    let mut s = Scenario { duration: Duration::from_millis(120_000), step: Duration::from_millis(10), ..Scenario::default() };
    let long = 4.6 * rooms as f64;
    let mut wall = |x: [f64; 2], y: [f64; 2]| {
        s.world.add(Shape::Box { size: Vector3::new(x[1] - x[0], y[1] - y[0], 1.0) }, At::new((x[0] + x[1]) / 2.0, (y[0] + y[1]) / 2.0, 0.0).raised(0.5));
    };
    for y in [-0.2, 9.0] { wall([-0.2, long + 0.2], [y, y + 0.2]) }
    for x in [-0.2, long] { wall([x, x + 0.2], [0.0, 9.0]) }
    for i in 1..rooms {
        let (x, door) = (4.6 * i as f64, if i % 2 == 1 { 2.0 } else { 6.0 });
        wall([x - 0.1, x + 0.1], [0.0, door]);
        wall([x - 0.1, x + 0.1], [door + 1.2, 9.0]);
    }
    for (name, x, y) in [("red", 1.5, 1.5), ("blue", long - 1.5, 7.0), ("green", long / 2.0, 4.0)].into_iter().take(robots) {
        let rover = s.add_robot(name, DiffDrive::default(), At::new(x, y, 0.3));
        rover.body = Some(SolidSpec { shape: Shape::Cylinder { radius: RADIUS, height: 0.5 }, at: At::default().raised(0.3) });
        rover.mount("lidar", Lidar2 { beam: Beam { max_range: 12.0, ..Lidar2::default().beam }, ..Lidar2::default() }, 10.0, At::default().raised(0.45));
    }
    s
}

fn pilot(rooms: usize) -> Pilot {
    let mut navigator = Navigator::new(DStarLite { cell: 0.1 }, PurePursuit::default(), RADIUS, area(rooms));
    navigator.window = Some(DynamicWindow { size: 0.35, ..Default::default() });
    Pilot::new(navigator)
}

/// One robot with its own map, whichever program it runs in. A real one would take its pose from SLAM.
struct Rover { id: RobotId, map: OccupancyGrid, field: DistanceField<2>, changed: Vec<Bounds<2>>, shift: Shift }

impl Rover {
    fn new(id: RobotId, area: &Bounds<2>) -> Self {
        let map = OccupancyGrid::new(MapSettings::default()).unwrap();
        let field = DistanceField::new(&map.hopeful(), map.grid_over(area), 1.0).unwrap();
        Self { id, map, field, changed: vec![], shift: Shift::default() }
    }

    fn look(&mut self, scan: &LaserScan, pose: &Transform3, board: &FrontierBoard, now: Time) {
        let (mut scan, eye) = (scan.clone(), *pose * Transform3::from_translation(0.0, 0.0, 0.45));
        board.without_robots(&mut scan, &eye, self.id, now);
        let new = self.map.add_scan(&scan, &eye).unwrap();
        self.field.update(&self.map.hopeful(), &new);
        self.changed.extend(new);
    }

    fn drive(&mut self, pilot: &Pilot, pose: &Transform3, board: &mut FrontierBoard, now: Time) -> VelocityCommand {
        let around = Around::new(&self.field).changed(&self.changed);
        let among = Some(Among { board, me: self.id, now, shared_to_map: Transform3::identity() });
        let order = pilot.step(&mut self.shift, thunderjaw_nav::Scene { pose: *pose, known: Some(&self.map), around, among }, TICK).unwrap();
        self.changed.clear();
        order
    }
}

/// A program that has the robots: their pilots are here, and what they are to do comes from outside.
fn host(mut server: Server, mut run: Run) -> Run {
    let pilot = pilot(3);
    let mut rovers: Vec<_> = (0..run.simulation().robot_names().count() as u16).map(|i| Rover::new(RobotId(i), &pilot.navigator.bounds)).collect();
    let lidars: Vec<_> = rovers.iter().map(|rover| run.simulation().sensor_on::<LaserScan>(rover.id).unwrap()).collect();
    let mut board = FrontierBoard::default();
    for rover in &rovers { server.drives(rover.id) }
    server.wait_for(1, &run, Wait::from_secs(20));
    while !run.done() && server.host().sessions().next().is_some() {
        let Some(report) = server.step(&mut run, Wait::from_secs(1)).unwrap() else { break };
        let (now, asked) = (report.time, report.asked.clone());
        let scans: Vec<_> = lidars.iter().map(|lidar| report.readings_of(*lidar).last().map(|scan| scan.value.clone())).collect();
        let step = (now - Time::ZERO).as_nanos() / 10_000_000;
        for (rover, scan) in rovers.iter_mut().zip(scans) {
            let pose = run.simulation().robot(rover.id).unwrap().state().pose;
            for (_, order) in asked.iter().filter(|(robot, _)| *robot == rover.id) { pilot.take(&mut rover.shift, order).unwrap() }
            if let Some(scan) = scan { rover.look(&scan, &pose, &board, now) }
            if step < 15 || step % 2 != 0 { continue }
            let order = rover.drive(&pilot, &pose, &mut board, now);
            run.send(rover.id, Action::Velocity(order)).unwrap();
            if step % 10 == 0 { server.tell(Telemetry { robot: rover.id, time: now, pose, velocity: order, activity: rover.shift.activity() }) }
        }
    }
    run
}

#[test]
fn an_outside_program_sends_robots_exploring_and_then_to_their_places() {
    let run = Run::new(site(3, 3)).unwrap();
    let server = Server::listen("127.0.0.1:0", Rules::default(), &run).unwrap();
    let at = server.address().unwrap();
    let hosting = thread::spawn(move || host(server, run));
    let mut fleet = Session::connect(at, "fleet", Wants { clock: true, truth: Some(Duration::from_millis(1000)), ..Default::default() }).unwrap();
    let robots = ["red", "blue", "green"].map(|name| fleet.robot(name).unwrap());
    // Orders for all, and then their telemetry until all have done what they were told.
    let mut until = |orders: [Action; 3], done: Activity| {
        for (robot, order) in robots.into_iter().zip(orders) { fleet.send(robot, order).unwrap() }
        let mut doing = [const { Activity::Idle }; 3];
        let mut bumps = 0;
        for _ in 0..600 {
            for tell in fleet.advance(Duration::from_millis(100)).unwrap() {
                match tell {
                    Tell::Telemetry(robot) => doing[usize::from(robot.robot.0)] = robot.activity,
                    Tell::Bump(..) => bumps += 1,
                    Tell::Refused(why) => panic!("{why}"),
                    _ => {}
                }
            }
            if doing.iter().all(|now| *now == done) { return (bumps, fleet.time()) }
        }
        panic!("{doing:?}");
    };
    let (bumps, explored) = until([Action::Explore, Action::Explore, Action::Explore], Activity::Explored);
    // Each into another's room, through the same two doors.
    let goal = |x: f64, y: f64| Action::Waypoint(Point3::new(x, y, 0.0));
    let (more, there) = until([goal(12.0, 2.0), goal(7.0, 7.0), goal(1.5, 4.0)], Activity::Arrived);
    println!("explored after {:?}, all there after {:?}", explored - Time::ZERO, there - Time::ZERO);
    assert_eq!(bumps + more, 0);
    drop(fleet);
    let run = hosting.join().unwrap();
    for (robot, place) in robots.into_iter().zip([[12.0, 2.0], [7.0, 7.0], [1.5, 4.0]]) {
        let at = run.simulation().robot(robot).unwrap().state().pose.translation;
        assert!((at.x - place[0]).hypot(at.y - place[1]) < 0.25, "{robot:?} {at}");
    }
}

/// Explores with one robot from a program of its own, and knows of the others by their posts alone.
fn explore_from_afar(at: std::net::SocketAddr, name: &str, rooms: usize) -> (Rover, Time) {
    let wants = Wants { readings: Readings::Of(vec![name.into()]), truth: Some(TICK), clock: true };
    let mut session = Session::connect(at, name, wants).unwrap();
    let pilot = pilot(rooms);
    let me = session.robot(name).unwrap();
    let mut rover = Rover::new(me, &pilot.navigator.bounds);
    pilot.take(&mut rover.shift, &Action::Explore).unwrap();
    let (mut board, mut pose, mut done) = (FrontierBoard::default(), Transform3::identity(), None);
    for tick in 1.. {
        let news = session.advance(TICK).unwrap();
        let now = session.time();
        for tell in &news { match tell { Tell::Truth(truth) => pose = truth.robots[usize::from(me.0)].0, Tell::Post(post) => board.put(post.clone()), Tell::Refused(why) => panic!("{why}"), _ => {} } }
        for tell in &news { if let Tell::Reading(_, Stamped { value: Reading::Scan(scan), .. }) = tell { rover.look(scan, &pose, &board, now) } }
        if tick < 8 { continue }
        let order = rover.drive(&pilot, &pose, &mut board, now);
        session.send(me, Action::Velocity(order)).unwrap();
        // Five times a second it tells the others where it is, where it is going, and what is new on its map.
        if tick % 10 == 0 { session.post(board.news(me).unwrap()).unwrap() }
        if rover.shift.activity() == Activity::Explored { done.get_or_insert(now); }
        // It stays until the others are done as well, since the clock waits for it.
        if tick == 3000 { return (rover, done.unwrap_or_else(|| panic!("{name} never got to the end"))) }
    }
    unreachable!()
}

#[test]
fn robots_in_programs_of_their_own_share_out_a_place() {
    const ROOMS: usize = 6;
    let explore = |robots: usize| {
        let mut run = Run::new(site(ROOMS, robots)).unwrap();
        let mut server = Server::listen("127.0.0.1:0", Rules::default(), &run).unwrap();
        let at = server.address().unwrap();
        let programs: Vec<_> = ["red", "blue"].into_iter().take(robots).map(|name| thread::spawn(move || explore_from_afar(at, name, ROOMS))).collect();
        assert!(server.wait_for(robots, &run, Wait::from_secs(20)));
        let mut touches = 0;
        while programs.iter().any(|program| !program.is_finished()) { touches += server.step(&mut run, Wait::from_millis(200)).unwrap().map_or(0, |report| report.collisions.len()) }
        assert_eq!(touches, 0);
        programs.into_iter().map(|program| program.join().unwrap()).collect::<Vec<_>>()
    };
    let alone = explore(1);
    let both = explore(2);
    let seconds = |rovers: &[(Rover, Time)]| rovers.iter().map(|(_, done)| (*done - Time::ZERO).as_secs::<f64>()).fold(0.0, f64::max);
    println!("alone {:.1} s, two programs {:.1} s", seconds(&alone), seconds(&both));
    assert!(seconds(&both) < 0.75 * seconds(&alone));
    // Between them they have seen all of the rooms, and neither of them has alone.
    let open = |x: i32, y: i32| Point2::new(f64::from(x) * 0.25 + 0.5, f64::from(y) * 0.25 + 0.5);
    let places: Vec<_> = (0..106).flat_map(|x| (0..32).map(move |y| open(x, y))).filter(|place| (place.x / 4.6 - (place.x / 4.6).round()).abs() > 0.05).collect();
    let unseen = |rovers: &[&Rover]| places.iter().filter(|place| rovers.iter().all(|rover| Occupancy::<2>::state(&rover.map, place) == CellState::Unknown)).count();
    let (red, blue) = (&both[0].0, &both[1].0);
    assert_eq!((unseen(&[red, blue]), unseen(&[&alone[0].0])), (0, 0));
    assert!(unseen(&[red]) * 5 > places.len() && unseen(&[blue]) * 5 > places.len(), "{} {} of {}", unseen(&[red]), unseen(&[blue]), places.len());
}
