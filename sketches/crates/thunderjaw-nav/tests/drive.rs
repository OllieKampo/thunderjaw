//! Robots in the simulator that the navigator takes to their goals.
use thunderjaw_control::{PurePursuit, Stanley};
use thunderjaw_core::{Bounds, Duration, Float, Occupancy, Point2, Rng, Rotation, Transform3, Vector3};
use thunderjaw_nav::{Around, Error, Failure, Goal, Navigator, State, Trip};
use thunderjaw_planning::{AStar, DStarLite, Planner, RrtStar, ThetaStar, Why};
use thunderjaw_sim::{Ackermann, DiffDrive, Flying, Generated, Kinematic, Place, Quadrotor, Robot, Solid, World, WorldGen};

const MS: Duration = Duration::from_millis(1);
const DT: Duration = Duration::from_millis(20);
const RADIUS: f64 = 0.3;

fn places() -> [Place; 3] {
    [Place::Office { rooms: [4, 3], door_width: 1.0 }, Place::Warehouse { aisle_width: 1.6, shelf_depth: 0.8 }, Place::Hall { crates: 40 }]
}

fn made(place: &Place, seeds: std::ops::Range<u64>) -> impl Iterator<Item = Generated> {
    seeds.filter_map(|seed| WorldGen { place: place.clone(), size: [30.0, 20.0], seed, robot_radius: 0.4 }.build().ok())
}

fn navigator<T: Float>(planner: impl Planner<2, T> + Send + Sync + 'static) -> Navigator<2, T> {
    Navigator::new(planner, PurePursuit::default(), T::lit(RADIUS), Bounds::new([T::zero(); 2], [T::lit(30.0), T::lit(20.0)]))
}

fn standing<T: Float>(x: f64, y: f64, yaw: f64) -> Transform3<T> {
    Transform3::new(Rotation::from_euler_angles(T::zero(), T::zero(), T::lit(yaw)), Vector3::new(T::lit(x), T::lit(y), T::zero()))
}

fn two_wheels<T: Float>(start: Transform3<T>) -> Kinematic<DiffDrive<T>, T> {
    let body = Solid::new(thunderjaw_sim::Shape::Cylinder { radius: T::lit(RADIUS), height: T::lit(0.3) }, Transform3::from_translation(T::zero(), T::zero(), T::lit(0.2)));
    Kinematic::new(DiffDrive::default(), start).with_body(body)
}

#[derive(Debug, Default)]
struct Driven { seconds: f64, state: Option<State>, touches: u32, searches: u32, off: f64, least: f64 }

/// What happens to the world during a step, given the time, the trip and the robot's true pose.
/// It tells which boxes changed.
type Happens<'a, T> = Box<dyn FnMut(f64, &Trip<2, T>, &Transform3<T>, &mut World) -> Vec<Bounds<2, T>> + 'a>;

struct Drive<'a, T: Float> { noise: f64, late: u32, happens: Happens<'a, T>, limit: f64 }
impl<T: Float> Default for Drive<'_, T> { fn default() -> Self { Self { noise: 0.0, late: 0, happens: Box::new(|_, _, _, _| vec![]), limit: 300.0 } } }

impl<T: Float> Drive<'_, T> {
    /// Drives until the trip is over. `late` is how many steps a search takes beside the driving.
    fn go(mut self, navigator: &Navigator<2, T>, robot: &mut dyn Robot<T>, world: &mut World, goal: Goal<2, T>) -> Driven {
        let mut trip = navigator.start(goal).unwrap();
        let (mut rng, mut driven, mut out) = (Rng::new(1), Driven { least: f64::INFINITY, ..Driven::default() }, None);
        let mut touched = false;
        for k in 0..(self.limit / 0.02) as u32 {
            driven.seconds = f64::from(k) * 0.02;
            let mut pose = robot.state().pose;
            let changed = (self.happens)(driven.seconds, &trip, &pose, world);
            let mut some = || rng.gaussian(T::zero(), T::lit(self.noise));
            pose.translation += Vector3::new(some(), some(), T::zero());
            pose.rotation = Rotation::from_euler_angles(T::zero(), T::zero(), some()) * pose.rotation;
            let around = Around::new(&*world).changed(&changed);
            let order = if self.late == 0 { navigator.step(&mut trip, &pose, &around, DT).unwrap() } else {
                let order = navigator.drive(&mut trip, &pose, &around, DT).unwrap();
                if let Some(search) = navigator.search(&mut trip) { out = Some((k + self.late, search.run(navigator, &*world))) }
                if out.as_ref().is_some_and(|(when, _)| *when <= k) { navigator.take(&mut trip, out.take().unwrap().1) }
                order
            };
            if trip.state().is_over() { break }
            robot.command(&thunderjaw_core::Action::Velocity(order)).unwrap();
            let mut touch = false;
            for _ in 0..20 { touch |= robot.advance(world, MS).unwrap().is_some() }
            driven.touches += u32::from(touch && !touched);
            touched = touch;
            let at = robot.state().pose.translation;
            let room: Option<T> = world.clearance(&Point2::new(at.x, at.y));
            driven.least = driven.least.min(room.unwrap().to_f64());
        }
        let status = trip.status();
        (driven.state, driven.searches) = (Some(status.state), status.searches);
        driven.off = (robot.state().pose.translation.xy() - goal.place.coords).norm().to_f64();
        driven
    }
}

fn show(name: &str, runs: &[Driven]) {
    let n = runs.len() as f64;
    let good = runs.iter().filter(|r| r.state == Some(State::Arrived) && r.touches == 0).count();
    println!("{name:60} {good} of {n}, {:5.1} s, {:4.1} searches, end {:4.1} cm, room {:4.1} cm",
        runs.iter().map(|r| r.seconds).sum::<f64>() / n, runs.iter().map(|r| f64::from(r.searches)).sum::<f64>() / n,
        runs.iter().map(|r| r.off).fold(0.0, f64::max) * 100.0, (runs.iter().map(|r| r.least).fold(9.0, f64::min) - RADIUS) * 100.0);
    for r in runs.iter().filter(|r| r.state != Some(State::Arrived) || r.touches > 0) { println!("   {r:?}") }
}

/// Every so many seconds a crate stands on the way, so many metres ahead of the robot, and is
/// gone again some seconds later.
fn crates<'a, T: Float>(every: f64, stays: f64, ahead: f64, tell: bool) -> Happens<'a, T> {
    let (mut next, mut there) = (every, std::collections::VecDeque::<(f64, _, _, _)>::new());
    Box::new(move |time, trip, pose, world| {
        let area = |x: T, y: T| { let half = T::lit(0.2); Bounds::new([x - half, y - half], [x + half, y + half]) };
        let mut changed = vec![];
        while there.front().is_some_and(|(gone, ..)| *gone <= time) {
            let Some((_, id, x, y)) = there.pop_front() else { break };
            world.place(id, Transform3::from_translation(T::lit(-50.0), T::zero(), T::zero()));
            changed.push(area(x, y));
        }
        let far = |p: &Transform3<T>| (p.translation - pose.translation).norm().to_f64();
        if let Some(path) = trip.path().filter(|_| time >= next && trip.state() == State::Driving) {
            let near = (0..path.poses.len()).min_by(|a, b| far(&path.poses[*a]).total_cmp(&far(&path.poses[*b]))).unwrap();
            if let Some(place) = path.poses[near..].iter().find(|p| far(p) >= ahead) {
                next += every;
                let (x, y) = (place.translation.x, place.translation.y);
                there.push_back((time + stays, world.add(Solid::block([T::lit(0.4), T::lit(0.4), T::one()], x, y, T::zero())), x, y));
                changed.push(area(x, y));
            }
        }
        if tell { changed } else { vec![] }
    })
}

fn arrives<T: Float>(name: &str, noise: f64, late: u32, planner: impl Planner<2, T> + Send + Sync + Copy + 'static, seeds: std::ops::Range<u64>, happens: impl Fn() -> Happens<'static, T>) -> Vec<Driven> {
    let mut all = vec![];
    for place in places() {
        let mut navigator = navigator(planner);
        navigator.lead = DT * i64::from(late);
        let runs: Vec<_> = made(&place, seeds.clone()).map(|mut m| {
            let mut robot = two_wheels(standing(m.start.x, m.start.y, 1.0));
            let goal = Goal::at([T::lit(m.goal.x), T::lit(m.goal.y)]).facing(T::lit(-1.0));
            Drive { noise, late, happens: happens(), ..Default::default() }.go(&navigator, &mut robot, &mut m.world, goal)
        }).collect();
        show(&format!("{name:9} noise {noise} late {late} {place:?}"), &runs);
        all.extend(runs);
    }
    all
}

fn nothing<'a, T: Float>() -> Happens<'a, T> { Box::new(|_, _, _, _| vec![]) }

#[test]
#[ignore]
fn measure() {
    std::thread::scope(|all| {
        for (noise, late) in [(0.0, 0), (0.02, 0), (0.05, 0), (0.0, 10)] {
            all.spawn(move || {
                arrives::<f64>("A*", noise, late, AStar { cell: 0.1, weight: 1.0 }, 0..12, nothing);
                arrives::<f64>("Theta*", noise, late, ThetaStar { cell: 0.1, ..Default::default() }, 0..12, nothing);
                arrives::<f64>("D* Lite", noise, late, DStarLite { cell: 0.1 }, 0..12, nothing);
                arrives::<f64>("RRT*", noise, late, RrtStar::default(), 0..12, nothing);
            });
        }
    });
}

#[test]
#[ignore]
fn measure_crates() {
    std::thread::scope(|all| {
        for tell in [true, false] {
            for (noise, late) in [(0.02, 0), (0.02, 10)] {
                all.spawn(move || {
                    let name = |planner| format!("{planner} told {tell}");
                    arrives::<f64>(&name("A*"), noise, late, AStar { cell: 0.1, weight: 1.0 }, 0..6, || crates(8.0, 5.0, 1.5, tell));
                    arrives::<f64>(&name("D*"), noise, late, DStarLite { cell: 0.1 }, 0..6, || crates(8.0, 5.0, 1.5, tell));
                });
            }
        }
    });
}

fn good(runs: &[Driven]) { for r in runs { assert!(r.state == Some(State::Arrived) && r.touches == 0 && r.off < 0.12, "{r:?}") } }

#[test]
fn it_reaches_its_goal() {
    good(&arrives::<f64>("Theta*", 0.02, 0, ThetaStar { cell: 0.1, ..Default::default() }, 0..3, nothing));
    good(&arrives::<f32>("D* Lite", 0.0, 10, DStarLite { cell: 0.1 }, 0..3, nothing));
}

#[test]
fn it_goes_round_what_is_put_in_its_way() {
    good(&arrives::<f64>("told", 0.02, 0, DStarLite { cell: 0.1 }, 0..2, || crates(8.0, 5.0, 1.5, true)));
    good(&arrives::<f64>("not told", 0.02, 10, AStar { cell: 0.1, weight: 1.0 }, 0..2, || crates(8.0, 5.0, 1.5, false)));
}

/// Two rooms of 5 m, and a wall between them with a door of 1 m at each of these places.
fn rooms(doors: &[f64]) -> World {
    let mut world = World::new();
    let mut wall = |low: [f64; 2], high: [f64; 2]| { world.add(Solid::block([high[0] - low[0], high[1] - low[1], 1.0], (low[0] + high[0]) * 0.5, (low[1] + high[1]) * 0.5, 0.0)); };
    for (low, high) in [([0.0, 0.0], [10.0, 0.1]), ([0.0, 4.9], [10.0, 5.0]), ([0.0, 0.0], [0.1, 5.0]), ([9.9, 0.0], [10.0, 5.0])] { wall(low, high) }
    let mut from = 0.0;
    for door in doors { wall([4.9, from], [5.1, door - 0.5]); from = door + 0.5 }
    wall([4.9, from], [5.1, 5.0]);
    world
}
fn door(y: f64) -> (Solid<f64>, Bounds<2, f64>) { (Solid::block([0.1, 1.0, 1.0], 5.0, y, 0.0), Bounds::new([4.95, y - 0.5], [5.05, y + 0.5])) }
fn at_rooms() -> (Navigator, Kinematic<DiffDrive>, Goal) {
    let mut navigator = navigator(DStarLite { cell: 0.1 });
    navigator.bounds = Bounds::new([0.0, 0.0], [10.0, 5.0]);
    (navigator, two_wheels(standing(1.0, 1.0, 0.0)), Goal::at([9.0, 1.0]))
}

#[test]
fn it_waits_at_a_closed_door_as_long_as_it_has_patience() {
    for opens in [Some(12.0), None] {
        let (navigator, mut robot, goal) = at_rooms();
        let (mut closed, mut waited) = (None, 0.0);
        let happens: Happens<f64> = Box::new(|time, trip, pose, world| {
            let (solid, area) = door(1.0);
            if trip.state() == State::Blocked && trip.path().is_none() { waited += 0.02; assert!((4.5..4.65).contains(&pose.translation.x), "{pose:?}") }
            if closed.is_none() && time > 1.0 { closed = Some(world.add(solid)); return vec![area] }
            if opens.is_some_and(|opens| (time - opens).abs() < 0.01) { world.place(closed.unwrap(), Transform3::from_translation(-9.0, 0.0, 0.0)); return vec![area] }
            vec![]
        });
        let r = Drive { happens, ..Default::default() }.go(&navigator, &mut robot, &mut rooms(&[1.0]), goal);
        println!("{r:?} waited {waited:.1}");
        let state = if opens.is_some() { State::Arrived } else { State::Failed(Failure::NoWay(Why::NoPath)) };
        assert!(r.state == Some(state) && r.touches == 0);
        if opens.is_none() { assert!((9.0..10.1).contains(&waited)) }
    }
}

#[test]
fn it_takes_another_door_and_comes_back_if_the_first_one_opens() {
    let mut took = vec![];
    for (closes, opens) in [(None, None), (Some(2.0), None), (Some(2.0), Some(4.0))] {
        let (navigator, mut robot, goal) = at_rooms();
        let (mut id, mut through) = (None, 0.0);
        let happens: Happens<f64> = Box::new(|time, _, pose, world| {
            let (solid, area) = door(1.0);
            if pose.translation.x < 5.0 { through = pose.translation.y }
            if id.is_none() && closes.is_some_and(|closes| time > closes) { id = Some(world.add(solid)); return vec![area] }
            if opens.is_some_and(|opens: f64| (time - opens).abs() < 0.01) { world.place(id.unwrap(), Transform3::from_translation(-9.0, 0.0, 0.0)); return vec![area] }
            vec![]
        });
        let r = Drive { happens, ..Default::default() }.go(&navigator, &mut robot, &mut rooms(&[1.0, 4.0]), goal);
        println!("{r:?} through the door at {through:.1}");
        good(&[Driven { seconds: r.seconds, ..r }]);
        took.push((r.seconds, through));
    }
    assert!(took[0].1 < 1.5 && took[1].1 > 3.5 && took[2].1 < 1.5);
    assert!(took[0].0 < took[2].0 && took[2].0 < took[1].0);
}

#[test]
fn it_says_why_it_cannot_arrive() {
    let failed = |change: &dyn Fn(&mut Navigator), world: &mut World, goal| {
        let (mut navigator, mut robot, _) = at_rooms();
        change(&mut navigator);
        let r = Drive::default().go(&navigator, &mut robot, world, goal);
        println!("{r:?}");
        (r.state.unwrap(), r.seconds, r.off)
    };
    let (there, closed) = (Goal::at([9.0, 1.0]), &mut rooms(&[]));
    assert_eq!(failed(&|_| (), closed, there).0, State::Failed(Failure::NoWay(Why::NoPath)));
    assert_eq!(failed(&|n| n.nodes = 100, &mut rooms(&[1.0, 4.0]), there).0, State::Failed(Failure::NoWay(Why::Budget)));
    assert_eq!(failed(&|n| n.planner = Box::new(DStarLite { cell: 0.0 }), closed, there), (State::Failed(Failure::NoWay(Why::CellSize)), 0.0, 8.0));
    assert_eq!(failed(&|_| (), closed, Goal::at([4.7, 1.0])).0, State::Failed(Failure::NoWay(Why::GoalBlocked)));
    // The same goal, but near it is near enough.
    let (state, _, off) = failed(&|_| (), closed, Goal::at([4.7, 1.0]).within(0.4));
    assert!(state == State::Arrived && off < 0.4);
    // No time to wait at all.
    let (state, seconds, _) = failed(&|n| n.patience = Duration::ZERO, closed, there);
    assert!(state == State::Failed(Failure::NoWay(Why::NoPath)) && seconds < 0.05);
}

#[test]
fn it_notices_that_it_does_not_move() {
    // A wall that is not on its map.
    let (navigator, mut robot, goal) = at_rooms();
    let (map, mut truth) = (rooms(&[1.0]), rooms(&[1.0]));
    truth.add(door(1.0).0);
    let mut trip = navigator.start(goal).unwrap();
    let mut steps = 0;
    while !trip.state().is_over() {
        let order = navigator.step(&mut trip, &robot.state().pose, &Around::new(&map), DT).unwrap();
        robot.command(&thunderjaw_core::Action::Velocity(order)).unwrap();
        for _ in 0..20 { robot.advance(&truth, MS).unwrap(); }
        steps += 1;
    }
    println!("{steps} steps, {:?}", trip.status());
    assert_eq!(trip.state(), State::Failed(Failure::Stuck));
    assert_eq!(navigator.step(&mut trip, &robot.state().pose, &Around::new(&map), DT).unwrap(), Default::default());
}

#[test]
fn it_finds_its_way_out_of_a_tight_place() {
    // Nearer to the wall than it would plan, and facing it.
    for (x, y, yaw) in [(0.42, 2.5, 3.1), (0.41, 0.41, 3.9), (4.59, 3.0, 0.0)] {
        let (navigator, _, goal) = at_rooms();
        let r = Drive::default().go(&navigator, &mut two_wheels(standing(x, y, yaw)), &mut rooms(&[1.0]), goal);
        println!("{r:?}");
        good(&[r]);
    }
}

#[test]
fn a_bad_step_changes_nothing() {
    let (mut navigator, robot, goal) = at_rooms();
    let world = rooms(&[1.0]);
    let around = Around::new(&world);
    let pose = robot.state().pose;
    let mut trip = navigator.start(goal).unwrap();
    navigator.step(&mut trip, &pose, &around, DT).unwrap();
    let before = (trip.status(), trip.path().cloned());
    let nowhere = Transform3::from_translation(f64::NAN, 0.0, 0.0);
    assert!(matches!(navigator.step(&mut trip, &nowhere, &around, DT), Err(Error::NotFinite)));
    assert!(matches!(navigator.step(&mut trip, &pose, &around, Duration::from_millis(-1)), Err(Error::Backwards)));
    assert_eq!((trip.status(), trip.path().cloned()), before);
    assert!(matches!(navigator.start(Goal::at([f64::INFINITY, 0.0])), Err(Error::NotFinite)));
    navigator.pivots = false;
    assert!(matches!(navigator.start(goal.facing(1.0)), Err(Error::CannotTurn)));
}

#[test]
fn a_car_drives_through_a_hall() {
    for mut m in made(&places()[2], 0..4) {
        let body = Solid::new(thunderjaw_sim::Shape::Cylinder { radius: RADIUS, height: 0.3 }, Transform3::from_translation(0.0, 0.0, 0.2));
        let mut car = Kinematic::new(Ackermann::default(), standing(m.start.x, m.start.y, 0.6)).with_body(body);
        let mut navigator = navigator(ThetaStar { cell: 0.1, ..Default::default() });
        (navigator.tracker, navigator.pivots, navigator.room) = (Box::new(Stanley::default()), false, 0.3);
        let r = Drive { limit: 100.0, ..Default::default() }.go(&navigator, &mut car, &mut m.world, Goal::at([m.goal.x, m.goal.y]).within(0.2));
        println!("{r:?}");
        good(&[r]);
    }
}

#[test]
fn a_quadrotor_flies_round_what_appears() {
    let mut world = World::new();
    world.add(Solid::block([0.2, 6.0, 2.0], 5.0, 3.0, 0.0));
    let start = Transform3::from_translation(1.0, 3.0, 1.0);
    let mut craft = Flying::new(Quadrotor::default(), start);
    let mut navigator = Navigator::<3>::new(ThetaStar { cell: 0.25, ..Default::default() }, PurePursuit { delay: 0.33, ..Default::default() }, 0.35, Bounds::new([0.0, 0.0, 0.4], [10.0, 6.0, 5.0]));
    navigator.room = 0.15;
    let goal = Goal::at([9.0, 3.0, 1.0]).facing(1.0);
    let mut trip = navigator.start(goal).unwrap();
    let (mut steps, mut touches, mut least) = (0, 0, f64::INFINITY);
    while !trip.state().is_over() && steps < 3000 {
        let mut changed = vec![];
        if steps == 200 { world.add(Solid::block([1.0, 6.0, 1.0], 5.0, 3.0, 0.0)); changed.push(Bounds::new([4.5, 0.0, 0.0], [5.5, 6.0, 1.0])) }
        if steps == 150 {
            let mut top = Solid::block([0.2, 3.0, 1.0], 5.0, 4.5, 0.0);
            top.at.translation.z = 2.5;
            world.add(top);
            changed.push(Bounds::new([4.9, 3.0, 2.0], [5.1, 6.0, 3.0]));
        }
        let pose = craft.state().pose;
        let order = navigator.step(&mut trip, &pose, &Around::new(&world).changed(&changed), DT).unwrap();
        craft.command(&thunderjaw_core::Action::Velocity(order)).unwrap();
        for _ in 0..20 { touches += u32::from(craft.advance(&world, MS).unwrap().is_some()) }
        least = least.min(Occupancy::<3, f64>::clearance(&world, &pose.translation.into()).unwrap());
        steps += 1;
    }
    let end = craft.state().pose;
    println!("{:?} after {} steps, {touches} touches, room {least:.2}, at {:?} facing {:.2}", trip.status(), steps, end.translation, end.to_planar().angle);
    assert!(trip.state() == State::Arrived && touches == 0 && (end.translation - Vector3::new(9.0, 3.0, 1.0)).norm() < 0.12);
}

/// How long a step takes when nothing is searched for, and how long a search does.
#[test]
#[ignore]
fn how_long_it_takes() {
    let clock = std::time::Instant::now;
    let median = |mut times: Vec<f64>| { times.sort_by(f64::total_cmp); (times[times.len() / 2], times[times.len() * 99 / 100]) };
    for place in places() {
        for (name, planner) in [("A*", Box::new(AStar { cell: 0.1, weight: 1.0 }) as Box<dyn Planner<2> + Send + Sync>), ("D* Lite", Box::new(DStarLite { cell: 0.1 }))] {
            let mut navigator = navigator(AStar { cell: 0.1, weight: 1.0 });
            navigator.planner = planner;
            let (mut steps, mut firsts, mut others) = (vec![], vec![], vec![]);
            for mut m in made(&place, 0..4) {
                let mut robot = two_wheels(standing(m.start.x, m.start.y, 1.0));
                let mut trip = navigator.start(Goal::at([m.goal.x, m.goal.y])).unwrap();
                let mut drop = crates(8.0, 5.0, 1.5, true);
                for k in 0..5000 {
                    let pose = robot.state().pose;
                    let changed = drop(f64::from(k) * 0.02, &trip, &pose, &mut m.world);
                    let from = clock();
                    let order = navigator.drive(&mut trip, &pose, &Around::new(&m.world).changed(&changed), DT).unwrap();
                    steps.push(from.elapsed().as_secs_f64() * 1e6);
                    let from = clock();
                    if let Some(search) = navigator.search(&mut trip) {
                        let found = search.run(&navigator, &m.world);
                        navigator.take(&mut trip, found);
                        (if k == 0 { &mut firsts } else { &mut others }).push(from.elapsed().as_secs_f64() * 1e3);
                    }
                    if trip.state().is_over() { break }
                    robot.command(&thunderjaw_core::Action::Velocity(order)).unwrap();
                    for _ in 0..20 { robot.advance(&m.world, MS).unwrap(); }
                }
            }
            println!("{:60} step {:.0?} us, first search {:.0?} ms, later {:.0?} ms", format!("{name} {place:?}"), median(steps), median(firsts), median(others));
        }
    }
}
