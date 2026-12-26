//! Robots that meet each other on their way, and know of each other from a board alone.
use thunderjaw_control::PurePursuit;
use thunderjaw_core::*;
use thunderjaw_nav::*;
use thunderjaw_planning::{DStarLite, DynamicWindow};
use thunderjaw_sim::*;

const RADIUS: f64 = 0.3;
const DT: Duration = Duration::from_millis(20);

struct Site { world: World, size: [f64; 2] }

impl Site {
    fn new(long: f64, wide: f64) -> Self {
        let mut site = Self { world: World::new(), size: [long, wide] };
        for y in [-0.2, wide] { site.wall([0.0, long], [y, y + 0.2]) }
        for x in [-0.2, long] { site.wall([x, x + 0.2], [0.0, wide]) }
        site
    }
    fn wall(&mut self, x: [f64; 2], y: [f64; 2]) { self.world.add(Solid::block([x[1] - x[0], y[1] - y[0], 1.0], (x[0] + x[1]) / 2.0, (y[0] + y[1]) / 2.0, 0.0)); }
    /// Two rooms with a door between them.
    fn door(wide: f64) -> Self {
        let mut site = Self::new(10.0, 6.0);
        site.wall([4.9, 5.1], [0.0, 3.0 - wide / 2.0]);
        site.wall([4.9, 5.1], [3.0 + wide / 2.0, 6.0]);
        site
    }
}

#[derive(Debug)]
struct Met { doing: Vec<Activity>, seconds: f64, touches: usize, least: f64, ends: Vec<[f64; 2]> }

/// Robots that go from place to place, and one after the other gives its order.
fn meet(site: &Site, ways: &[([f64; 2], [f64; 2])]) -> Met {
    let trace = std::env::var("TRACE").is_ok();
    let mut s = Simulation::<f64>::new(site.world.clone(), Duration::from_millis(10), 1);
    let mut navigator = Navigator::new(DStarLite { cell: 0.1 }, PurePursuit::default(), RADIUS, Bounds::new([0.0; 2], site.size));
    navigator.window = Some(DynamicWindow { size: 0.35, ..Default::default() });
    let pilot = Pilot::new(navigator);
    let body = Solid::new(Shape::Cylinder { radius: RADIUS, height: 0.5 }, Transform3::from_translation(0.0, 0.0, 0.3));
    let mut robots: Vec<_> = ways.iter().enumerate().map(|(i, (from, to))| {
        let start = Transform3::new(Rotation::from_euler_angles(0.0, 0.0, (to[1] - from[1]).atan2(to[0] - from[0])), Vector3::new(from[0], from[1], 0.0));
        let id = s.add_robot(&format!("rover{i}"), Kinematic::new(DiffDrive::default(), start).with_body(body)).unwrap();
        let mut shift = Shift::default();
        pilot.take(&mut shift, &Action::Waypoint(Point3::new(to[0], to[1], 0.0))).unwrap();
        (id, shift)
    }).collect();
    let mut board = FrontierBoard::default();
    let mut met = Met { doing: vec![Activity::Idle; ways.len()], seconds: 0.0, touches: 0, least: f64::INFINITY, ends: vec![] };
    while met.doing.iter().any(|doing| !matches!(doing, Activity::Arrived | Activity::Failed(_))) && met.seconds < 120.0 {
        let report = s.run(DT).unwrap();
        met.touches += report.collisions.len();
        met.seconds = (report.time - Time::ZERO).as_secs();
        for (id, shift) in &mut robots {
            let pose = s.robot(*id).unwrap().state().pose;
            let among = Some(Among { board: &mut board, me: *id, now: report.time, shared_to_map: Transform3::identity() });
            let order = pilot.step(shift, thunderjaw_nav::Scene { pose, known: None, around: Around::new(&site.world), among }, DT).unwrap();
            s.send(*id, Action::Velocity(order)).unwrap();
            met.doing[usize::from(id.0)] = shift.activity();
            if trace && (met.seconds * 50.0).round() as u64 % 25 == 0 { println!("{:5.1} #{} ({:.2} {:.2}) v {:.2} w {:.2} {:?}", met.seconds, id.0, pose.translation.x, pose.translation.y, order.forward, order.turn, shift.activity()); if let Some(trip) = shift.trip() { println!("      ahead {:.2?}", trip.ahead().iter().map(|p| [p.x, p.y]).collect::<Vec<_>>()) } }
        }
        let at = |i: usize| s.robot(RobotId(i as u16)).unwrap().state().pose.translation;
        for a in 0..robots.len() { for b in 0..a { met.least = met.least.min((at(a) - at(b)).norm()) } }
    }
    met.ends = robots.iter().map(|(id, _)| { let at = s.robot(*id).unwrap().state().pose.translation; [at.x, at.y] }).collect();
    met
}

#[test]
fn two_pass_each_other_in_a_corridor() {
    for wide in [1.6, 1.8, 2.0, 2.5, 3.0] {
        let met = meet(&Site::new(12.0, wide), &[([1.0, wide / 2.0], [11.0, wide / 2.0]), ([11.0, wide / 2.0], [1.0, wide / 2.0])]);
        println!("{wide:.1} m: {met:.2?}");
        assert!(met.doing == [Activity::Arrived, Activity::Arrived] && met.touches == 0 && met.seconds < 17.0);
    }
}

#[test]
fn one_lets_the_other_through_a_door() {
    let ways = [([2.0, 3.0], [8.0, 3.0]), ([8.0, 3.0], [2.0, 3.0])];
    for wide in [0.9, 1.2, 1.4] {
        for turned in [false, true] {
            let ways = if turned { [ways[1], ways[0]] } else { ways };
            let met = meet(&Site::door(wide), &ways);
            println!("{wide:.1} m: {met:.2?}");
            assert!(met.doing == [Activity::Arrived, Activity::Arrived] && met.touches == 0 && met.seconds < 25.0);
        }
    }
}

#[test]
fn several_cross_in_a_door() {
    let ways = [([3.5, 1.5], [6.0, 5.0]), ([6.5, 4.5], [1.0, 1.0]), ([2.0, 5.0], [9.0, 3.0]), ([9.0, 1.0], [1.0, 4.0])];
    for (count, limit) in [(2, 25.0), (3, 30.0), (4, 40.0)] {
        let met = meet(&Site::door(1.0), &ways[..count]);
        println!("{count}: {met:.2?}");
        assert!(met.doing.iter().all(|doing| *doing == Activity::Arrived) && met.touches == 0 && met.seconds < limit);
    }
}

fn only() -> Option<u64> { std::env::var("SEED").ok()?.parse().ok() }

/// Robots that all want to the other side at once, from anywhere to anywhere.
fn crowd(count: usize, seeds: u64) -> [usize; 3] {
    let site = Site::door(1.0);
    let results: Vec<Met> = std::thread::scope(|threads| (0..seeds).filter(|seed| only().is_none_or(|only| only == *seed)).map(|seed| { let site = &site; threads.spawn(move || {
        let mut draws = Rng::new(seed);
        let mut places = |right: bool| {
            let mut all: Vec<[f64; 2]> = vec![];
            while all.len() < count / 2 {
                let at = [draws.uniform::<f64>() * 3.4 + if right { 5.8 } else { 0.8 }, draws.uniform::<f64>() * 4.4 + 0.8];
                if all.iter().all(|p| (p[0] - at[0]).hypot(p[1] - at[1]) > 0.9) { all.push(at) }
            }
            all
        };
        let (left, right, goals, more) = (places(false), places(true), places(true), places(false));
        meet(site, &left.into_iter().zip(goals).chain(right.into_iter().zip(more)).collect::<Vec<_>>())
    }) }).collect::<Vec<_>>().into_iter().map(|job| job.join().unwrap()).collect());
    let arrived = results.iter().flat_map(|met| &met.doing).filter(|doing| **doing == Activity::Arrived).count();
    let mut seconds: Vec<_> = results.iter().map(|met| met.seconds as usize).collect();
    seconds.sort_unstable();
    println!("{count} robots: {arrived} of {} arrive, {} touches, seconds {seconds:?}", count * seeds as usize, results.iter().map(|met| met.touches).sum::<usize>());
    for (seed, met) in results.iter().enumerate() { if met.touches > 0 || met.doing.iter().any(|doing| *doing != Activity::Arrived) { println!("    {seed}: {:.0?} at {:.1?}, {:.1}", met.doing, met.ends, met.least) } }
    [arrived, results.iter().map(|met| met.touches).sum(), seconds[seconds.len() / 2]]
}
#[test]
fn groups_get_through_a_door() {
    // Now and then two of four still give up at a door where a third one waits.
    let [arrived, touches, _] = crowd(4, 8);
    assert!(arrived >= 30 && touches == 0);
}
#[test]
#[ignore = "measures"]
fn crowds2() { crowd(2, 16); }
#[test]
#[ignore = "measures"]
fn crowds4() { crowd(4, 16); }
#[test]
#[ignore = "measures"]
fn crowds6() { crowd(6, 16); }
