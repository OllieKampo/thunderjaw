//! Robots that look for the end of their map until there is none, alone and together.
use thunderjaw_control::PurePursuit;
use thunderjaw_core::*;
use thunderjaw_mapping::*;
use thunderjaw_nav::{Among, Around, Explorer, FrontierBoard, Navigator, Pilot, Scene, Shift};
use thunderjaw_planning::{DStarLite, DynamicWindow};
use thunderjaw_sim::{Beam, DiffDrive, Generated, Kinematic, Lidar2, Place, SensorId, Simulation, WorldGen};

const RADIUS: f64 = 0.3;
const TICK: Duration = Duration::from_millis(20);

struct Site { made: Generated, size: [f64; 2], open: Vec<Point2<f64>> }

impl Site {
    /// An office, a warehouse or a hall.
    fn new(kind: u64, seed: u64) -> Option<Self> {
        let (place, size) = match kind {
            0 => (Place::Office { rooms: [4, 3], door_width: 1.0 }, [30.0, 20.0]),
            1 => (Place::Warehouse { aisle_width: 2.0, shelf_depth: 1.0 }, [30.0, 20.0]),
            _ => (Place::Hall { crates: 25 }, [20.0, 14.0]),
        };
        let made = WorldGen { place, size, seed, robot_radius: RADIUS }.build().ok()?;
        // Every place that could be seen from somewhere the robot can go: a flood over open space.
        let grid = Grid::over(&Bounds::new([0.0, 0.0], size), 0.1).unwrap();
        let free = |cell: [usize; 2]| Occupancy::<2>::clearance(&made.world, &grid.center(cell)).unwrap() > 0.08;
        let mut seen = vec![false; grid.len()];
        let mut all = vec![grid.cell_at(&made.start).unwrap()];
        seen[grid.index(all[0])] = true;
        let mut next = 0;
        while next < all.len() {
            let [x, y] = all[next];
            next += 1;
            for [x, y] in [[x + 1, y], [x.wrapping_sub(1), y], [x, y + 1], [x, y.wrapping_sub(1)]] {
                if x < grid.size[0] && y < grid.size[1] && free([x, y]) && !std::mem::replace(&mut seen[grid.index([x, y])], true) { all.push([x, y]) }
            }
        }
        let open = all.into_iter().map(|cell| grid.center(cell)).collect();
        Some(Self { made, size, open })
    }

    /// Places for so many robots around the start, far enough from each other and from the walls.
    fn starts(&self, count: usize) -> Vec<Point2<f64>> {
        let mut all = vec![self.made.start];
        for (ring, i) in (1..40).flat_map(|ring| (0..16).map(move |i| (ring, i))) {
            let (sin, cos) = (f64::from(i) * std::f64::consts::FRAC_PI_8).sin_cos();
            let at = self.made.start + Vector2::new(cos, sin) * 0.2 * f64::from(ring);
            let world = &self.made.world;
            if all.len() < count && Occupancy::<2>::clearance(world, &at).unwrap() > RADIUS + 0.1 && Occupancy::<2>::is_segment_free(world, &self.made.start, &at) && all.iter().all(|p| (p - at).norm() > 1.0) { all.push(at) }
        }
        assert_eq!(all.len(), count);
        all
    }
}

/// What the robots of a group tell each other. `All` is what a `Pilot` does.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Shares { All, Claims, Poses }

#[derive(Debug)]
struct Seen { done: bool, seconds: f64, metres: f64, share: f64, most: f64, touches: usize }

/// A robot whose map begins where the robot does, as SLAM's would.
struct Rover { id: RobotId, start: Transform3, lidar: SensorId<LaserScan>, shift: Shift, map: OccupancyGrid, field: DistanceField<2>, changed: Vec<Bounds<2>>, pilot: Pilot, dead: bool }

struct Plan { count: usize, shares: Shares, explorer: Explorer, slow: f64, dies: Option<f64> }
const ALONE: Plan = Plan { count: 1, shares: Shares::All, explorer: Explorer { cell: 0.05, least: 0.3, deep: 0.5, gap: 1.0, arm: 1.0, spread: 5.0, refresh: Duration::from_millis(1000) }, slow: 300.0, dies: None };

fn explore(site: &Site, seed: u64, plan: &Plan) -> Seen {
    let mut s = Simulation::<f64>::new(site.made.world.clone(), Duration::from_millis(10), seed);
    let body = Solid::new(Shape::Cylinder { radius: RADIUS, height: 0.5 }, Transform3::from_translation(0.0, 0.0, 0.3));
    let eye = Transform3::from_translation(0.0, 0.0, 0.45);
    let mut rovers: Vec<_> = site.starts(plan.count).into_iter().enumerate().map(|(i, at)| {
        let start = Transform3::new(Rotation::from_euler_angles(0.0, 0.0, 0.7 + i as f64), Vector3::new(at.x, at.y, 0.0));
        // The box that holds the whole site, as this robot sees it.
        let corners = [[0.0, 0.0], [site.size[0], 0.0], [0.0, site.size[1]], site.size].map(|[x, y]| start.inverse().to_parent([x, y, 0.0].into()).xy());
        let area = corners.iter().skip(1).fold(Bounds { low: corners[0], high: corners[0] }, |all, c| Bounds { low: all.low.inf(c), high: all.high.sup(c) }).grown(0.5);
        let id = s.add_robot(&format!("rover{i}"), Kinematic::new(DiffDrive::default(), start).with_body(body)).unwrap();
        let sensor = Lidar2::default();
        let lidar = s.mount(id, "lidar", eye, 10.0, Lidar2 { beam: Beam { max_range: 12.0, ..sensor.beam }, ..sensor }).unwrap();
        let map = OccupancyGrid::new(MapSettings::default()).unwrap();
        let field = DistanceField::new(&map.hopeful(), map.grid_over(&area), 1.0).unwrap();
        let mut navigator = Navigator::new(DStarLite { cell: 0.1 }, PurePursuit::default(), RADIUS, area);
        navigator.window = Some(DynamicWindow { size: 0.35, ..Default::default() });
        let pilot = Pilot { explorer: plan.explorer, ..Pilot::new(navigator) };
        let mut shift = Shift::default();
        pilot.take(&mut shift, &Action::Explore).unwrap();
        Rover { id, start, lidar, shift, map, field, changed: vec![], pilot, dead: false }
    }).collect();
    let mut board = FrontierBoard::default();
    let mut told = Seen { done: false, seconds: 0.0, metres: 0.0, share: 0.0, most: f64::INFINITY, touches: 0 };
    let share = |rovers: &[Rover]| {
        let seen = |p: &&Point2<f64>| rovers.iter().any(|r| r.map.state(&r.start.inverse().to_parent([p.x, p.y, 0.0].into()).xy()) != CellState::Unknown);
        site.open.iter().filter(seen).count() as f64 / site.open.len() as f64
    };
    while rovers.iter().any(|r| !r.dead && r.shift.activity() != Activity::Explored) && told.seconds < plan.slow {
        let report = s.run(TICK).unwrap();
        let now = report.time;
        told.touches += report.collisions.len();
        told.seconds = (now - Time::ZERO).as_secs();
        for (i, rover) in rovers.iter_mut().enumerate() {
            let truth = s.robot(rover.id).unwrap().state().pose;
            let pose = rover.start.inverse() * truth;
            if plan.dies.is_some_and(|dies| i == 0 && told.seconds > dies) {
                if !std::mem::replace(&mut rover.dead, true) { s.send(rover.id, Action::Stop).unwrap() }
                continue;
            }
            for scan in report.readings_of(rover.lidar) {
                let mut scan = scan.value.clone();
                board.without_robots(&mut scan, &(truth * eye), rover.id, now);
                let new = rover.map.add_scan(&scan, &(pose * eye)).unwrap();
                rover.field.update(&rover.map.hopeful(), &new);
                rover.changed.extend(new);
            }
            if told.seconds < 0.15 { continue }
            let mut own = board.clone();
            let into = if plan.shares == Shares::All { &mut board } else { &mut own };
            let among = (plan.count > 1).then_some(Among { board: into, me: rover.id, now, shared_to_map: rover.start });
            let scene = Scene { pose, known: Some(&rover.map), around: Around::new(&rover.field).changed(&rover.changed), among };
            let order = rover.pilot.step(&mut rover.shift, scene, TICK).unwrap();
            if plan.shares != Shares::All && let Some(mut post) = own.posts().iter().find(|post| post.robot == rover.id).cloned() {
                post.tiles.clear();
                if plan.shares == Shares::Poses { post.claim = None }
                board.put(post);
            }
            rover.changed.clear();
            told.metres += order.forward.abs() * 0.02;
            s.send(rover.id, Action::Velocity(order)).unwrap();
        }
        if told.most.is_infinite() && (told.seconds * 2.0).fract() < 0.03 && share(&rovers) > 0.95 { told.most = told.seconds }
    }
    told.done = told.seconds < plan.slow;
    told.share = share(&rovers);
    told
}

fn see_all(kind: u64, one: f64, three: f64) {
    let site = Site::new(kind, kind).unwrap();
    let (alone, group) = std::thread::scope(|threads| {
        let alone = threads.spawn(|| explore(&site, 1, &ALONE));
        let group = explore(&site, 1, &Plan { count: 3, ..ALONE });
        (alone.join().unwrap(), group)
    });
    println!("alone {alone:.2?}\nthree {group:.2?}");
    for (seen, limit) in [(&alone, one), (&group, three)] { assert!(seen.done && seen.touches == 0 && seen.share > 0.997 && seen.seconds < limit, "{seen:?}") }
    // The last corners take a while however many there are.
    assert!(group.most < 0.8 * alone.most, "{} {}", group.most, alone.most);
}

#[test]
fn an_office_is_seen_to_the_last_room() { see_all(0, 110.0, 80.0) }
#[test]
fn a_warehouse_is_seen_to_the_last_aisle() { see_all(1, 260.0, 100.0) }
#[test]
fn a_hall_is_seen_behind_every_crate() { see_all(2, 130.0, 100.0) }

#[test]
fn a_door_seen_through_a_few_beams_is_a_door() {
    // From where it starts in here, it sees both doors of the room at a slant and from afar.
    let seen = explore(&Site::new(0, 8).unwrap(), 8, &ALONE);
    assert!(seen.done && seen.touches == 0 && seen.share > 0.997, "{seen:?}");
}

#[test]
fn the_others_do_what_a_robot_that_breaks_down_has_left() {
    let site = Site::new(0, 0).unwrap();
    let seen = explore(&site, 1, &Plan { count: 3, dies: Some(12.0), ..ALONE });
    println!("{seen:.2?}");
    assert!(seen.done && seen.touches == 0 && seen.share > 0.997, "{seen:?}");
}

/// A map made by hand: free, except where the letters say otherwise.
struct Drawn<'a>(&'a [&'a str]);

impl<T: Float> Occupancy<2, T> for Drawn<'_> {
    fn is_free(&self, place: &Point2<T>) -> bool { Occupancy::<2, T>::state(self, place) == CellState::Free }
    fn is_segment_free(&self, from: &Point2<T>, to: &Point2<T>) -> bool { (0..=100).all(|i| self.is_free(&from.lerp(to, T::lit(f64::from(i) / 100.0)))) }
    fn state(&self, place: &Point2<T>) -> CellState {
        let cell = |v: T| (v.to_f64() / 0.25).floor() as usize;
        match self.0.iter().rev().nth(cell(place.y)).and_then(|row| row.as_bytes().get(cell(place.x))) {
            Some(b'#') => CellState::Occupied,
            Some(b'.') => CellState::Free,
            _ => CellState::Unknown,
        }
    }
    fn clearance(&self, _: &Point2<T>) -> Option<T> { Some(T::one()) }
}

fn frontiers<T: Float>(map: &[&str], from: [f64; 2]) -> Vec<(f64, f64, f64)> {
    let explorer = Explorer::<T> { cell: T::lit(0.25), ..Default::default() };
    let grid = Grid::over(&Bounds::new([T::zero(); 2], [T::lit(5.0), T::lit(3.0)]), T::lit(0.25)).unwrap();
    let all = explorer.frontiers(&Drawn(map), &Drawn(map), &grid, T::lit(0.2), &from.map(T::lit).into(), &|_, _| false);
    all.iter().map(|f| (f.middle.x.to_f64(), f.middle.y.to_f64(), f.long.to_f64())).collect()
}

#[test]
fn a_frontier_is_where_a_place_goes_on_unseen() {
    let map = [
        "####################",
        "#.................##",
        "#..................?", // a slit of one cell
        "#.................##",
        "#.................##",
        "#...................", // an opening of five
        "#...................",
        "#...................",
        "#...................",
        "#...................",
        "#.................##",
        "####################",
    ];
    // The right edge of the map is unknown beyond the last column.
    let near = frontiers::<f64>(&map, [1.0, 1.0]);
    assert_eq!(near, []); // beyond the grid nothing is asked
    let map = map.map(|row| format!("{}????", &row[..16]));
    let map: Vec<_> = map.iter().map(|row| &**row).collect();
    let near = frontiers::<f64>(&map, [1.0, 1.0]);
    assert!(near.len() == 1 && near[0].0 == 3.875 && near[0].2 >= 2.0, "{near:?}");
    assert_eq!(near, frontiers::<f32>(&map, [1.0, 1.0]));
    // Two of them: the nearer one comes first, and which one that is depends on where it asks from.
    let map = ["????################", "????..........######", "????..........######", "????..........######", "????..........######", "????################", "####################", "####################", "####################", "####################", "####################", "####################"];
    let map = map.map(|row| format!("{}????", &row[..16]).replace(".######", ".??????").replace(".##????", "..??????"));
    let map: Vec<_> = map.iter().map(|row| &row[..20]).collect();
    let (left, right) = (frontiers::<f64>(&map, [1.4, 2.2]), frontiers::<f64>(&map, [3.2, 2.2]));
    assert!(left.len() == 2 && left[0].0 < 1.5 && right[0].0 > 3.0, "{left:?} {right:?}\n{}", map.join("\n"));
}

#[test]
fn a_room_that_is_closed_is_done_with() {
    let map = ["####################"; 1].into_iter().chain(["#..................#"; 10]).chain(["####################"]).collect::<Vec<_>>();
    assert_eq!(frontiers::<f64>(&map, [2.0, 1.5]), []);
}

/// What a group gains from each thing that its robots tell each other.
fn many(name: &str, plan: Plan) {
    let all: Vec<_> = std::thread::scope(|threads| {
        let plan = &plan;
        let jobs: Vec<_> = (0..4u64).map(|worker| threads.spawn(move || {
            (0..9u64).filter(|i| i % 4 == worker).filter_map(|i| Some((i, explore(&Site::new(i % 3, i)?, i, plan)))).collect::<Vec<_>>()
        })).collect();
        jobs.into_iter().flat_map(|job| job.join().unwrap()).collect()
    });
    let mean = |f: &dyn Fn(&Seen) -> f64| [0, 1, 2].map(|kind| { let own: Vec<_> = all.iter().filter(|(i, _)| i % 3 == kind).collect(); own.iter().map(|(_, s)| f(s)).sum::<f64>() / own.len() as f64 });
    println!("{name:22} {}/{} done, {} touches, {:.2} % seen at least; seconds {:.0?}, to 95 % {:.0?}, metres {:.0?}", all.iter().filter(|(_, s)| s.done).count(), all.len(),
        all.iter().map(|(_, s)| s.touches).sum::<usize>(), all.iter().map(|(_, s)| s.share).fold(1.0, f64::min) * 100.0, mean(&|s| s.seconds), mean(&|s| s.most), mean(&|s| s.metres));
}
#[test]
#[ignore = "measures"]
fn one() { many("one", ALONE) }
#[test]
#[ignore = "measures"]
fn two() { many("two", Plan { count: 2, ..ALONE }) }
#[test]
#[ignore = "measures"]
fn three() { many("three", Plan { count: 3, ..ALONE }) }
#[test]
#[ignore = "measures"]
fn claims() { many("three, claims alone", Plan { count: 3, shares: Shares::Claims, slow: 200.0, ..ALONE }) }
#[test]
#[ignore = "measures"]
fn poses() { many("three, poses alone", Plan { count: 3, shares: Shares::Poses, slow: 200.0, ..ALONE }) }
#[test]
#[ignore = "measures"]
fn offices() {
    let all: Vec<_> = std::thread::scope(|threads| (0..4u64).map(|worker| threads.spawn(move || (0..16u64).filter(|i| i % 4 == worker).filter_map(|i| Some((i, explore(&Site::new(0, i)?, i, &ALONE)))).collect::<Vec<_>>())).collect::<Vec<_>>().into_iter().flat_map(|job| job.join().unwrap()).collect());
    println!("{}/{} done; seconds {:.0?}, seen {:.3?}", all.iter().filter(|(_, s)| s.done).count(), all.len(), all.iter().map(|(_, s)| s.seconds).collect::<Vec<_>>(), all.iter().map(|(_, s)| s.share).collect::<Vec<_>>());
}
