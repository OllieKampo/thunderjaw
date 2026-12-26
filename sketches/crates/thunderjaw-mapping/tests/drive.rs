//! Robots that find their way with the map they make on the way.
mod common;
use common::*;
use thunderjaw_control::PurePursuit;
use thunderjaw_core::*;
use thunderjaw_mapping::*;
use thunderjaw_nav::{Around, Goal, Navigator, State};
use thunderjaw_planning::{DStarLite, Inflated};
use thunderjaw_sim::*;

const RADIUS: f64 = 0.3;

#[derive(Clone, Copy)]
struct How { map: MapSettings, reach: f64, hopeful: bool, know: bool, bare: bool, noise: f64, turned: f64, people: usize }
impl Default for How {
    fn default() -> Self { Self { map: MapSettings::default(), reach: 1.0, hopeful: true, know: false, bare: false, noise: 0.0, turned: 0.0, people: 0 } }
}

#[derive(Debug)]
struct Driven { state: State, seconds: f64, touches: usize, least: f64, searches: u32, long: f64, ms: [f64; 3], map: OccupancyGrid, status: thunderjaw_nav::Status }

fn go(made: &Generated, size: [f64; 2], seed: u64, how: How) -> Driven {
    let start = at(made.start.x, made.start.y, 0.0, 0.7);
    let area = Bounds::new([0.0, 0.0], size);
    let mut s = Simulation::<f64>::new(made.world.clone(), Duration::from_millis(5), seed);
    let body = Solid::new(Shape::Cylinder { radius: RADIUS, height: 0.3 }, Transform3::from_translation(0.0, 0.0, 0.2));
    let rover = s.add_robot("rover", Kinematic::new(DiffDrive::default(), start).with_body(body)).unwrap();
    let eye = Transform3::from_translation(0.1, 0.0, 0.45);
    let lidar = s.mount(rover, "lidar", eye, 10.0, Lidar2::default()).unwrap();
    let mut rng = Rng::new(seed ^ 5);
    for _ in 0..how.people {
        let mut any = || loop { let p = Point2::new(rng.uniform::<f64>() * size[0], rng.uniform::<f64>() * size[1]); if Inflated::new(&made.world, 0.4).is_free(&p) && (p - made.start).norm() > 2.0 { break p } };
        let from = any();
        let to = loop { let p = any(); if (p - from).norm() > 3.0 && Inflated::new(&made.world, 0.35).is_segment_free(&from, &p) { break p } };
        let secs = (to - from).norm() / (0.6 + 0.8 * rng.uniform::<f64>());
        let place = |p: Point2<f64>| Point3::new(p.x, p.y, 0.0);
        let corners = vec![(Duration::from_secs(0.0), place(from)), (Duration::from_secs(secs), place(to)), (Duration::from_secs(2.0 * secs), place(from))];
        s.add_mover(Figure::Person { height: 1.75 }, Route::Corners { corners, looped: true }, 0.5);
    }
    let navigator = Navigator::new(DStarLite { cell: 0.1 }, PurePursuit::default(), RADIUS, area);
    let mut trip = navigator.start(Goal::at([made.goal.x, made.goal.y])).unwrap();
    let mut map = OccupancyGrid::new(how.map).unwrap();
    let mut field = DistanceField::new(&map.hopeful(), map.grid_over(&area), how.reach).unwrap();
    let mut changed = vec![];
    let (mut touches, mut least, mut long, mut ms, mut scans) = (0, f64::INFINITY, 0.0, [0.0; 3], 0);
    let mut noise = Rng::new(seed ^ 9);
    while !trip.state().is_over() && seconds(&s) < 300.0 {
        let truth = s.robot(rover).unwrap().state().pose;
        let clock = std::time::Instant::now();
        let hopeful = map.hopeful();
        let world: &dyn Occupancy<2> = if how.know { &made.world } else if how.bare { &hopeful } else { &field };
        let order = navigator.step(&mut trip, &truth, &Around::new(world).changed(&changed), Duration::from_millis(20)).unwrap();
        ms[2] += clock.elapsed().as_secs_f64() * 1e3;
        changed.clear();
        s.send(rover, Action::Velocity(order)).unwrap();
        for _ in 0..4 {
            let report = s.step().unwrap();
            touches += report.collisions.len();
            let scan = report.readings_of(lidar).next().map(|r| r.value.clone());
            let now = s.robot(rover).unwrap().state().pose;
            if let Some(scan) = scan && !how.know {
                scans += 1;
                let mut pose = now * eye;
                pose.translation += Vector3::new(noise.gaussian(0.0, how.noise), noise.gaussian(0.0, how.noise), 0.0);
                pose.rotation *= Rotation::from_euler_angles(0.0, 0.0, noise.gaussian(0.0, how.turned));
                let clock = std::time::Instant::now();
                let new = map.add_scan(&scan, &pose).unwrap();
                ms[0] += clock.elapsed().as_secs_f64() * 1e3;
                let clock = std::time::Instant::now();
                if how.hopeful { field.update(&map.hopeful(), &new) } else { field.update(&map, &new) }
                ms[1] += clock.elapsed().as_secs_f64() * 1e3;
                changed.extend(new);
            }
        }
        let now = s.robot(rover).unwrap().state().pose.translation;
        long += (now - truth.translation).norm();
        least = least.min(Occupancy::<2>::clearance(&made.world, &now.xy().into()).unwrap());
    }
    let n = f64::from(scans).max(1.0);
    Driven { state: trip.state(), seconds: seconds(&s), touches, least, searches: trip.status().searches, long, ms: [ms[0] / n, ms[1] / n, ms[2] / n], map, status: trip.status() }
}

fn many(name: &str, how: How) {
    let mut all = vec![];
    let first: u64 = std::env::var("FIRST").map_or(0, |v| v.parse().unwrap());
    std::thread::scope(|threads| {
        let jobs: Vec<_> = (first..first + 12).map(|i| threads.spawn(move || {
            let (made, size) = match i % 3 { 0 => (office(i)?, [30.0, 20.0]), 1 => (warehouse(i)?, [30.0, 20.0]), _ => (hall(25, i), [20.0, 14.0]) };
            Some(go(&made, size, i, how))
        })).collect();
        all.extend(jobs.into_iter().filter_map(|job| job.join().unwrap()));
    });
    let n = all.len() as f64;
    let mean = |f: &dyn Fn(&Driven) -> f64| all.iter().map(f).sum::<f64>() / n;
    let good = all.iter().filter(|d| d.state == State::Arrived).count();
    println!("{name:34} {good} of {n} arrive, {} touches, {:.1} s, {:.1} m, {:.0} searches, room {:.1} cm; ms: map {:.2}, field {:.2}, drive {:.2}", all.iter().map(|d| d.touches).sum::<usize>(), mean(&|d| d.seconds), mean(&|d| d.long), mean(&|d| f64::from(d.searches)), (all.iter().map(|d| d.least).fold(9.0, f64::min) - RADIUS) * 100.0, mean(&|d| d.ms[0]), mean(&|d| d.ms[1]), mean(&|d| d.ms[2]));
    for d in all.iter().filter(|d| d.state != State::Arrived) { println!("    {:?} after {:.1} s, {:.1} m", d.state, d.seconds, d.long) }
}

#[test]
#[ignore]
fn unknown_places() {
    many("the world is known", How { know: true, ..Default::default() });
    many("nothing is known", How::default());
    many("cells of 10 cm", How { map: MapSettings { cell: 0.1, ..Default::default() }, ..Default::default() });
}
#[test]
#[ignore]
fn wrong_poses() {
    many("poses 2 cm, 0.3 degrees off", How { noise: 0.02, turned: 0.005, ..Default::default() });
    many("poses 5 cm, 1 degree off", How { noise: 0.05, turned: 0.017, ..Default::default() });
}
#[test]
#[ignore]
fn among_people() { many("8 people", How { people: 8, ..Default::default() }); many("8 people, known", How { people: 8, know: true, ..Default::default() }) }

fn seconds(s: &Simulation) -> f64 { (s.report().time - Time::ZERO).as_secs() }


#[test]
#[ignore]
fn without_a_field() {
    many("cells of 10 cm, no field", How { map: MapSettings { cell: 0.1, ..Default::default() }, bare: true, ..Default::default() });
}
#[test]
#[ignore]
fn cells_of_7() {
    many("cells of 7.5 cm", How { map: MapSettings { cell: 0.075, ..Default::default() }, ..Default::default() });
}
#[test]
#[ignore]
fn cells_of_25() {
    many("cells of 2.5 cm", How { map: MapSettings { cell: 0.025, ..Default::default() }, ..Default::default() });
}

#[test]
#[ignore]
fn coarse() {
    many("cells of 5 cm", How::default());
    many("cells of 10 cm", How { map: MapSettings { cell: 0.1, ..Default::default() }, ..Default::default() });
    many("cells of 10 cm, no field", How { map: MapSettings { cell: 0.1, ..Default::default() }, bare: true, ..Default::default() });
}

/// What people leave behind in the map after they have walked on.
#[test]
#[ignore]
fn left_behind() {
    std::thread::scope(|threads| for i in 0..12u64 { threads.spawn(move || {
        let Some((made, size)) = (match i % 3 { 0 => office(i).map(|m| (m, [30.0, 20.0])), 1 => warehouse(i).map(|m| (m, [30.0, 20.0])), _ => Some((hall(25, i), [20.0, 14.0])) }) else { return };
        for people in [0, 8, 20] {
            let d = go(&made, size, i, How { people, ..Default::default() });
            let grid = d.map.grid();
            let (mut full, mut ghosts, mut free) = (0, 0, 0);
            for k in 0..grid.len() {
                let p = grid.center(grid.cell(k));
                match d.map.state(&p) {
                    CellState::Occupied => { full += 1; if made.world.clearance(&Point3::new(p.x, p.y, 0.45)).unwrap() > 0.1 { ghosts += 1 } }
                    CellState::Free => free += 1,
                    _ => {}
                }
            }
            println!("{i} {people:2} people: {:?} {:.1} s, {full} occupied, {ghosts} of them where nothing stands, {free} free", d.state, d.seconds);
        }
    }); });
}

/// The whole loop: a lidar at 10 Hz, a map, a field, D* Lite on what is hoped to be free, and the
/// Navigator. The robot begins in a place it has never seen.
#[test]
fn a_robot_finds_its_way_where_it_has_never_been() {
    std::thread::scope(|threads| for i in 0..3 { threads.spawn(move || {
        let (made, size) = [(office(0).unwrap(), [30.0, 20.0]), (warehouse(1).unwrap(), [30.0, 20.0]), (hall(25, 2), [20.0, 14.0])][i].clone();
        let d = go(&made, size, i as u64, How { noise: 0.02, turned: 0.005, ..Default::default() });
        assert!(d.state == State::Arrived && d.touches == 0 && d.seconds < 80.0, "{i}: {:?}, {} touches, {:.1} s", d.status, d.touches, d.seconds);
    }); });
}
