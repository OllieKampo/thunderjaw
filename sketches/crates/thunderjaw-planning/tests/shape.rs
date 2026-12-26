//! Inflation, smoothing and the speed profile, against answers worked out another way.
use thunderjaw_core::{Bounds, Float, Grid, Occupancy, Path, Point, Point2, Rng, Transform3, Vector, Vector3};
use thunderjaw_planning::{AStar, Budget, CellMap, Inflated, Planner, Request, Smooth, SpeedLimits};

fn between(rng: &mut Rng, low: f64, high: f64) -> f64 { low + rng.uniform::<f64>() * (high - low) }

fn random_map<const D: usize, T: Float>(rng: &mut Rng, across: f64, share: f64) -> CellMap<D, T> {
    let grid = Grid::over(&Bounds::new([T::zero(); D], [T::lit(across); D]), T::lit(0.25)).unwrap();
    CellMap::new(grid, |_| rng.happens(share))
}

fn anywhere<const D: usize, T: Float>(rng: &mut Rng, across: f64) -> Point<T, D> {
    Point::from(Vector::from_fn(|_, _| T::lit(between(rng, 0.0, across))))
}

fn map_distances<const D: usize, T: Float>(across: f64, close: f64) {
    let rng = Rng::new(4);
    let (mut free, mut blocked) = (0, 0);
    for round in 0..40 {
        let rng = &mut rng.child(round);
        let map = random_map::<D, T>(rng, across, if round % 2 == 0 { 0.02 } else { 0.15 });
        let grid = map.grid();
        let walls: Vec<_> = (0..grid.len()).map(|i| grid.cell(i)).filter(|c| map.is_blocked(*c)).map(|c| {
            let c = grid.center(c);
            Bounds { low: c, high: c }.grown(grid.cell * T::lit(0.5))
        }).collect();
        let measured = |p: &Point<T, D>| {
            let edge = (0..D).map(|i| p[i].min(T::lit(across) - p[i])).fold(T::INFINITY, |a, b| a.min(b));
            walls.iter().fold(edge, |least, wall| least.min(wall.distance(p))).max(T::zero())
        };
        for _ in 0..50 {
            let (a, b) = (anywhere(rng, across), anywhere(rng, across));
            let b = a + (b - a) * T::lit(0.3);
            assert!((map.clearance(&a).unwrap() - measured(&a)).abs() < T::lit(close));
            let radius = T::lit(between(rng, 0.05, 0.6));
            let least = (0..=300).map(|i| measured(&a.lerp(&b, T::lit(f64::from(i) / 300.0)))).fold(T::INFINITY, |a, b| a.min(b));
            // Measured only every so often, so between two of those places it may be nearer.
            if (least - radius).abs() < T::lit(0.01) { continue }
            let wide = Inflated::new(&map, radius);
            assert_eq!(wide.is_segment_free(&a, &b), least > radius);
            if least > radius { free += 1 } else { blocked += 1 }
        }
    }
    println!("{free} free, {blocked} blocked");
    assert!(free > 200 && blocked > 200);
}

#[test]
fn a_map_measures_its_distances() {
    map_distances::<2, f64>(8.0, 1e-12);
    map_distances::<2, f32>(8.0, 1e-5);
    map_distances::<3, f64>(3.0, 1e-12);
}

/// A room with a wall across it: a door of 0.7 m and, further round, one of 3 m.
fn two_doors() -> CellMap<2> {
    let bounds = Bounds::new([0.0, 0.0], [10.0, 10.0]);
    CellMap::new(Grid::over(&bounds, 0.1).unwrap(), |p| p.x > 4.8 && p.x < 5.2 && !(p.y > 2.0 && p.y < 2.7) && !(p.y > 6.0 && p.y < 9.0))
}

#[test]
fn a_shy_robot_keeps_its_distance() {
    let map = two_doors();
    let request = Request::new([1.0, 3.0], [9.0, 3.0], Bounds::new([0.0, 0.0], [10.0, 10.0]));
    let plan = |world: &dyn Occupancy<2>| AStar { cell: 0.1, weight: 1.0 }.plan(&request, world, &Budget::default());
    let room = |points: &[Point2<f64>]| points.windows(2).flat_map(|two| (0..=20).map(move |i| two[0].lerp(&two[1], f64::from(i) / 20.0)))
        .map(|p| map.clearance(&p).unwrap()).fold(f64::MAX, f64::min);
    let bare = plan(&Inflated::new(&map, 0.3)).unwrap();
    let shy = plan(&Inflated::new(&map, 0.3).shy(0.5, 1.0)).unwrap();
    println!("{:.2} m, {:.2} m of room; shy {:.2} m, {:.2} m of room", bare.length, room(&bare.points), shy.length, room(&shy.points));
    // Both take the narrow door, since the other way is far longer.
    assert!(room(&bare.points) > 0.3 && room(&shy.points) > 0.3 && bare.length < 9.0 && shy.length < 9.5);
    // A higher price sends it round, and a wider robot has to go there.
    let dear = plan(&Inflated::new(&map, 0.3).shy(0.8, 40.0)).unwrap();
    let wide = plan(&Inflated::new(&map, 0.4)).unwrap();
    assert!(dear.points.iter().any(|p| p.y > 5.5) && wide.points.iter().any(|p| p.y > 5.5));
    assert!(room(&dear.points) > 0.8 && room(&wide.points) > 0.4);
}

fn smooth<const D: usize, T: Float>() {
    let rng = Rng::new(11);
    let (mut longer, mut quicker, mut count, mut sharp) = (0.0, 0.0, 0.0, 0);
    for round in 0..40 {
        let rng = &mut rng.child(round);
        let across = if D == 2 { 8.0 } else { 3.0 };
        let map = random_map::<D, T>(rng, across, 0.04);
        let world = Inflated::new(&map, T::lit(0.12));
        let request = Request { start: anywhere(rng, across), goal: anywhere(rng, across), bounds: map.grid().bounds(), tolerance: T::zero() };
        let Ok(plan) = (AStar { cell: T::lit(0.125), weight: T::one() }).plan(&request, &world, &Budget::default()) else { continue };
        if plan.length < T::one() { continue }
        let limits = SpeedLimits::<T>::default();
        let path = Smooth::default().path(&plan, &limits, &world);
        assert_eq!(path, Smooth::default().path(&plan, &limits, &world));
        let took = |path: &Path<T>| limits.along(path, T::zero(), T::zero()).duration().unwrap().as_secs::<f64>();
        let (before, after) = (took(&plan.path()), took(&path));
        assert!(after <= before + 1e-3, "{before} {after}");
        let places: Vec<Point<T, D>> = path.poses.iter().map(|pose| Point::from(Vector::from_fn(|i, _| pose.translation[i]))).collect();
        assert!((places[0] - request.start).norm() == T::zero() && (places.last().unwrap() - request.goal).norm() == T::zero());
        assert!(places.windows(2).all(|two| world.is_segment_free(&two[0], &two[1])));
        // Every pose looks along the way, and between two of them it hardly turns.
        for (two, at) in path.poses.windows(3).zip(1..) {
            let (before, after) = (two[1].translation - two[0].translation, two[2].translation - two[1].translation);
            let turn = before.angle(&after);
            let small = D == 3 && before.xy().norm() + after.xy().norm() < T::lit(0.02);
            if turn > T::lit(0.35) { sharp += 1; continue }
            if small { continue }
            let facing = two[1].rotation * Vector3::x();
            let along = (before.normalize() + after.normalize()).xy().normalize();
            assert!(facing.xy().dot(&along) > T::lit(0.9), "{at}: {facing} {along}");
        }
        quicker += after / before;
        longer += (path.length() / plan.length).to_f64();
        count += 1.0;
    }
    println!("{count} paths, {:.1}% of the length, {:.1}% of the time, {sharp} turns stay sharp", longer / count * 100.0, quicker / count * 100.0);
    assert!(count > 10.0 && quicker < count * 0.95);
}

#[test]
fn smooth_paths_are_quicker_and_round() {
    smooth::<2, f64>();
    smooth::<2, f32>();
    smooth::<3, f64>();
}

/// Nothing is in the way outside the bounds, and that is no reason to go there.
#[test]
fn a_smooth_path_stays_in_bounds() {
    let world = thunderjaw_sim::World::new();
    let request = Request::<2>::new([0.0, 0.0], [4.0, 3.0], Bounds::new([0.0, 0.0], [4.0, 3.0]));
    let plan = AStar { cell: 0.5, weight: 1.0 }.plan(&request, &world, &Budget::default()).unwrap();
    let corner = thunderjaw_planning::Plan { points: vec![request.start, Point2::new(4.0, 0.0), request.goal], ..plan };
    // Room for a wide curve would be further out, if the way through the middle were not shorter.
    let wall = CellMap::new(Grid::over(&Bounds::new([-5.0, -5.0], [9.0, 8.0]), 0.1).unwrap(), |p| p.x > 0.5 && p.x < 3.7 && p.y > 0.3 && p.y < 2.5);
    for seed in 0..20 {
        let path = Smooth { seed, ..Default::default() }.path(&corner, &SpeedLimits::default(), &wall);
        assert!(path.poses.iter().all(|pose| request.bounds.contains(&Point2::new(pose.translation.x, pose.translation.y))));
    }
}

fn path_of(places: &[[f64; 2]]) -> Path {
    Path { poses: places.iter().map(|p| Transform3::from_translation(p[0], p[1], 0.0)).collect(), speeds: None }
}

#[test]
fn a_straight_way_is_a_trapezoid() {
    let limits = SpeedLimits { top: 1.0, speed_up: 0.5, slow_down: 0.25, ..Default::default() };
    let took = |long: f64, now: f64, end: f64| limits.along(&path_of(&[[0.0, 0.0], [long, 0.0]]), now, end).duration().unwrap().as_secs::<f64>();
    // Up to speed in 1 m and 2 s, down again in 2 m and 4 s.
    assert!((took(10.0, 0.0, 0.0) - (2.0 + 7.0 + 4.0)).abs() < 1e-6);
    // Too short for that: twice as long to slow down as to speed up.
    let peak = (2.0 * 1.5 * 0.5 * 0.25 / 0.75f64).sqrt();
    assert!((took(1.5, 0.0, 0.0) - (peak / 0.5 + peak / 0.25)).abs() < 1e-3);
    assert!((took(3.0, 1.0, 1.0) - 3.0).abs() < 1e-9);
    // Too fast to stop within 1 m.
    let path = limits.along(&path_of(&[[0.0, 0.0], [1.0, 0.0]]), 1.0, 0.0);
    assert!((path.speeds.unwrap()[0] - 0.5f64.sqrt()).abs() < 1e-9);
    // One pose, and none.
    assert_eq!(limits.along(&path_of(&[[1.0, 1.0]]), 0.5, 0.0).speeds, Some(vec![0.0]));
    assert_eq!(limits.along(&path_of(&[]), 0.5, 0.0).poses, vec![]);
}

#[test]
fn curves_and_turns_slow_it_down() {
    let limits = SpeedLimits { top: 3.0, speed_up: 10.0, slow_down: 10.0, sideways: 0.8, turn: 1.0, ..Default::default() };
    let circle = |radius: f64| path_of(&(0..=200).map(|i| {
        let a = f64::from(i) / 200.0 * std::f64::consts::PI;
        [radius * a.sin(), radius * a.cos()]
    }).collect::<Vec<_>>());
    let middle = |path: &Path| { let speeds = path.speeds.as_ref().unwrap(); speeds[speeds.len() / 2] };
    // On a large circle the sideways limit counts, and on a small one the turning.
    assert!((middle(&limits.along(&circle(3.2), 1.0, 1.0)) - 1.6).abs() < 1e-3);
    assert!((middle(&limits.along(&circle(0.5), 1.0, 1.0)) - 0.5).abs() < 1e-3);
    // A right angle, cut by at most 2 cm: a circle with a radius of 4.8 cm.
    let path = limits.along(&path_of(&[[0.0, 0.0], [2.0, 0.0], [2.0, 2.0]]), 0.0, 0.0);
    let least = path.speeds.as_ref().unwrap()[1..path.poses.len() - 1].iter().copied().fold(f64::MAX, f64::min);
    let radius = 0.02 / (2.0f64.sqrt() - 1.0);
    assert!((least - radius).abs() < 1e-9, "{least} {radius}");
    // A pose that is there twice, but for rounding, changes nothing.
    let twice = limits.along(&path_of(&[[0.0, 0.0], [1.0, 0.0], [1.0, 1e-15], [2.0, 0.0], [2.0, 2.0]]), 0.0, 0.0);
    assert!((twice.duration().unwrap() - path.duration().unwrap()).as_secs::<f64>().abs() < 1e-6);
    // Straight back: it stops.
    let path = limits.along(&path_of(&[[0.0, 0.0], [2.0, 0.0], [0.0, 0.0]]), 0.0, 0.0);
    assert_eq!(path.speeds.unwrap().iter().filter(|speed| **speed == 0.0).count(), 3);
}

/// No limit is broken anywhere, and every speed is held down by one of them.
#[test]
fn the_profile_is_as_fast_as_it_can_be() {
    let limits = SpeedLimits::<f64>::default();
    let map = two_doors();
    let world = Inflated::new(&map, 0.3);
    let request = Request::new([1.0, 8.0], [9.0, 1.0], Bounds::new([0.0, 0.0], [10.0, 10.0]));
    let plan = AStar { cell: 0.1, weight: 1.0 }.plan(&request, &world, &Budget::default()).unwrap();
    let round = limits.along(&Smooth::default().path(&plan, &limits, &world), 0.0, 0.0);
    let sharp = limits.along(&plan.path(), 0.0, 0.0);
    let speeds = round.speeds.as_ref().unwrap();
    let place = |i: usize| round.poses[i].translation;
    let mut held = [0; 4];
    for i in 1..speeds.len() - 1 {
        let (before, after) = (place(i) - place(i - 1), place(i + 1) - place(i));
        let (up, down) = ((speeds[i].powi(2) - speeds[i - 1].powi(2)) / before.norm() / 2.0, (speeds[i].powi(2) - speeds[i + 1].powi(2)) / after.norm() / 2.0);
        assert!(speeds[i] <= limits.top && up <= limits.speed_up + 1e-9 && down <= limits.slow_down + 1e-9);
        // The circle through three places, which is what the robot feels.
        let bend = 2.0 * before.cross(&after).norm() / (before.norm() * after.norm() * (before + after).norm());
        // At a slight turn without a curve it may be a little off, on a circle of its own.
        let half = (before.angle(&after) / 2.0).cos();
        let bend = bend.min((1.0 - half) / half / limits.off);
        assert!(speeds[i].powi(2) * bend <= limits.sideways * 1.05 && speeds[i] * bend <= limits.turn * 1.05, "{} {bend}", speeds[i]);
        let why = [speeds[i] == limits.top, up > limits.speed_up - 1e-9, down > limits.slow_down - 1e-9, true];
        held[why.iter().position(|why| *why).unwrap()] += 1;
    }
    println!("at the top speed {}, speeding up {}, slowing down {}, turning {}", held[0], held[1], held[2], held[3]);
    println!("{:.2} m in {:.2} s, against {:.2} m in {:.2} s for the path as it was planned", round.length(), round.duration().unwrap().as_secs::<f64>(), sharp.length(), sharp.duration().unwrap().as_secs::<f64>());
    assert!(held[..3].iter().all(|count| *count > 0) && round.duration() < sharp.duration());
}
