//! The comparisons behind the choices. `cargo test --release -p thunderjaw-mapping --test experiments -- --ignored --nocapture`
mod common;
use common::*;
use std::time::Instant;
use thunderjaw_core::*;
use thunderjaw_mapping::*;
use thunderjaw_planning::*;

/// A drive through a place: where the lidar was, and what it saw.
fn drive(made: &thunderjaw_sim::Generated, size: [f64; 2], step: f64, back: bool) -> Vec<((f64, f64, f64), LaserScan)> {
    let request = Request::new([made.start.x, made.start.y], [made.goal.x, made.goal.y], Bounds::new([0.0, 0.0], size));
    let plan = AStar { cell: 0.1, weight: 1.0 }.plan(&request, &Inflated::new(&made.world, 0.3), &Budget::default()).unwrap();
    let mut places = along(&plan.points, step);
    if back { places.extend(places.clone().iter().rev().map(|p| (p.0, p.1, p.2 + 3.0))) }
    let mut eye = Eye::new(&made.world, flat::<f64>());
    places.into_iter().map(|p| (p, eye.look(&at(p.0, p.1, 0.3, p.2)))).collect()
}

fn build(drive: &[((f64, f64, f64), LaserScan)], settings: MapSettings) -> OccupancyGrid {
    let mut map = OccupancyGrid::new(settings).unwrap();
    for (p, scan) in drive { map.add_scan(scan, &at(p.0, p.1, 0.3, p.2)).unwrap(); }
    map
}

#[test]
#[ignore]
fn first_look() {
    let made = office(1).unwrap();
    let drive = drive(&made, [30.0, 20.0], 0.1, false);
    let t = Instant::now();
    let map = build(&drive, MapSettings::default());
    println!("{} scans, {:.3} ms each", drive.len(), t.elapsed().as_secs_f64() * 1e3 / drive.len() as f64);
    show(&map, 4);
    let places: Vec<_> = drive.iter().map(|d| d.0).collect();
    println!("{:?}", score(&map, &made.world, &places, 12.0, 0.3));
    let t = Instant::now();
    let field = DistanceField::new(&map, map.grid(), 2.0).unwrap();
    println!("field {} cells {:.2} ms", field.grid().len(), t.elapsed().as_secs_f64() * 1e3);
}

fn places() -> Vec<(thunderjaw_sim::Generated, [f64; 2])> {
    let mut all = vec![(office(1).unwrap(), [30.0, 20.0]), (warehouse(2).unwrap(), [30.0, 20.0]), (hall(20, 3), [20.0, 14.0])];
    all.extend(office(4).map(|made| (made, [30.0, 20.0])));
    all
}

fn table(name: &str, drives: &[(thunderjaw_sim::Generated, Vec<((f64, f64, f64), LaserScan)>)], make: impl Fn(&[((f64, f64, f64), LaserScan)]) -> OccupancyGrid) {
    let mut sum = Score::default();
    for (made, drive) in drives {
        let places: Vec<_> = drive.iter().map(|d| d.0).step_by(3).collect();
        let s = score(&make(drive), &made.world, &places, 12.0, 0.3);
        sum.found += s.found / drives.len() as f64; sum.ghosts += s.ghosts / drives.len() as f64; sum.open += s.open / drives.len() as f64; sum.holes += s.holes;
    }
    println!("{name:44} walls found {:5.1} %  ghosts {:5.2} %  open {:5.1} %  holes {}", sum.found * 100.0, sum.ghosts * 100.0, sum.open * 100.0, sum.holes);
}

#[test]
#[ignore]
fn once_in_each_scan() {
    let drives: Vec<_> = places().into_iter().map(|(made, size)| { let d = drive(&made, size, 0.2, false); (made, d) }).collect();
    let base = MapSettings::default();
    table("each cell once in a scan", &drives, |d| build(d, base));
    table("each beam by itself", &drives, |d| {
        let mut map = OccupancyGrid::new(base).unwrap();
        for (p, scan) in d {
            let pose = at(p.0, p.1, 0.3, p.2);
            let from = Point2::new(p.0, p.1);
            for (beam, &range) in scan.ranges.iter().enumerate() {
                let (sin, cos) = scan.angle(beam).sin_cos();
                let end = |r: f64| [pose.to_parent(Point3::new(cos * r, sin * r, 0.0)).xy()];
                if range.is_finite() { map.add(from, &end(range), &[]).unwrap(); } else if range > 0.0 { map.add(from, &[], &end(scan.max_range)).unwrap(); }
            }
        }
        map
    });
}

#[test]
#[ignore]
fn numbers() {
    let drives: Vec<_> = places().into_iter().take(3).map(|(made, size)| { let d = drive(&made, size, 0.2, false); (made, d) }).collect();
    let base = MapSettings::default();
    for (hit, miss) in [(0.7, 0.4), (0.9, 0.4), (0.7, 0.45), (0.55, 0.49), (0.6, 0.4), (0.7, 0.3)] { table(&format!("hit {hit} miss {miss}"), &drives, |d| build(d, MapSettings { hit, miss, ..base })) }
    for (least, most) in [(0.12, 0.97), (0.02, 0.98), (0.001, 0.999)] { table(&format!("least {least} most {most}"), &drives, |d| build(d, MapSettings { least, most, ..base })) }
    for (free, occupied) in [(0.5, 0.5), (0.45, 0.65), (0.35, 0.65), (0.2, 0.8)] { table(&format!("free {free} occupied {occupied}"), &drives, |d| build(d, MapSettings { free, occupied, ..base })) }
}

#[test]
#[ignore]
fn cells() {
    let drives: Vec<_> = places().into_iter().take(3).map(|(made, size)| { let d = drive(&made, size, 0.2, false); (made, d) }).collect();
    for cell in [0.025, 0.05, 0.1] {
        let t = Instant::now();
        for (_, d) in &drives { build(d, MapSettings { cell, ..MapSettings::default() }); }
        let ms = t.elapsed().as_secs_f64() * 1e3 / drives.iter().map(|d| d.1.len()).sum::<usize>() as f64;
        table(&format!("cell {cell}, {ms:.2} ms a scan"), &drives, |d| build(d, MapSettings { cell, ..MapSettings::default() }));
    }
}

/// How much too small a clearance is that is read from the field.
#[test]
#[ignore]
fn how_tight() {
    let mut rng = Rng::new(5);
    let made = office(1).unwrap();
    let map = build(&drive(&made, [30.0, 20.0], 0.3, false), MapSettings::default());
    let field = DistanceField::new(&map, map.grid(), 5.0).unwrap();
    let grid = *field.grid();
    let far = |c: [i64; 2]| { let c = c.map(|a| a.max(0) as usize); if c[0] < grid.size[0] && c[1] < grid.size[1] { (field.distances()[grid.index(c)], grid.center(c)) } else { (0.0, grid.low) } };
    let (mut loss, mut worst, mut n) = ([0.0f64; 4], [0.0f64; 4], 0);
    let mut over = 0.0f64;
    let b = grid.bounds();
    let (mut tm, mut tf) = (0.0, 0.0);
    for _ in 0..40_000 {
        let p = Point2::new(b.low.x + rng.uniform::<f64>() * (b.high.x - b.low.x), b.low.y + rng.uniform::<f64>() * (b.high.y - b.low.y));
        let t = Instant::now();
        let truth = map.clearance(&p).unwrap();
        tm += t.elapsed().as_secs_f64();
        if truth <= 0.0 || truth > 4.0 { continue }
        let t = Instant::now();
        std::hint::black_box(field.clearance(&p));
        tf += t.elapsed().as_secs_f64();
        let bound = |c: [i64; 2]| { let (d, m) = far(c); d - (m - p).norm() };
        let c = grid.cell_at(&p).unwrap().map(|c| c as i64);
        let q = (p - grid.low) / grid.cell;
        let s = [((q.x - 0.5).floor()) as i64, ((q.y - 0.5).floor()) as i64];
        let a = bound(c);
        let four = (0..4).map(|k| bound([s[0] + (k & 1), s[1] + (k >> 1)])).fold(0.0, f64::max);
        let nine = (0..9).map(|k| bound([c[0] + k % 3 - 1, c[1] + k / 3 - 1])).fold(0.0, f64::max);
        let blend = field.slope(&p).unwrap().0;
        over = over.max(blend - truth);
        for (i, v) in [a, four, nine, blend].into_iter().enumerate() { loss[i] += truth - v; worst[i] = worst[i].max(truth - v); assert!(i == 3 || v <= truth + 1e-9) }
        n += 1;
    }
    let mm = |v: [f64; 4]| v.map(|v| (v * 1e4).round() / 10.0);
    println!("mm too small on average {:?}, at most {:?} (one, four, nine, blended); blended too large by {:.1} mm at most", mm(loss.map(|l| l / n as f64)), mm(worst), over * 1e3);
    println!("map {:.0} ns, field {:.0} ns a question", tm / 4e4 * 1e9, tf / n as f64 * 1e9);
}

/// Planning on a finished map, against planning in the world itself.
#[test]
#[ignore]
fn planning() {
    for (made, size) in places().into_iter().take(3) {
        let map = build(&drive(&made, size, 0.2, false), MapSettings::default());
        let area = Bounds::new([0.0, 0.0], size);
        let t = Instant::now();
        let field = DistanceField::new(&map, map.grid_over(&area), 2.0).unwrap();
        println!("field {:.1} ms", t.elapsed().as_secs_f64() * 1e3);
        let mut rng = Rng::new(9);
        let real = Inflated::new(&made.world, 0.3);
        let mut requests = vec![];
        while requests.len() < 12 {
            let mut any = || Point2::new(rng.uniform::<f64>() * size[0], rng.uniform::<f64>() * size[1]);
            let (a, b) = (any(), any());
            let known = |p: &Point2<f64>| Inflated::new(&map, 0.35).is_free(p);
            if known(&a) && known(&b) && real.is_free(&a) && real.is_free(&b) { requests.push(Request::new([a.x, a.y], [b.x, b.y], area)) }
        }
        let worlds: [(&str, &dyn Occupancy<2>); 3] = [("world", &made.world), ("map", &map), ("field", &field)];
        for planner in [&AStar { cell: 0.1, weight: 1.0 } as &dyn Planner<2>, &ThetaStar { cell: 0.1, weight: 1.0 }] {
            for (name, world) in worlds {
                let world = Inflated::new(world, 0.3);
                let (mut ms, mut length, mut none, mut least) = (0.0, 0.0, 0, f64::INFINITY);
                for request in &requests {
                    let t = Instant::now();
                    let plan = planner.plan(request, &world, &Budget::default());
                    ms += t.elapsed().as_secs_f64() * 1e3 / requests.len() as f64;
                    let Ok(plan) = plan else { none += 1; continue };
                    length += plan.length;
                    for p in along(&plan.points, 0.02) { least = least.min(Occupancy::<2>::clearance(&made.world, &Point2::new(p.0, p.1)).unwrap()) }
                }
                println!("  {name:6} {ms:8.1} ms  {length:7.1} m in all, {none} without a way, nearest {least:.3} m");
            }
        }
    }
}

/// Finds its way through a place it has never seen, with a map that grows on the way.
#[test]
#[ignore]
fn into_the_unknown() {
    for (made, size) in places().into_iter().take(3) {
        let area = Bounds::new([0.0, 0.0], size);
        let mut map = OccupancyGrid::new(MapSettings::default()).unwrap();
        let mut eye = Eye::new(&made.world, flat::<f64>());
        let mut request = Request::new([made.start.x, made.start.y], [made.goal.x, made.goal.y], area);
        let planner = DStarLite { cell: 0.1 };
        let (mut route, mut other) = (Planner::<2>::route(&planner), Planner::<2>::route(&planner));
        let mut field: Option<DistanceField<2>> = None;
        let mut ms = [0.0; 7];
        let (mut boxes, mut share, mut steps, mut driven, mut least) = (0, 0.0, 0, 0.0, f64::INFINITY);
        while (request.start - request.goal).norm() > 0.05 && steps < 400 {
            let scan = eye.look(&at(request.start.x, request.start.y, 0.3, 0.0));
            let mut clock = Instant::now();
            let mut lap = |i: usize| { ms[i] += clock.elapsed().as_secs_f64() * 1e3; clock = Instant::now() };
            let changed = map.add_scan(&scan, &at(request.start.x, request.start.y, 0.3, 0.0)).unwrap();
            lap(0);
            let grid = map.grid_over(&area);
            match &mut field { Some(field) => field.update(&map.hopeful(), &changed), None => field = Some(DistanceField::new(&map.hopeful(), grid, 1.0).unwrap()) }
            lap(1);
            let again = DistanceField::new(&map.hopeful(), grid, 1.0).unwrap();
            lap(2);
            let field = field.as_ref().unwrap();
            assert!(*field == again);
            let world = Inflated::new(field, 0.3);
            lap(3);
            // The planner asks about places up to the robot's radius away from a change.
            let near: Vec<_> = changed.iter().map(|b| b.grown(0.35)).collect();
            let plan = route.replan(&request, &near, &world, &Budget::default());
            lap(4);
            let one = near.iter().copied().reduce(|a, b| Bounds { low: a.low.inf(&b.low), high: a.high.sup(&b.high) });
            let plan2 = other.replan(&request, one.as_slice(), &world, &Budget::default());
            lap(5);
            let fresh = AStar { cell: 0.1, weight: 1.0 }.plan(&request, &world, &Budget::default());
            lap(6);
            boxes += changed.len();
            share += changed.iter().map(|b| { let s = b.high - b.low; s.x * s.y }).sum::<f64>() / (size[0] * size[1]);
            let (plan, fresh, plan2) = match (plan, fresh, plan2) { (Ok(a), Ok(b), Ok(c)) => (a, b, c), (a, b, _) => { println!("  no way at {:?}: {:?} {:?}", request.start, a.err().map(|e| e.why), b.err().map(|e| e.why)); break } };
            assert!((plan.cost - fresh.cost).abs() < 1e-9 && (plan2.cost - fresh.cost).abs() < 1e-9, "{} {} {}", plan.cost, plan2.cost, fresh.cost);
            // Half a metre along the plan.
            let next = along(&plan.points, 0.05).into_iter().take(11).last().unwrap();
            let next = if plan.length < 0.55 { request.goal } else { Point2::new(next.0, next.1) };
            driven += (next - request.start).norm();
            least = least.min(Occupancy::<2>::clearance(&made.world, &next).unwrap());
            request.start = next;
            steps += 1;
        }
        let n = steps.max(1) as f64;
        println!("{steps} steps, {driven:.1} m, nearest {least:.3}; {:.1} boxes that cover {:.1} %", boxes as f64 / n, share / n * 100.0);
        println!("  ms each: scan {:.2}, field updated {:.2}, field anew {:.2}, D* Lite {:.2}, with one box {:.2}, A* {:.2}", ms[0] / n, ms[1] / n, ms[2] / n, ms[4] / n, ms[5] / n, ms[6] / n);
    }
}
