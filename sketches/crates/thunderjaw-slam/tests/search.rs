//! The matcher that needs no first guess.
mod common;
use common::*;
use std::time::Instant;
use thunderjaw_cloud::{Sampling, scan_to_cloud};
use thunderjaw_core::*;
use thunderjaw_mapping::*;
use thunderjaw_slam::{Picture, Search};
use thunderjaw_sim::*;

fn look(world: &World, at: &Transform3, seed: u64, lidar: &Lidar2) -> Vec<Point2<f64>> {
    let mut s = Simulation::<f64>::new(world.clone(), Duration::from_millis(10), seed);
    let robot = s.add_robot("rover", Kinematic::new(Omni::default(), Transform3::identity())).unwrap();
    let id = s.mount(robot, "eye", *at, 100.0, lidar.clone()).unwrap();
    let report = s.step().unwrap();
    scan_to_cloud(report.readings_of(id).next().unwrap().value, &Sampling::default()).unwrap().points.iter().map(|p| p.xy()).collect()
}

/// Every pose of the window, one after the other.
fn by_force(points: &[Point2<f64>], on: &Picture, guess: &Transform2, search: &Search) -> f64 {
    let mut taken: Vec<Point2<f64>> = vec![];
    for &p in points { if taken.last().is_none_or(|last| (p - last).norm() >= search.spacing) { taken.push(p) } }
    let far = taken.iter().map(|p| p.coords.norm()).fold(0.0, f64::max);
    let grid = on.grid();
    let turns = (search.turn / (grid.cell / far)).ceil() as i32;
    let window = (search.reach / grid.cell).ceil() as i32;
    let mut best = 0;
    for turn in -turns..=turns {
        let pose = Transform2 { angle: guess.angle + search.turn * f64::from(turn) / f64::from(turns), translation: guess.translation };
        let cells: Vec<_> = taken.iter().map(|&p| { let at = pose.to_parent(p) - grid.low; [(at.x / grid.cell).floor() as i32, (at.y / grid.cell).floor() as i32] }).collect();
        for y in -window..=window { for x in -window..=window {
            let sum = cells.iter().map(|c| { let (x, y) = (c[0] + x, c[1] + y); if x >= 0 && y >= 0 && (x as usize) < grid.size[0] && (y as usize) < grid.size[1] { u32::from(on.cells()[y as usize * grid.size[0] + x as usize]) } else { 0 } }).sum::<u32>();
            best = best.max(sum);
        } }
    }
    f64::from(best) / 255.0 / taken.len() as f64
}

#[test]
fn it_misses_nothing() {
    let mut rng = Rng::new(1);
    for seed in 0..6 {
        let (made, _) = made(seed % 3, seed / 3).unwrap();
        let place = Transform3::from_translation(made.start.x, made.start.y, 0.4);
        let first = look(&made.world, &place, seed, &Lidar2::default());
        let picture = Picture::new(&first, 0.05, 0.05).unwrap();
        for _ in 0..2 {
            let mut any = |size: f64| (rng.uniform::<f64>() - 0.5) * 2.0 * size;
            let moved = Transform2::new(any(0.3), any(0.5), any(0.5));
            let second = look(&made.world, &(place * moved.to_spatial(0.0)), seed + 100, &Lidar2::default());
            let search = Search { reach: 0.6, turn: 0.35, least: 0.05, ..Default::default() };
            let found = search.find(&second, &picture, &Transform2::identity()).unwrap().unwrap();
            assert!((found.score - by_force(&second, &picture, &Transform2::identity(), &search)).abs() < 1e-12);
            let off = found.pose.minus(&moved);
            assert!(off.linear.norm() < 0.08 && off.angular.abs() < 0.015, "{seed}: {off:?} {}", found.score);
            // Of itself it always says how good the pose is that it gives.
            let again = Search { reach: 0.0, turn: 0.0, least: 0.05, ..search }.find(&second, &picture, &found.pose).unwrap().unwrap();
            assert!((again.score - found.score).abs() < 0.06);
        }
    }
}

/// A robot that is put down anywhere on a map it has.
#[test]
#[ignore]
fn put_down_anywhere() {
    for kind in 0..3 {
        let (made, size) = made(kind, 1).unwrap();
        let area = Bounds::new([0.0, 0.0], size);
        let mut map = OccupancyGrid::<f64>::new(MapSettings::default()).unwrap();
        let grid = map.grid_over(&area);
        map.draw(&grid, |cell| { let p = grid.center(cell); if Occupancy::<3>::clearance(&made.world, &Point3::new(p.x, p.y, 0.45)).unwrap() > 0.0 { CellState::Free } else { CellState::Occupied } });
        // Only the outsides of walls: a beam never ends further in.
        let walls: Vec<_> = (0..grid.len()).map(|i| grid.cell(i)).filter(|&cell| { let p = grid.center(cell); let c = |p: Point2<f64>| Occupancy::<3>::clearance(&made.world, &Point3::new(p.x, p.y, 0.45)).unwrap(); c(p) <= 0.0 && [[0.05, 0.0], [-0.05, 0.0], [0.0, 0.05], [0.0, -0.05]].iter().any(|d| c(p + Vector2::from(*d)) > 0.0) }).map(|cell| grid.center(cell)).collect();
        let clock = Instant::now();
        let picture = Picture::new(&walls, 0.05, 0.05).unwrap();
        let built = clock.elapsed().as_secs_f64() * 1e3;
        let mut rng = Rng::new(kind);
        let (mut good, mut ms, mut most, mut scores) = (0, 0.0, 0.0f64, vec![]);
        let n = 20;
        for seed in 0..n {
            let at = loop { let p = Point2::new(rng.uniform::<f64>() * size[0], rng.uniform::<f64>() * size[1]); if thunderjaw_planning::Inflated::new(&made.world, 0.3).is_free(&p) { break p } };
            let truth = Transform2::new(rng.uniform::<f64>() * 6.28, at.x, at.y);
            let points = look(&made.world, &truth.to_spatial(0.45), seed, &Lidar2::default());
            let search = Search { reach: size[0] / 2.0, turn: std::f64::consts::PI, least: 0.3, ..Default::default() };
            let clock = Instant::now();
            let found = search.find(&points, &picture, &Transform2::new(0.0, size[0] / 2.0, size[1] / 2.0)).unwrap();
            let took = clock.elapsed().as_secs_f64() * 1e3;
            ms += took; most = most.max(took);
            let Some(found) = found else { scores.push(-1.0); continue };
            let off = found.pose.minus(&truth);
            let right = off.linear.norm() < 0.15 && off.angular.abs() < 0.03;
            if !right {
                let own = Search { reach: 0.1, turn: 0.02, least: 0.01, ..Default::default() }.find(&points, &picture, &truth).unwrap().unwrap();
                // Beams that would have gone through walls.
                let through = |pose: &Transform2| { let from = pose.to_parent(Point2::origin()); points.iter().filter(|p| { let to = pose.to_parent(**p); let short = from + (to - from) * (1.0 - 0.2 / (to - from).norm()).max(0.0); !map.is_segment_free(&from, &short) }).count() };
                println!("    truth {:.2} {:.2} {:.2} score {:.3}, {} through; found {:.2} {:.2} {:.2} score {:.3}, {} through, {} points", truth.translation.x, truth.translation.y, truth.angle, own.score, through(&truth), found.pose.translation.x, found.pose.translation.y, found.pose.angle, found.score, through(&found.pose), points.len());
            }
            good += usize::from(right);
            scores.push(if right { found.score } else { -found.score });
        }
        println!("{kind}: {good} of {n}, picture {built:.1} ms, {:.0} ms each, at most {most:.0}; scores {scores:.2?}", ms / n as f64);
    }
}
