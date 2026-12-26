//! Maps in space.
mod common;
use common::*;
use std::time::Instant;
use thunderjaw_cloud::ToScan;
use thunderjaw_core::*;
use thunderjaw_mapping::*;
use thunderjaw_planning::{AStar, Budget, Inflated, Planner, Request};
use thunderjaw_sim::{Generated, Lidar3};

fn fine(beams: u32) -> Lidar3 {
    Lidar3 { rings: (0..64).map(|i| (-25.0 + 40.0 * f64::from(i) / 63.0_f64).to_radians()).collect(), beams, ..Lidar3::default() }
}
fn places() -> Vec<(&'static str, Generated, [f64; 2])> {
    vec![("office", office(0).unwrap(), [30.0, 20.0]), ("warehouse", warehouse(1).unwrap(), [30.0, 20.0]), ("hall", hall(25, 2), [20.0, 14.0])]
}
fn drive(made: &Generated, size: [f64; 2], step: f64, lidar: Lidar3) -> Vec<((f64, f64, f64), PointCloud)> {
    let request = Request::new([made.start.x, made.start.y], [made.goal.x, made.goal.y], Bounds::new([0.0, 0.0], size));
    let plan = AStar { cell: 0.1, weight: 1.0 }.plan(&request, &Inflated::new(&made.world, 0.3), &Budget::default()).unwrap();
    let mut eye = Eye::new(&made.world, lidar);
    along(&plan.points, step).into_iter().map(|p| (p, eye.look(&at(p.0, p.1, 0.45, p.2)))).collect()
}

#[test]
#[ignore]
fn voxels() {
    std::thread::scope(|threads| for (name, made, size) in places() { threads.spawn(move || {
        for (rings, lidar) in [("16 x 360", Lidar3::default()), ("64 x 1024", fine(1024))] {
            let d = drive(&made, size, if rings.starts_with("16") { 0.2 } else { 1.0 }, lidar.clone());
            for cell in [0.05, 0.1] {
                let mut map = VoxelMap::new(MapSettings { cell, ..Default::default() }).unwrap();
                let (mut ms, mut boxes) = (0.0, 0);
                for (p, cloud) in &d { let t = Instant::now(); boxes += map.add_cloud(cloud, &at(p.0, p.1, 0.45, p.2)).unwrap().len(); ms += t.elapsed().as_secs_f64() * 1e3 }
                let grid = map.grid();
                let (mut free, mut full, mut holes, mut ghosts) = (0, 0, 0, 0);
                for i in 0..grid.len() {
                    let p = grid.center(grid.cell(i));
                    match map.state(&p) {
                        CellState::Free => { free += 1; if !Occupancy::<3>::is_free(&made.world, &p) { holes += 1 } }
                        CellState::Occupied => { full += 1; if Occupancy::<3>::clearance(&made.world, &p).unwrap() > cell * 1.8 { ghosts += 1 } }
                        _ => {}
                    }
                }
                let (mut found, mut all) = (0, 0);
                for (p, cloud) in &d { for q in &cloud.points { all += 1; if map.state(&at::<f64>(p.0, p.1, 0.45, p.2).to_parent(*q)) == CellState::Occupied { found += 1 } } }
                let blocks = (0..grid.len()).step_by(1).count();
                println!("{name} {rings} cell {cell}: {} clouds of {} points, {:.1} ms each, {} boxes; {free} free, {full} occupied, {blocks} in the box; {:.1} % of points in occupied cells, {holes} holes, {ghosts} ghosts", d.len(), d[0].1.points.len(), ms / d.len() as f64, boxes / d.len(), found as f64 / all as f64 * 100.0);
            }
        }
    }); });
}

/// One map from flattened voxels, one from clouds made into scans.
#[test]
#[ignore]
fn flattened() {
    std::thread::scope(|threads| for (name, made, size) in places() { threads.spawn(move || {
        let d = drive(&made, size, 0.2, Lidar3::default());
        let mut voxels = VoxelMap::new(MapSettings::default()).unwrap();
        let mut grid = OccupancyGrid::new(MapSettings::default()).unwrap();
        let to_scan = ToScan::default();
        for (p, cloud) in &d {
            voxels.add_cloud(cloud, &at(p.0, p.1, 0.45, p.2)).unwrap();
            let scan = to_scan.scan(cloud, &at(0.0, 0.0, 0.45, 0.0)).unwrap();
            grid.add_scan(&scan, &at(p.0, p.1, 0.45, p.2)).unwrap();
        }
        let t = Instant::now();
        let flat = voxels.flatten(0.15, 0.8);
        let ms = t.elapsed().as_secs_f64() * 1e3;
        let from: Vec<_> = d.iter().map(|d| d.0).collect();
        println!("{name}: flattened in {ms:.1} ms {:?}\n    scans {:?}", score(&flat, &made.world, &from, 20.0, 0.45), score(&grid, &made.world, &from, 20.0, 0.45));
    }); });
}
