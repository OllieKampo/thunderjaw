#![allow(dead_code)]
use thunderjaw_core::*;
use thunderjaw_mapping::*;
use thunderjaw_sim::{Generated, Kinematic, Lidar2, Lidar3, Omni, Place, Sensor, Simulation, World, WorldGen};

pub fn at<T: Float>(x: f64, y: f64, z: f64, yaw: f64) -> Transform3<T> {
    let l = T::lit;
    Transform3::new(Rotation::from_euler_angles(l(0.0), l(0.0), l(yaw)), Vector3::new(l(x), l(y), l(z)))
}

pub fn make(place: Place, size: [f64; 2], seed: u64) -> Option<Generated> { WorldGen { place, size, seed, robot_radius: 0.3 }.build().ok() }
pub fn office(seed: u64) -> Option<Generated> { make(Place::Office { rooms: [4, 3], door_width: 1.0 }, [30.0, 20.0], seed) }
pub fn hall(crates: u32, seed: u64) -> Generated { make(Place::Hall { crates }, [20.0, 14.0], seed).unwrap() }
pub fn warehouse(seed: u64) -> Option<Generated> { make(Place::Warehouse { aisle_width: 2.0, shelf_depth: 1.0 }, [30.0, 20.0], seed) }

/// What a sensor sees from places in a world, one after the other.
pub struct Eye<T: Float, S: Sensor<T> + Clone + 'static> { world: World, sensor: S, seed: u64, _t: std::marker::PhantomData<T> }
impl<T: Float, S: Sensor<T, Output: Clone> + Clone + 'static> Eye<T, S> {
    pub fn new(world: &World, sensor: S) -> Self { Self { world: world.clone(), sensor, seed: 0, _t: Default::default() } }
    pub fn look(&mut self, from: &Transform3<T>) -> S::Output {
        self.seed += 1;
        let mut sim = Simulation::<T>::new(self.world.clone(), Duration::from_millis(10), self.seed);
        let robot = sim.add_robot("rover", Kinematic::new(Omni::default(), Transform3::identity())).unwrap();
        let id = sim.mount(robot, "eye", *from, 100.0, self.sensor.clone()).unwrap();
        let report = sim.step().unwrap();
        report.readings_of(id).next().unwrap().value.clone()
    }
}

pub fn flat<T: Float>() -> Lidar2<T> { Lidar2::default() }
pub fn rings<T: Float>() -> Lidar3<T> { Lidar3::default() }

/// Places along a path, this far apart, looking ahead.
pub fn along(points: &[Point2<f64>], step: f64) -> Vec<(f64, f64, f64)> {
    let mut all = vec![];
    let mut left = 0.0;
    for two in points.windows(2) {
        let way = two[1] - two[0];
        let long = way.norm();
        let mut at = left;
        while at < long {
            let p = two[0] + way * (at / long);
            all.push((p.x, p.y, way.y.atan2(way.x)));
            at += step;
        }
        left = at - long;
    }
    all
}

/// How a map compares with the world it was made in.
#[derive(Default, Debug, Clone, Copy)]
pub struct Score {
    /// Of the cells of walls that some beam must have reached, how many are occupied.
    pub found: f64,
    /// Of all cells that are said to be occupied, how many lie more than a cell off any wall.
    pub ghosts: f64,
    /// Of the cells wholly inside open space that beams went over, how many are free.
    pub open: f64,
    /// How many cells that are said to be free have a wall through their middle.
    pub holes: usize,
    pub cells: usize,
}

/// `seen` says whether a wall's cell could be seen: from any of these places, with nothing between.
pub fn score(map: &OccupancyGrid, world: &World, from: &[(f64, f64, f64)], range: f64, height: f64) -> Score {
    let grid = map.grid();
    let cell = grid.cell;
    let deep = |p: &Point2<f64>| Occupancy::<3>::clearance(world, &Point3::new(p.x, p.y, height)).unwrap();
    let (mut walls, mut found, mut occupied, mut ghosts, mut space, mut open, mut holes) = (0, 0, 0, 0, 0, 0, 0);
    for index in 0..grid.len() {
        let p = grid.center(grid.cell(index));
        let clear = deep(&p);
        let state = map.state(&p);
        if state == CellState::Occupied { occupied += 1; if clear > cell * 1.71 { ghosts += 1 } }
        let near = |p: &Point2<f64>| from.iter().any(|&(x, y, _)| {
            let eye = Point3::new(x, y, height);
            let way = Vector3::new(p.x - x, p.y - y, 0.0);
            let long = way.norm();
            long < range && long > 0.2 && world.cast_ray(&eye, &(way / long), long + 1.0).is_none_or(|hit| hit.range > long - cell * 0.75)
        });
        if clear <= 0.0 { if state == CellState::Free { holes += 1 }
            if (0..4).any(|k| { let d = [[cell, 0.0], [-cell, 0.0], [0.0, cell], [0.0, -cell]][k]; deep(&(p + Vector2::new(d[0], d[1]))) > 0.0 }) && near(&p) { walls += 1; if state == CellState::Occupied { found += 1 } }
        } else if clear > cell * 1.5 && near(&p) { space += 1; if state == CellState::Free { open += 1 } }
    }
    Score { found: found as f64 / walls as f64, ghosts: ghosts as f64 / occupied as f64, open: open as f64 / space as f64, holes, cells: grid.len() }
}

pub fn show(map: &OccupancyGrid, every: usize) {
    let grid = map.grid();
    for y in (0..grid.size[1]).rev().step_by(every) {
        let line: String = (0..grid.size[0]).step_by(every).map(|x| match map.state(&grid.center([x, y])) { CellState::Free => '.', CellState::Occupied => '#', CellState::Unknown => ' ' }).collect();
        println!("{line}");
    }
}
