use serde::{Deserialize, Serialize};
use crate::{Error, Result, Solid, Terrain, World};
use std::collections::VecDeque;
use thunderjaw_core::{Occupancy, Point2, Rng};

/// A world by description: the same description always gives the same world. Arrives in 0.4.0.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WorldGen {
    pub place: Place,
    pub size: [f64; 2], // m, along x and y
    pub seed: u64,
    /// The gap a robot must be able to pass, from its middle to its edge.
    pub robot_radius: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
#[non_exhaustive]
pub enum Place {
    /// Rows of shelving along x, with bays left out here and there.
    Warehouse { aisle_width: f64, shelf_depth: f64 },
    /// Rooms in a grid, joined by doors.
    Office { rooms: [u32; 2], door_width: f64 },
    /// One open hall with scattered crates.
    Hall { crates: u32 },
    /// Open country without walls, for robots with legs: bumps up to this tall and about this far
    /// apart, and level where a robot starts and where it goes.
    Field { height: f64, spacing: f64 },
    /// A walled yard of the same kind of ground, with crates on it, and at its far end a house of
    /// two rooms with a level floor. The door from the yard leads into the nearer room, and the
    /// goal is in the middle of the other.
    Yard { height: f64, spacing: f64, crates: u32, door_width: f64 },
}

#[derive(Clone)]
pub struct Generated {
    pub world: World,
    pub start: Point2<f64>, // bottom left
    pub goal: Point2<f64>,  // top right
}

const WALL: f64 = 0.15;
const HEIGHT: f64 = 2.0;
const HOUSE: f64 = 0.35; // of the whole place

impl WorldGen {
    pub fn build(&self) -> Result<Generated> {
        let [w, h] = self.size;
        let mut rng = Rng::new(self.seed);
        let mut world = World::new();
        let margin = self.robot_radius + 0.5;
        let (start, mut goal) = (Point2::new(margin, margin), Point2::new(w - margin, h - margin));
        if let Place::Field { height, spacing } = self.place {
            world.set_terrain(self.rough(height, spacing, |place| [start, goal].iter().map(|level| (place - level).norm() - self.robot_radius).fold(f64::MAX, f64::min)))?;
            return Ok(Generated { world, start, goal });
        }
        for (size, x, y) in [
            ([w, WALL], w / 2.0, 0.0),
            ([w, WALL], w / 2.0, h),
            ([WALL, h], 0.0, h / 2.0),
            ([WALL, h], w, h / 2.0),
        ] {
            block(&mut world, size, x, y);
        }
        match self.place {
            Place::Warehouse { aisle_width, shelf_depth } => {
                self.shelves(&mut world, &mut rng, aisle_width, shelf_depth)
            }
            Place::Office { rooms, door_width } => self.rooms(&mut world, &mut rng, rooms, door_width),
            Place::Hall { crates } => self.crates(&mut world, &mut rng, crates),
            Place::Yard { crates, door_width, .. } => goal = self.house(&mut world, &mut rng, crates, door_width),
            Place::Field { .. } => unreachable!("it has no walls"),
        }
        // Reported and never quietly redrawn, so that a seed always names one world.
        if !self.way_through(&world, start, goal) {
            return Err(Error::NoWayThrough { seed: self.seed });
        }
        // The ground comes last, because the way was looked for on a flat floor.
        if let Place::Yard { height, spacing, .. } = self.place {
            let front = HOUSE.mul_add(-self.size[0], self.size[0]);
            world.set_terrain(self.rough(height, spacing, |place| (front - place.x).min((place - start).norm() - self.robot_radius)))?;
        }
        Ok(Generated { world, start, goal })
    }

    /// Bumps that rise over half a metre, from places that are level. `far` says how far off those are.
    fn rough(&self, height: f64, spacing: f64, far: impl Fn(Point2<f64>) -> f64) -> Terrain {
        let mut terrain = Terrain::rough(self.size, height, spacing, self.seed);
        for (row, heights) in terrain.heights.iter_mut().enumerate() {
            for (column, height) in heights.iter_mut().enumerate() {
                let here = Point2::new(column as f64, row as f64) * terrain.cell;
                *height *= (far(here) / 0.5).clamp(0.0, 1.0);
            }
        }
        terrain
    }

    fn shelves(&self, world: &mut World, rng: &mut Rng, aisle: f64, depth: f64) {
        let (bay, ends) = (2.5, aisle); // an open lane at both ends of every row
        let bays = ((self.size[0] - 2.0 * ends) / bay) as u32;
        let mut y = aisle + depth / 2.0;
        while y + depth / 2.0 + aisle <= self.size[1] {
            for i in 0..bays {
                if rng.uniform::<f64>() < 0.85 {
                    block(world, [bay, depth], ends + (f64::from(i) + 0.5) * bay, y);
                }
            }
            y += depth + aisle;
        }
    }

    fn rooms(&self, world: &mut World, rng: &mut Rng, rooms: [u32; 2], door: f64) {
        let (dx, dy) = (self.size[0] / f64::from(rooms[0]), self.size[1] / f64::from(rooms[1]));
        // One wall between two rooms: solid, or two pieces with a door somewhere between them.
        let mut wall = |along_x: bool, fixed: f64, from: f64, length: f64| {
            let has_door = rng.uniform::<f64>() < 0.8;
            let gap = 0.3 + rng.uniform::<f64>() * (length - door - 0.6);
            let pieces = if has_door {
                vec![(from, gap), (from + gap + door, length - gap - door)]
            } else {
                vec![(from, length)]
            };
            for (start, long) in pieces {
                let middle = start + long / 2.0;
                match along_x {
                    true => block(world, [long, WALL], middle, fixed),
                    false => block(world, [WALL, long], fixed, middle),
                }
            }
        };
        for i in 0..rooms[0] {
            for j in 0..rooms[1] {
                let (x, y) = (f64::from(i) * dx, f64::from(j) * dy);
                if i > 0 { wall(false, x, y, dy); }
                if j > 0 { wall(true, y, x, dx); }
            }
        }
    }

    /// The house at the far end, and crates in front of it. It gives the middle of the inner room.
    fn house(&self, world: &mut World, rng: &mut Rng, crates: u32, door: f64) -> Point2<f64> {
        let [w, h] = self.size;
        let (deep, half) = (HOUSE * w, h / 2.0);
        let front = w - deep;
        // A wall from here to there with a door in it, or none.
        let mut wall = |along_x: bool, fixed: f64, from: f64, length: f64, has_door: bool| {
            let gap = if has_door { 0.4 + rng.uniform::<f64>() * (length - door - 0.8) } else { length };
            for (start, long) in [(from, gap), (from + gap + door, length - gap - door)] {
                if long <= 0.0 { continue }
                let middle = start + long / 2.0;
                if along_x { block(world, [long, WALL], middle, fixed) } else { block(world, [WALL, long], fixed, middle) }
            }
        };
        wall(false, front, 0.0, half, true);
        wall(false, front, half, half, false);
        wall(true, half, front, deep, true);
        for _ in 0..crates {
            let mut between = |low: f64, high: f64| low + rng.uniform::<f64>() * (high - low);
            let size = [between(0.3, 0.9), between(0.3, 0.9), between(0.5, 1.0)];
            let (x, y, yaw) = (between(0.8, front - 0.8), between(0.8, h - 0.8), between(0.0, core::f64::consts::PI));
            if x.max(y) > 2.0 { world.add(Solid::block(size, x, y, yaw)); }
        }
        Point2::new(front + deep / 2.0, half * 1.5)
    }

    fn crates(&self, world: &mut World, rng: &mut Rng, count: u32) {
        let clear = 2.0 * self.robot_radius + 1.0; // room to stand at the start and the goal
        let [w, h] = self.size;
        for _ in 0..count {
            let mut between = |low: f64, high: f64| low + rng.uniform::<f64>() * (high - low);
            let size = [between(0.4, 1.6), between(0.4, 1.6), HEIGHT / 2.0];
            let (x, y) = (between(1.0, w - 1.0), between(1.0, h - 1.0));
            let yaw = between(0.0, core::f64::consts::PI);
            let near = |cx: f64, cy: f64| (x - cx).abs().max((y - cy).abs()) < clear + 1.0;
            if !near(0.0, 0.0) && !near(w, h) {
                world.add(Solid::block(size, x, y, yaw));
            }
        }
    }

    /// A plain flood fill over a coarse grid. `sim` cannot use the planners, which sit beside it.
    fn way_through(&self, world: &World, start: Point2<f64>, goal: Point2<f64>) -> bool {
        const CELL: f64 = 0.2;
        let (nx, ny) = ((self.size[0] / CELL) as i32, (self.size[1] / CELL) as i32);
        let cell = |p: Point2<f64>| ((p.x / CELL) as i32, (p.y / CELL) as i32);
        let (start, goal) = (cell(start), cell(goal));
        let mut seen = vec![false; (nx * ny) as usize];
        let mut queue = VecDeque::from([start]);
        while let Some((i, j)) = queue.pop_front() {
            if (i, j) == goal {
                return true;
            }
            for (i, j) in [(i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)] {
                if i < 0 || j < 0 || i >= nx || j >= ny { continue; }
                let known = &mut seen[(j * nx + i) as usize];
                let middle = Point2::new((f64::from(i) + 0.5) * CELL, (f64::from(j) + 0.5) * CELL);
                if !*known && world.clearance(&middle) > Some(self.robot_radius) {
                    queue.push_back((i, j));
                }
                *known = true;
            }
        }
        false
    }
}

fn block(world: &mut World, [x_size, y_size]: [f64; 2], x: f64, y: f64) {
    world.add(Solid::block([x_size, y_size, HEIGHT], x, y, 0.0));
}
