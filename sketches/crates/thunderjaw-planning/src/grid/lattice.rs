use crate::{NoPlan, Request, SearchStats, Why};
use std::cmp::Ordering;
use thunderjaw_core::{Bounds, Float, Grid, Occupancy, Point, Vector};

/// The centres of the cells and the moves between them, as all three grid planners see them. The
/// start and the goal lie anywhere, and each is joined to the centres around it.
///
/// A move is free only if the straight line it takes is free, so no path jumps a thin wall. Most
/// of those lines are never asked about: a centre with nothing within a metre has free moves on
/// every side.
pub(super) struct Lattice<const D: usize, T: Float> {
    pub grid: Grid<D, T>,
    pub moves: Vec<Move<D, T>>,
    pub reach: T, // the longest move
    seen: Pages<Seen<T>>,
    pub asked: u64,
}

pub(super) struct Move<const D: usize, T: Float> {
    by: [i64; D],
    offset: i64, // the same in cell numbers
    pub length: T,
    sides: u32, // the moves that have to end somewhere free too, so that no corner is cut
}

/// What the world said about one cell. Below zero for what it has not been asked.
#[derive(Clone, Copy)]
struct Seen<T> {
    /// How far away the nearest obstacle is at least, and zero for a blocked cell.
    clear: T,
    cost: T,
}

impl<const D: usize, T: Float> Lattice<D, T> {
    pub fn new(request: &Request<D, T>, cell: T) -> Result<Self, NoPlan<D, T>> {
        let grid = Grid::over(&request.bounds, cell).filter(|grid| grid.len() < u32::MAX as usize - 2);
        let grid = grid.ok_or_else(|| no(Why::CellSize, SearchStats::default()))?;
        let all = 3i64.pow(D as u32);
        let ways = (0..all).map(|n| core::array::from_fn(|i| n / 3i64.pow(i as u32) % 3 - 1));
        let ways: Vec<[i64; D]> = ways.filter(|by| *by != [0; D]).collect();
        let moves = ways.iter().map(|by| {
            let part_of = |other: &[i64; D]| other != by && (0..D).all(|i| other[i] == 0 || other[i] == by[i]);
            Move {
                by: *by,
                offset: (0..D).rev().fold(0, |sum, i| sum * grid.size[i] as i64 + by[i]),
                length: cell * T::lit(by.iter().filter(|b| **b != 0).count() as f64).sqrt(),
                sides: ways.iter().enumerate().filter(|(_, other)| part_of(other)).fold(0, |sum, (i, _)| sum | 1 << i),
            }
        });
        let moves = moves.collect();
        let blank = Seen { clear: -T::one(), cost: -T::one() };
        Ok(Self { grid, moves, reach: cell * T::lit(D as f64).sqrt(), seen: Pages::new(grid.len(), blank), asked: 0 })
    }

    pub fn point(&self, node: u32) -> Point<T, D> { self.grid.center(self.grid.cell(node as usize)) }
    pub fn after(&self, node: u32, by: usize) -> u32 { (i64::from(node) + self.moves[by].offset) as u32 }

    /// How much room there is around a cell's centre, at least.
    fn clear(&mut self, node: u32, world: &dyn Occupancy<D, T>) -> T {
        let known = self.seen.get(node).clear;
        if known >= T::zero() { return known }
        let point = self.point(node);
        self.asked += 1;
        let clear = match world.clearance(&point) {
            Some(clear) => clear.max(T::zero()),
            // It is free, and nobody knows how far around.
            None if world.is_free(&point) => T::default_epsilon() * self.grid.cell,
            None => T::zero(),
        };
        self.seen.get_mut(node).clear = clear;
        // One answer does for every cell inside that circle, or ball.
        if clear > self.reach * T::lit(2.0) {
            for other in self.grid.cells_in(&Bounds { low: point, high: point }.grown(clear - self.reach)) {
                let other = self.grid.index(other) as u32;
                let left = clear - (self.point(other) - point).norm();
                let seen = self.seen.get_mut(other);
                if left > self.reach && left > seen.clear { seen.clear = left }
            }
        }
        clear
    }

    /// What the world adds to each metre at a cell.
    pub fn cost(&mut self, node: u32, world: &dyn Occupancy<D, T>) -> T {
        let known = self.seen.get(node).cost;
        if known >= T::zero() { return known }
        let cost = world.cost(&self.point(node)).max(T::zero());
        self.seen.get_mut(node).cost = cost;
        cost
    }

    /// The moves that can be made from a free cell, one bit for each.
    pub fn open(&mut self, node: u32, world: &dyn Occupancy<D, T>) -> u32 {
        let cell = self.grid.cell(node as usize);
        let clear = self.clear(node, world);
        if clear == T::zero() { return 0 }
        let mut inside = 0;
        for (i, m) in self.moves.iter().enumerate() {
            let stays = (0..D).all(|k| ((cell[k] as i64 + m.by[k]) as u64) < self.grid.size[k] as u64);
            inside |= u32::from(stays) << i;
        }
        if clear > self.reach { return inside }
        let room: [T; 26] = core::array::from_fn(|i| {
            if inside >> i & 1 == 1 { self.clear(self.after(node, i), world) } else { T::zero() }
        });
        let free = room.iter().enumerate().fold(0u32, |free, (i, room)| free | u32::from(*room > T::zero()) << i);
        let mut open = 0;
        for (i, room) in room.into_iter().enumerate().take(self.moves.len()) {
            let wanted = self.moves[i].sides | 1 << i;
            if free & wanted == wanted {
                // Two circles with nothing in them that meet cover the line between their centres.
                let free = clear + room > self.moves[i].length || {
                    // Always asked from the same end. A line that only just fits may be free one
                    // way and not the other, and D* Lite relies on moves that go both ways.
                    let to = self.after(node, i);
                    self.asked += 1;
                    world.is_segment_free(&self.point(node.min(to)), &self.point(node.max(to)))
                };
                open |= u32::from(free) << i;
            }
        }
        open
    }

    /// Whether nothing is in the way. What is known about the cells is used first, and the world
    /// is only asked about what is left of the line where they no longer say.
    pub fn sees(&mut self, from: &Point<T, D>, to: &Point<T, D>, world: &dyn Occupancy<D, T>) -> bool {
        let long = (to - from).norm();
        let (mut at, mut along) = (*from, T::zero());
        while let Some(cell) = self.grid.cell_at(&at) {
            let node = self.grid.index(cell) as u32;
            let room = self.clear(node, world) - (at - self.grid.center(cell)).norm();
            if room < self.grid.cell * T::lit(0.1) { break }
            along += room;
            if along >= long { return true }
            at = from.lerp(to, along / long);
        }
        self.asked += 1;
        world.is_segment_free(&at, to)
    }

    /// The centres around a place that it can see, with the way to each.
    pub fn around(&mut self, place: &Point<T, D>, world: &dyn Occupancy<D, T>) -> Vec<(u32, T)> {
        let mut found = vec![];
        for corner in 0..1usize << D {
            let near = Vector::<T, D>::from_fn(|i, _| self.grid.cell * T::lit((corner >> i & 1) as f64 - 0.5));
            let Some(cell) = self.grid.cell_at(&(place + near)) else { continue };
            let node = self.grid.index(cell) as u32;
            let center = self.grid.center(cell);
            if self.clear(node, world) > T::zero() && self.sees(place, &center, world) {
                found.push((node, self.way(place, &center, world)));
            }
        }
        found
    }

    /// Where a path may end: the centres around the goal, with the way from each, and every free
    /// centre that is near enough, with nothing left to go.
    pub fn goals(&mut self, request: &Request<D, T>, world: &dyn Occupancy<D, T>) -> Result<Vec<(u32, T)>, Why> {
        let free = request.bounds.contains(&request.goal) && world.is_free(&request.goal);
        self.asked += 1;
        let mut goals = if free { self.around(&request.goal, world) } else { vec![] };
        if request.tolerance > T::zero() {
            let across = (request.tolerance / self.grid.cell).ceil().to_f64() as i64;
            let wide = 2 * across + 1;
            for n in 0..wide.pow(D as u32) {
                let by = Vector::<T, D>::from_fn(|i, _| T::lit((n / wide.pow(i as u32) % wide - across) as f64) * self.grid.cell);
                let Some(cell) = self.grid.cell_at(&(request.goal + by)) else { continue };
                let node = self.grid.index(cell) as u32;
                let near = (self.point(node) - request.goal).norm() <= request.tolerance;
                if near && self.clear(node, world) > T::zero() {
                    goals.retain(|(other, _)| *other != node);
                    goals.push((node, T::zero()));
                }
            }
        }
        match goals.is_empty() {
            false => Ok(goals),
            true if free => Err(Why::NoPath),
            true => Err(Why::GoalBlocked),
        }
    }

    /// The straight way, for a robot that is almost there already.
    pub fn direct(&mut self, request: &Request<D, T>, world: &dyn Occupancy<D, T>) -> Option<T> {
        let way = (request.goal - request.start).norm();
        let near = way <= self.reach && request.bounds.contains(&request.goal);
        (near && self.sees(&request.start, &request.goal, world)).then(|| self.way(&request.start, &request.goal, world))
    }

    /// What a straight way costs: its length, plus what the world adds in each cell it crosses.
    pub fn way(&mut self, from: &Point<T, D>, to: &Point<T, D>, world: &dyn Occupancy<D, T>) -> T {
        let grid = self.grid;
        let mut sum = T::zero();
        let mut last: Option<(u32, T)> = None;
        for (cell, entered) in grid.cells_along(from, to) {
            if let Some((node, since)) = last { sum += self.cost(node, world) * (entered - since) }
            last = cell.map(|cell| (grid.index(cell) as u32, entered));
        }
        if let Some((node, since)) = last { sum += self.cost(node, world) * (T::one() - since) }
        (to - from).norm() * (T::one() + sum)
    }

    /// Forgets what the world said about a cell.
    pub fn forget(&mut self, node: u32) { *self.seen.get_mut(node) = self.seen.blank }

    /// The shortest way there could be between two places with these moves, if nothing were in
    /// the way. The first and the last piece may lie at any angle, and are a little shorter than
    /// moves would be.
    pub fn at_least(&self, from: &Point<T, D>, to: &Point<T, D>, tolerance: T) -> T {
        // How much longer a way by moves can be than a straight one: 1.0824 in 2D, 1.1281 in 3D.
        let longer = T::lit(if D == 2 { 1.0824 } else { 1.1282 });
        (by_moves(&(to - from)) - self.reach * (longer - T::one()) - tolerance * longer).max(T::zero())
    }
}

/// The length of a way along the axes and the diagonals.
pub(super) fn by_moves<const D: usize, T: Float>(along: &Vector<T, D>) -> T {
    let mut sides: [T; D] = core::array::from_fn(|i| along[i].abs());
    sides.sort_by(|a, b| b.partial_cmp(a).unwrap_or(Ordering::Equal));
    // The longest side in moves of length 1, of which the next one turns some into √2, and so on.
    let step = |i: usize| T::lit((i + 1) as f64).sqrt() - T::lit(i as f64).sqrt();
    sides.iter().enumerate().fold(T::zero(), |sum, (i, side)| sum + *side * step(i))
}

/// One number for each cell, kept only where a search has been.
pub(super) struct Pages<N> {
    pages: Vec<Option<Box<[N]>>>,
    pub blank: N,
}

const PAGE: usize = 1024;

impl<N: Copy> Pages<N> {
    pub fn new(len: usize, blank: N) -> Self { Self { pages: (0..len.div_ceil(PAGE)).map(|_| None).collect(), blank } }
    pub fn get(&self, node: u32) -> N {
        self.pages[node as usize / PAGE].as_ref().map_or(self.blank, |page| page[node as usize % PAGE])
    }
    pub fn get_mut(&mut self, node: u32) -> &mut N {
        let page = self.pages[node as usize / PAGE].get_or_insert_with(|| vec![self.blank; PAGE].into());
        &mut page[node as usize % PAGE]
    }
}

pub(super) fn no<const D: usize, T: Float>(why: Why, stats: SearchStats) -> NoPlan<D, T> { NoPlan { why, toward: None, stats } }
