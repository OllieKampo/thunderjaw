use crate::map::OccupancyMap;
use std::ops::Deref;
use thunderjaw_core::{CellState, Float, Occupancy, Point, cells_between};

/// A map that takes every cell nobody has seen to be free, for planning a way into the unknown. It
/// borrows the map, or holds an `Arc` of it for a search on another thread.
#[derive(Clone, Copy, Debug)]
pub struct Hopeful<M>(pub M);

impl<const D: usize, T: Float> OccupancyMap<D, T> {
    pub fn hopeful(&self) -> Hopeful<&Self> { Hopeful(self) }

    fn is_open(&self, cell: [i32; D], hopeful: bool) -> bool {
        match self.state_at(cell) { CellState::Free => true, CellState::Occupied => false, CellState::Unknown => hopeful }
    }

    /// How far along a segment something is in the way, from 0 to 1.
    fn stops(&self, from: &Point<T, D>, to: &Point<T, D>, hopeful: bool) -> Option<T> {
        let cell = self.settings().cell;
        let mut here = ([i32::MIN; D], None);
        cells_between(from / cell, to / cell).find(|(cell, _)| {
            let cell = cell.map(|at| at as i32);
            let place = Self::block_of(cell);
            if place != here.0 { here = (place, self.find(place)) }
            let state = here.1.map_or(CellState::Unknown, |block| self.weights.state(self.cells[block * Self::BLOCK + Self::inside(cell)]));
            state == CellState::Occupied || state == CellState::Unknown && !hopeful
        }).map(|(_, along)| along)
    }

    /// To the nearest side of a cell that is in the way. It looks in a small box first and then in
    /// larger ones, so it is quick near a wall.
    fn room(&self, point: &Point<T, D>, hopeful: bool) -> T {
        let at = point / self.settings().cell;
        let zero = T::zero();
        let apart = |low: i32, high: i32, i: usize| (T::lit(f64::from(low)) - at[i]).max(at[i] - T::lit(f64::from(high))).max(zero);
        // Beyond this there is nothing that anybody has seen.
        let all = self.blocks.iter().map(|block| {
            (0..D).map(|i| {
                let low = T::lit(f64::from(block.place[i] * Self::SIDE)) - at[i];
                let far = low.abs().max((low + T::lit(f64::from(Self::SIDE))).abs());
                far * far
            }).fold(zero, |sum, far| sum + far)
        });
        let mut reach = T::lit(4.0);
        let mut end = None;
        loop {
            let low: [i32; D] = std::array::from_fn(|i| (at[i] - reach).floor().to_f64() as i32);
            let high: [i32; D] = std::array::from_fn(|i| (at[i] + reach).floor().to_f64() as i32);
            let mut least = T::INFINITY;
            each(Self::block_of(low), Self::block_of(high), |place| {
                let corner = place.map(|at| at * Self::SIDE);
                let far = (0..D).map(|i| apart(corner[i], corner[i] + Self::SIDE, i)).fold(zero, |sum, far| sum + far * far);
                if far >= least { return }
                let Some(block) = self.find(place) else {
                    if !hopeful { least = far }
                    return;
                };
                let cells = &self.cells[block * Self::BLOCK..][..Self::BLOCK];
                let from = std::array::from_fn(|i| corner[i].max(low[i]));
                let to = std::array::from_fn(|i| (corner[i] + Self::SIDE - 1).min(high[i]));
                each(from, to, |cell| {
                    let state = self.weights.state(cells[Self::inside(cell)]);
                    if state == CellState::Free || state == CellState::Unknown && hopeful { return }
                    let far = (0..D).map(|i| apart(cell[i], cell[i] + 1, i)).fold(zero, |sum, far| sum + far * far);
                    least = least.min(far);
                });
            });
            if least <= reach * reach { return least.sqrt() * self.settings().cell }
            if reach * reach > *end.get_or_insert_with(|| all.clone().fold(zero, |far, block| far.max(block))) { return T::INFINITY }
            reach *= T::lit(2.0);
        }
    }
}

/// Every cell of a box, with x running fastest.
fn each<const D: usize>(low: [i32; D], high: [i32; D], mut visit: impl FnMut([i32; D])) {
    if (0..D).any(|i| low[i] > high[i]) { return }
    let mut cell = low;
    loop {
        visit(cell);
        let Some(i) = (0..D).find(|&i| cell[i] < high[i]) else { return };
        cell[i] += 1;
        cell[..i].copy_from_slice(&low[..i]);
    }
}

macro_rules! answers {
    ([$($extra:tt)*] $type:ty, $hopeful:literal, |$self:ident| $map:expr) => {
        impl<const D: usize, T: Float, $($extra)*> Occupancy<D, T> for $type {
            fn is_free(&$self, point: &Point<T, D>) -> bool { $map.is_open($map.cell_at(point), $hopeful) }
            fn is_segment_free(&$self, from: &Point<T, D>, to: &Point<T, D>) -> bool { $map.stops(from, to, $hopeful).is_none() }
            fn state(&$self, point: &Point<T, D>) -> CellState { $map.state_at($map.cell_at(point)) }
            fn clearance(&$self, point: &Point<T, D>) -> Option<T> { Some($map.room(point, $hopeful)) }
            fn first_hit(&$self, from: &Point<T, D>, to: &Point<T, D>) -> Option<Point<T, D>> {
                $map.stops(from, to, $hopeful).map(|along| from.lerp(to, along))
            }
        }
    };
}
answers!([] OccupancyMap<D, T>, false, |self| self);
answers!([M: Deref<Target = OccupancyMap<D, T>>] Hopeful<M>, true, |self| self.0);
