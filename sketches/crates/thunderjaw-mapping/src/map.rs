use crate::settings::{ONE, Weights};
use crate::{MapSettings, Result};
use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};
use thunderjaw_core::{Bounds, CellState, Float, Grid, Point};

/// What a robot believes about the space around it, a square cell at a time. It begins with
/// nothing and grows wherever a beam goes: space is cut into blocks of cells, and only blocks
/// that have been seen take memory.
///
/// A cell nobody has seen is not free. `hopeful` gives a view that takes it to be.
#[derive(Clone, Debug)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", try_from = "crate::saved::Saved<T>", into = "crate::saved::Saved<T>"))]
pub struct OccupancyMap<const D: usize, T: Float = f64> {
    settings: MapSettings<T>,
    pub(crate) weights: Weights,
    numbers: HashMap<[i32; D], u32, BuildHasherDefault<Mix>>, // of the blocks, by their place
    pub(crate) blocks: Vec<Block<D>>,
    /// Thousandths of log odds, block after block. Zero is a cell that nobody has seen.
    pub(crate) cells: Vec<i16>,
    /// The cells that this scan has already changed, one bit for each.
    pub(crate) done: Vec<u64>,
}

/// In the plane: what a laser scanner sees while it is level.
pub type OccupancyGrid<T = f64> = OccupancyMap<2, T>;
/// In space.
pub type VoxelMap<T = f64> = OccupancyMap<3, T>;

#[derive(Clone, Debug)]
pub(crate) struct Block<const D: usize> {
    pub place: [i32; D],
    pub touched: bool,
    /// The cells whose state this scan has changed lie in this box.
    pub changed: Option<[[i32; D]; 2]>,
}

impl<const D: usize, T: Float> OccupancyMap<D, T> {
    /// A block is 32 by 32 cells in the plane, and 8 by 8 by 8 in space.
    pub(crate) const SHIFT: i32 = if D == 2 { 5 } else { 3 };
    pub(crate) const SIDE: i32 = 1 << Self::SHIFT;
    pub(crate) const BLOCK: usize = 1 << (Self::SHIFT as usize * D);

    /// A map in which nothing is known.
    pub fn new(settings: MapSettings<T>) -> Result<Self> {
        let weights = settings.weights()?;
        Ok(Self { settings, weights, numbers: HashMap::default(), blocks: vec![], cells: vec![], done: vec![] })
    }

    pub fn settings(&self) -> &MapSettings<T> { &self.settings }

    /// How likely it is that something stands here. A half where nobody has looked.
    pub fn chance(&self, point: &Point<T, D>) -> T {
        let odds = T::lit(f64::from(self.at(self.cell_at(point))) / ONE);
        T::one() / (T::one() + (-odds).exp())
    }

    /// The cells of all blocks that have been seen.
    pub fn grid(&self) -> Grid<D, T> {
        let mut low = [i32::MAX; D];
        let mut high = [i32::MIN; D];
        for block in &self.blocks {
            for i in 0..D { (low[i], high[i]) = (low[i].min(block.place[i]), high[i].max(block.place[i] + 1)) }
        }
        if self.blocks.is_empty() { (low, high) = ([0; D], [0; D]) }
        self.lattice(low.map(|at| at * Self::SIDE), high.map(|at| at * Self::SIDE))
    }

    /// The map's own cells that cover a box, whether seen or not. A distance field needs them.
    pub fn grid_over(&self, area: &Bounds<D, T>) -> Grid<D, T> {
        let hair = T::lit(1e-3);
        let cell = |at: T| at.to_f64() as i32;
        let low = std::array::from_fn(|i| cell((area.low[i] / self.settings.cell + hair).floor()));
        let high = std::array::from_fn(|i| cell((area.high[i] / self.settings.cell - hair).ceil()));
        self.lattice(low, high)
    }

    fn lattice(&self, low: [i32; D], high: [i32; D]) -> Grid<D, T> {
        Grid { low: self.corner(low), cell: self.settings.cell, size: std::array::from_fn(|i| (high[i] - low[i]).max(0) as usize) }
    }

    pub(crate) fn corner(&self, cell: [i32; D]) -> Point<T, D> { cell.map(|at| T::lit(f64::from(at)) * self.settings.cell).into() }

    pub(crate) fn cell_at(&self, point: &Point<T, D>) -> [i32; D] {
        std::array::from_fn(|i| (point[i] / self.settings.cell).floor().to_f64() as i32)
    }

    pub(crate) fn block_of(cell: [i32; D]) -> [i32; D] { cell.map(|at| at >> Self::SHIFT) }

    /// Which cell of its block it is.
    pub(crate) fn inside(cell: [i32; D]) -> usize {
        (0..D).rev().fold(0, |inside, i| inside << Self::SHIFT | (cell[i] & (Self::SIDE - 1)) as usize)
    }

    pub(crate) fn find(&self, place: [i32; D]) -> Option<usize> { self.numbers.get(&place).map(|&number| number as usize) }

    pub(crate) fn find_or_add(&mut self, place: [i32; D]) -> usize {
        let next = self.blocks.len() as u32;
        let number = *self.numbers.entry(place).or_insert(next);
        if number == next {
            self.blocks.push(Block { place, touched: false, changed: None });
            self.cells.resize(self.cells.len() + Self::BLOCK, 0);
            self.done.resize(self.done.len() + Self::BLOCK / 64, 0);
        }
        number as usize
    }

    pub(crate) fn at(&self, cell: [i32; D]) -> i16 {
        self.find(Self::block_of(cell)).map_or(0, |block| self.cells[block * Self::BLOCK + Self::inside(cell)])
    }

    pub(crate) fn state_at(&self, cell: [i32; D]) -> CellState { self.weights.state(self.at(cell)) }
}

impl<T: Float> VoxelMap<T> {
    /// What stands between two heights, seen from above, for a robot that drives under and over
    /// the rest. Of the cells above each other the one that is most likely to be occupied counts,
    /// and those that nobody has seen are left out.
    pub fn flatten(&self, low: T, high: T) -> OccupancyGrid<T> {
        let mut flat = OccupancyGrid { settings: self.settings, weights: self.weights, numbers: HashMap::default(), blocks: vec![], cells: vec![], done: vec![] };
        let half = T::lit(0.5);
        let within = |z: i32| { let middle = (T::lit(f64::from(z)) + half) * self.settings.cell; middle > low && middle < high };
        for (block, seen) in self.blocks.iter().zip(self.cells.chunks_exact(Self::BLOCK)) {
            let corner = block.place.map(|at| at * Self::SIDE);
            for (index, &here) in seen.iter().enumerate().filter(|(_, here)| **here != 0) {
                let part = |i: i32| (index >> (Self::SHIFT * i)) as i32 & (Self::SIDE - 1);
                if !within(corner[2] + part(2)) { continue }
                let cell = [corner[0] + part(0), corner[1] + part(1)];
                let under = flat.find_or_add(OccupancyGrid::<T>::block_of(cell)) * OccupancyGrid::<T>::BLOCK + OccupancyGrid::<T>::inside(cell);
                flat.cells[under] = if flat.cells[under] == 0 { here } else { flat.cells[under].max(here) };
            }
        }
        flat
    }
}

/// Mixes the place of a block into a number. The standard one takes longer than the look-up, and
/// differs from run to run.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Mix(u64);

impl Hasher for Mix {
    fn write(&mut self, bytes: &[u8]) {
        for part in bytes.chunks(4) {
            let number = part.iter().rev().fold(0, |number, byte| number << 8 | u64::from(*byte));
            self.0 = (self.0.rotate_left(5) ^ number).wrapping_mul(0x9e37_79b9_7f4a_7c15);
        }
    }
    fn write_usize(&mut self, _: usize) {} // how many numbers there are, which is always the same
    fn finish(&self) -> u64 { self.0 ^ self.0 >> 32 }
}
