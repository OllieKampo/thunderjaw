use crate::{Result, error::check};
use thunderjaw_core::{CellState, Float};

/// How large the cells of a map are, and how much it believes a beam. All but two are chances.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct MapSettings<T: Float = f64> {
    pub cell: T, // m, the side of a cell
    /// That a cell is occupied if a beam ends in it.
    pub hit: T,
    /// That it is occupied although a beam went through it.
    pub miss: T,
    /// No cell is ever thought less likely to be occupied than this, or more likely than `most`.
    /// So a map that has been sure for hours still follows a door that closes.
    pub least: T,
    pub most: T,
    /// Below this a cell is free.
    pub free: T,
    /// Above this it is occupied. In between nobody knows.
    pub occupied: T,
    /// m. A longer beam clears its way up to here, and marks nothing.
    pub reach: T,
}

impl<T: Float> Default for MapSettings<T> {
    fn default() -> Self {
        let l = T::lit;
        Self { cell: l(0.05), hit: l(0.7), miss: l(0.4), least: l(0.12), most: l(0.97), free: l(0.45), occupied: l(0.65), reach: l(30.0) }
    }
}

/// The same chances as a map adds them up: in thousandths of log odds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Weights {
    pub hit: i16,
    pub miss: i16,
    least: i16,
    most: i16,
    free: i16,
    occupied: i16,
}

pub(crate) const ONE: f64 = 1000.0;

impl<T: Float> MapSettings<T> {
    pub(crate) fn weights(&self) -> Result<Weights> {
        check(self.cell > T::zero() && self.cell.is_finite(), "a cell has a side longer than zero")?;
        check(self.reach > T::zero(), "beams reach further than zero")?;
        let half = T::lit(0.5);
        check(self.hit > half && self.hit < T::one(), "`hit` lies between 0.5 and 1")?;
        check(self.miss > T::zero() && self.miss < half, "`miss` lies between 0 and 0.5")?;
        check(self.least > T::zero() && self.least < self.free && self.free <= half, "0 < least < free <= 0.5")?;
        check(half <= self.occupied && self.occupied < self.most && self.most < T::one(), "0.5 <= occupied < most < 1")?;
        // The chances leave room for a few hundred beams in 16 bits.
        let weight = |chance: T| ((chance / (T::one() - chance)).ln().to_f64() * ONE).clamp(-15_000.0, 15_000.0);
        let near = |chance: T| (weight(chance) + 0.5).floor() as i16;
        Ok(Weights {
            hit: near(self.hit).max(1), miss: near(self.miss).min(-1),
            least: near(self.least), most: near(self.most), free: near(self.free), occupied: near(self.occupied),
        })
    }
}

impl Weights {
    pub fn add(&self, to: i16, weight: i16) -> i16 { (to + weight).clamp(self.least, self.most) }

    pub fn state(&self, cell: i16) -> CellState {
        if cell == 0 { CellState::Unknown }
        else if cell <= self.free { CellState::Free }
        else if cell >= self.occupied { CellState::Occupied }
        else { CellState::Unknown }
    }

    pub fn sure(&self, state: CellState) -> i16 {
        match state { CellState::Free => self.least, CellState::Occupied => self.most, CellState::Unknown => 0 }
    }
}
