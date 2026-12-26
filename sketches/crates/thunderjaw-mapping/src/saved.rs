use crate::{Error, MapSettings, OccupancyMap, error::check};
use serde::{Deserialize, Serialize};
use thunderjaw_core::Float;

/// A map as it lies in a file. Whoever loads it can go on adding to it.
#[derive(Serialize, Deserialize)]
#[serde(bound = "", deny_unknown_fields)]
pub(crate) struct Saved<T: Float> {
    settings: MapSettings<T>,
    dimensions: usize,
    blocks: Vec<i32>, // the place of each, one number for every axis
    cells: Vec<i16>,
}

impl<const D: usize, T: Float> From<OccupancyMap<D, T>> for Saved<T> {
    fn from(map: OccupancyMap<D, T>) -> Self {
        Self { settings: *map.settings(), dimensions: D, blocks: map.blocks.iter().flat_map(|block| block.place).collect(), cells: map.cells }
    }
}

impl<const D: usize, T: Float> TryFrom<Saved<T>> for OccupancyMap<D, T> {
    type Error = Error;
    fn try_from(saved: Saved<T>) -> Result<Self, Error> {
        let mut map = Self::new(saved.settings)?;
        let (places, rest) = saved.blocks.as_chunks::<D>();
        check(saved.dimensions == D && rest.is_empty(), "the saved map has another number of dimensions")?;
        check(saved.cells.len() == places.len() * Self::BLOCK, "the saved map has lost some of its cells")?;
        for (number, place) in places.iter().enumerate() {
            check(place.iter().all(|&at| at.unsigned_abs() < 1 << (30 - Self::SHIFT)), "a block of the saved map lies too far off")?;
            check(map.find_or_add(*place) == number, "the saved map has two blocks in one place")?;
        }
        map.cells = saved.cells.into_iter().map(|cell| map.weights.add(cell, 0)).collect();
        Ok(map)
    }
}
