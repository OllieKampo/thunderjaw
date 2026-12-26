use crate::{CellState, Float, Point2, RobotId, Time, Transform3, Vector3};
use alloc::{vec, vec::Vec};

/// What a robot tells the others that explore with it, a few times a second. All of it is in the
/// frame that the robots share. The newest one counts, so it does not matter if they come in
/// another order. Arrives in 0.11.0.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct Post<T: Float = f64> {
    pub robot: RobotId,
    pub time: Time,
    pub pose: Transform3<T>,
    pub velocity: Vector3<T>,
    pub radius: T,
    /// Its way for the next few metres, so that another one can get out of it.
    pub way: Vec<Point2<T>>,
    /// Where it is going to look. The others leave that place to it.
    pub claim: Option<Claim<T>>,
    /// The parts of its map that have changed since its last post. On a board that has taken in all
    /// of them, everything that it has seen, in the order of `Tile::at`.
    pub tiles: Vec<Tile>,
}

impl<T: Float> Post<T> {
    /// Takes in another post of the same robot. What the later one of the two says counts.
    pub fn merge(&mut self, other: Self) {
        let later = other.time >= self.time;
        for tile in &other.tiles {
            match self.tiles.binary_search_by_key(&tile.at, |tile| tile.at) {
                Ok(place) => if later { self.tiles[place].clone_from(tile) },
                Err(place) => self.tiles.insert(place, tile.clone()),
            }
        }
        if later { *self = Self { tiles: core::mem::take(&mut self.tiles), ..other } }
    }

    /// What the robot has seen in a square, if its tiles are in order.
    pub fn seen(&self, square: [i32; 2]) -> CellState {
        let place = self.tiles.binary_search_by_key(&Tile::of(square), |tile| tile.at);
        place.map_or(CellState::Unknown, |place| self.tiles[place].state(square))
    }
}

/// A place that a robot is on its way to.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct Claim<T: Float = f64> {
    pub place: Point2<T>,
    pub away: T, // m, still to drive
}

/// A piece of a map for others: 64 by 64 squares of 10 cm, each of them free, occupied or unknown.
/// That is coarse enough to send, and for maps that lie a few centimetres apart.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Tile {
    /// Which piece it is, counted from the origin.
    pub at: [i32; 2],
    known: Vec<u64>, // a word for each row, and a bit for each square
    occupied: Vec<u64>,
}

impl Tile {
    pub const SQUARE: f64 = 0.1; // m
    pub const SQUARES: i32 = 64;

    /// One of which nothing is known.
    pub fn new(at: [i32; 2]) -> Self { Self { at, known: vec![0; 64], occupied: vec![0; 64] } }

    /// The square that a point lies in, counted from the origin.
    pub fn square<T: Float>(point: &Point2<T>) -> [i32; 2] { [point.x, point.y].map(|v| (v / T::lit(Self::SQUARE)).floor().to_f64() as i32) }
    pub fn middle<T: Float>(square: [i32; 2]) -> Point2<T> { Point2::from(square.map(|v| T::lit((f64::from(v) + 0.5) * Self::SQUARE))) }
    /// The tile that a square belongs to.
    pub fn of(square: [i32; 2]) -> [i32; 2] { square.map(|v| v.div_euclid(Self::SQUARES)) }

    pub fn state(&self, square: [i32; 2]) -> CellState {
        let [x, y] = square.map(|v| v.rem_euclid(Self::SQUARES) as usize);
        let bit = |rows: &[u64]| rows.get(y).is_some_and(|row| row >> x & 1 == 1); // one from outside may be too short
        if bit(&self.occupied) { CellState::Occupied } else if bit(&self.known) { CellState::Free } else { CellState::Unknown }
    }

    /// Says whether that changed anything.
    pub fn set(&mut self, square: [i32; 2], state: CellState) -> bool {
        if self.state(square) == state { return false }
        let [x, y] = square.map(|v| v.rem_euclid(Self::SQUARES) as usize);
        for (rows, on) in [(&mut self.known, state != CellState::Unknown), (&mut self.occupied, state == CellState::Occupied)] {
            if let Some(row) = rows.get_mut(y) { *row = *row & !(1 << x) | u64::from(on) << x }
        }
        true
    }
}
