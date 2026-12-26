use crate::{Float, Point, Vector};

/// A box with its sides along the axes.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = ""))]
pub struct Bounds<const D: usize, T: Float = f64> {
    pub low: Point<T, D>,
    pub high: Point<T, D>,
}

impl<const D: usize, T: Float> Bounds<D, T> {
    pub fn new(low: [T; D], high: [T; D]) -> Self { Self { low: low.into(), high: high.into() } }

    /// Every corner's edge belongs to it. A point that is not a number is nowhere.
    pub fn contains(&self, point: &Point<T, D>) -> bool {
        (0..D).all(|i| point[i] >= self.low[i] && point[i] <= self.high[i])
    }

    /// How far outside it a point is, and zero inside.
    pub fn distance(&self, point: &Point<T, D>) -> T {
        Vector::<T, D>::from_fn(|i, _| (self.low[i] - point[i]).max(point[i] - self.high[i]).max(T::zero())).norm()
    }

    /// False only if a segment certainly passes the box by.
    pub fn may_meet(&self, from: &Point<T, D>, to: &Point<T, D>) -> bool {
        (0..D).all(|i| from[i].min(to[i]) <= self.high[i] && from[i].max(to[i]) >= self.low[i])
    }

    /// The same box with every side moved out.
    pub fn grown(&self, by: T) -> Self {
        let by = Vector::repeat(by);
        Self { low: self.low - by, high: self.high + by }
    }
}

/// How space is cut into square cells. It holds no data, so every map and every grid planner can
/// share it. Cells are numbered with x running fastest.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Grid<const D: usize, T: Float = f64> {
    pub low: Point<T, D>, // the outer corner of the first cell
    pub cell: T,          // m, the side of a cell
    pub size: [usize; D],
}

impl<const D: usize, T: Float> Grid<D, T> {
    /// Enough cells to cover a box, or nothing if there is no such number of them.
    pub fn over(bounds: &Bounds<D, T>, cell: T) -> Option<Self> {
        // A little less than exact, so that 10 m in cells of 0.1 m are 100 and not 101.
        let count = |i: usize| ((bounds.high[i] - bounds.low[i]) / cell - T::lit(1e-3)).ceil().to_f64();
        let fits = cell > T::zero() && (0..D).all(|i| (1.0..4e9).contains(&count(i)));
        let size: [usize; D] = core::array::from_fn(|i| if fits { count(i) as usize } else { 0 });
        size.iter().try_fold(1usize, |all, count| all.checked_mul(*count))?;
        fits.then_some(Self { low: bounds.low, cell, size })
    }

    pub fn len(&self) -> usize { self.size.iter().product() }
    pub fn is_empty(&self) -> bool { self.len() == 0 }

    pub fn bounds(&self) -> Bounds<D, T> {
        let span = Vector::from_fn(|i, _| T::lit(self.size[i] as f64) * self.cell);
        Bounds { low: self.low, high: self.low + span }
    }

    pub fn center(&self, cell: [usize; D]) -> Point<T, D> {
        self.low + Vector::from_fn(|i, _| (T::lit(cell[i] as f64) + T::lit(0.5)) * self.cell)
    }

    pub fn cell_at(&self, point: &Point<T, D>) -> Option<[usize; D]> {
        let mut cell = [0; D];
        for i in 0..D {
            let at = ((point[i] - self.low[i]) / self.cell).to_f64();
            if !(at >= 0.0 && at < self.size[i] as f64) { return None }
            cell[i] = at as usize;
        }
        Some(cell)
    }

    pub fn index(&self, cell: [usize; D]) -> usize { (0..D).rev().fold(0, |index, i| index * self.size[i] + cell[i]) }

    pub fn cell(&self, mut index: usize) -> [usize; D] {
        self.size.map(|count| {
            let at = index % count;
            index /= count;
            at
        })
    }

    /// The cells whose centres are in a box.
    pub fn cells_in(&self, area: &Bounds<D, T>) -> impl Iterator<Item = [usize; D]> + use<D, T> {
        let place = |place: T, i: usize| (place - self.low[i]) / self.cell - T::lit(0.5);
        let low: [i64; D] = core::array::from_fn(|i| place(area.low[i], i).ceil().to_f64().max(0.0) as i64);
        let high: [i64; D] = core::array::from_fn(|i| place(area.high[i], i).floor().to_f64().min(self.size[i] as f64 - 1.0) as i64);
        let mut next = (0..D).all(|i| low[i] <= high[i]).then_some(low);
        core::iter::from_fn(move || {
            let cell = next?;
            next = (0..D).find(|i| cell[*i] < high[*i]).map(|i| core::array::from_fn(|k| if k < i { low[k] } else { cell[k] + i64::from(k == i) }));
            Some(cell.map(|c| c as usize))
        })
    }

    /// Every cell that a segment passes through, as `cells_between` gives them. Cells outside the
    /// grid come as `None`.
    pub fn cells_along(&self, from: &Point<T, D>, to: &Point<T, D>) -> impl Iterator<Item = (Option<[usize; D]>, T)> + use<D, T> {
        let place = |point: &Point<T, D>| Point::from((point - self.low) / self.cell);
        let size = self.size;
        cells_between(place(from), place(to)).map(move |(cell, entered)| {
            let fits = (0..D).all(|i| cell[i] >= 0 && (cell[i] as u64) < size[i] as u64);
            (fits.then(|| cell.map(|c| c as usize)), entered)
        })
    }
}

/// Every cell of side 1 that a segment passes through, in order, with how far along the segment it
/// is entered, from 0 to 1. The cells go on for ever, and cell 0 begins at the origin. A segment
/// that goes through a corner passes every cell that shares it. Amanatides and Woo (1987).
pub fn cells_between<const D: usize, T: Float>(from: Point<T, D>, to: Point<T, D>) -> CellsBetween<D, T> {
    let along = to - from;
    let at = core::array::from_fn(|i| from[i].floor().to_f64() as i64);
    let last = core::array::from_fn(|i| (from[i] + along[i]).floor().to_f64() as i64);
    let hair = Vector::from_fn(|i, _| (from[i].abs() + along[i].abs() + T::one()) * T::default_epsilon() * T::lit(8.0) / along[i].abs());
    let mut cells = CellsBetween { from: from.coords, along, hair, at, last, leaves: Vector::zeros(), entered: T::zero(), corner: 0, side: 0, done: false };
    for i in 0..D { cells.leaves[i] = cells.leaves(i) }
    cells
}

#[derive(Clone, Debug)]
pub struct CellsBetween<const D: usize, T: Float> {
    from: Vector<T, D>,
    along: Vector<T, D>,
    hair: Vector<T, D>, // how exactly the walls along each axis are known
    at: [i64; D],
    last: [i64; D],
    leaves: Vector<T, D>, // when the segment leaves its cell along each axis, or never
    entered: T,
    corner: u32, // the axes that were just crossed together, one bit for each
    side: u32,   // the cell beside that corner whose turn it is, by the axes it lags behind on
    done: bool,
}

impl<const D: usize, T: Float> CellsBetween<D, T> {
    fn leaves(&self, i: usize) -> T {
        if self.at[i] == self.last[i] { return T::INFINITY }
        let wall = if self.along[i] > T::zero() { self.at[i] + 1 } else { self.at[i] };
        (T::lit(wall as f64) - self.from[i]) / self.along[i]
    }

    fn onward(&self, i: usize) -> i64 { if self.along[i] > T::zero() { 1 } else { -1 } }
}

impl<const D: usize, T: Float> Iterator for CellsBetween<D, T> {
    type Item = ([i64; D], T);

    fn next(&mut self) -> Option<Self::Item> {
        // First what is left of a corner: the cells that lag behind on some of its axes.
        while self.side > 0 {
            let lags = self.side;
            self.side -= 1;
            if lags & !self.corner == 0 {
                let cell = core::array::from_fn(|i| self.at[i] - i64::from(lags >> i & 1) * self.onward(i));
                return Some((cell, self.entered));
            }
        }
        if self.done { return None }
        let here = (self.at, self.entered);
        let when = self.leaves.map(|when| if when == T::INFINITY { when } else { when.clamp(self.entered, T::one()) });
        let next = when.iter().fold(T::INFINITY, |soonest, when| soonest.min(*when));
        if next == T::INFINITY {
            self.done = true;
            return Some(here);
        }
        self.corner = 0;
        for i in 0..D {
            if when[i] < T::INFINITY && when[i] <= next + self.hair[i] {
                self.corner |= 1 << i;
                self.at[i] += self.onward(i);
                self.leaves[i] = self.leaves(i);
            }
        }
        self.side = self.corner.saturating_sub(1);
        self.entered = next;
        Some(here)
    }
}
