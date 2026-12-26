use crate::{Result, error::check};
use thunderjaw_core::{Bounds, Float, Grid, Occupancy, Point, Vector};

/// How far each cell is from the nearest one that is in the way, worked out ahead. It answers a
/// planner like the map it was made of, only quicker, and it says which way leads away from walls.
#[derive(Clone, Debug, PartialEq)]
pub struct DistanceField<const D: usize, T: Float = f64> {
    grid: Grid<D, T>,
    reach: T,
    far: Vec<T>,    // m, from the middle of a cell to the nearest side of one in the way
    near: Vec<u32>, // which one that is, or `NONE`
}

impl<const D: usize, T: Float> DistanceField<D, T> {
    /// Asks a world or a map about the middle of every cell. Beyond `reach`, in m, a distance is
    /// only known to be at least that, which is what makes a change stay a small job.
    pub fn new(world: &dyn Occupancy<D, T>, grid: Grid<D, T>, reach: T) -> Result<Self> {
        check(grid.cell > T::zero() && grid.cell.is_finite(), "a cell has a side longer than zero")?;
        check(reach > T::zero(), "a field reaches further than zero")?;
        check(grid.len() < NONE as usize, "a field has fewer than four thousand million cells")?;
        let mut field = Self { far: vec![T::INFINITY; grid.len()], near: vec![NONE; grid.len()], grid, reach };
        let all = [[0; D], field.grid.size];
        field.ask(world, all);
        field.work(all, all);
        Ok(field)
    }

    pub fn grid(&self) -> &Grid<D, T> { &self.grid }
    /// The distances of all cells, with x running fastest.
    pub fn distances(&self) -> &[T] { &self.far }

    /// The same as making it anew, if the world has changed in these boxes and nowhere else.
    pub fn update(&mut self, world: &dyn Occupancy<D, T>, changed: &[Bounds<D, T>]) {
        let reach = (self.reach / self.grid.cell).ceil().to_f64().min(1e9) as usize + 1;
        // Boxes whose surroundings overlap are taken together, if that is less work.
        let mut boxes: Vec<[[usize; D]; 2]> = vec![];
        for area in changed {
            let Some(mut area) = self.cells_of(area) else { continue };
            while let Some(other) = boxes.iter().position(|other| self.size(&self.grown(&join(&area, other), 2 * reach)) <= self.size(&self.grown(&area, 2 * reach)) + self.size(&self.grown(other, 2 * reach))) {
                area = join(&area, &boxes.swap_remove(other));
            }
            boxes.push(area);
        }
        for area in &boxes { self.ask(world, *area) }
        for area in &boxes { self.work(self.grown(area, reach), self.grown(area, 2 * reach)) }
    }

    /// Which cells of an area are in the way. They get a distance of zero, and the others are left
    /// with one that is not.
    fn ask(&mut self, world: &dyn Occupancy<D, T>, area: [[usize; D]; 2]) {
        let grid = self.grid;
        each(area, |cell| self.far[grid.index(cell)] = if world.is_free(&grid.center(cell)) { T::INFINITY } else { T::zero() });
    }

    /// Works out the distances in `to` from what is in the way in `from`, which holds it. One axis
    /// after the other, as Felzenszwalb and Huttenlocher (2012) do it, but in whole numbers: twice
    /// a distance, in cells, is one, as long as it runs along an axis.
    fn work(&mut self, to: [[usize; D]; 2], from: [[usize; D]; 2]) {
        let size: [usize; D] = std::array::from_fn(|i| from[1][i] - from[0][i]);
        let part = Grid { low: Point::origin(), cell: T::one(), size };
        let mut row = vec![];
        each(from, |cell| {
            let index = self.grid.index(cell);
            row.push(if self.far[index] == T::zero() { (0, index as u32) } else { (FAR, NONE) });
        });
        let mut stride = 1;
        let mut line = Line::default();
        for length in size {
            for start in (0..row.len()).filter(|start| start / stride % length == 0) { line.pass(&mut row, start, stride, length) }
            stride *= length;
        }
        let most = (self.reach / self.grid.cell * T::lit(2.0)).to_f64().powi(2);
        let half = self.grid.cell * T::lit(0.5);
        each(to, |cell| {
            let (square, near) = row[part.index(std::array::from_fn(|i| cell[i] - from[0][i]))];
            let within = near != NONE && (square as f64) < most;
            let index = self.grid.index(cell);
            self.far[index] = if within { T::lit(square as f64).sqrt() * half } else { self.reach };
            self.near[index] = if within { near } else { NONE };
        });
    }

    fn cells_of(&self, area: &Bounds<D, T>) -> Option<[[usize; D]; 2]> {
        let mut cells = [[0; D]; 2];
        for i in 0..D {
            let place = |at: T| ((at - self.grid.low[i]) / self.grid.cell).to_f64();
            let count = self.grid.size[i] as f64;
            cells[0][i] = (place(area.low[i]) + 1e-3).floor().clamp(0.0, count) as usize;
            cells[1][i] = (place(area.high[i]) - 1e-3).ceil().clamp(0.0, count) as usize;
            if cells[0][i] >= cells[1][i] { return None }
        }
        Some(cells)
    }

    fn grown(&self, area: &[[usize; D]; 2], by: usize) -> [[usize; D]; 2] {
        [area[0].map(|low| low.saturating_sub(by)), std::array::from_fn(|i| (area[1][i] + by).min(self.grid.size[i]))]
    }

    fn size(&self, area: &[[usize; D]; 2]) -> usize { (0..D).map(|i| area[1][i] - area[0][i]).product() }

    /// The distance at a place, evenly blended between the middles of the cells around it, and which
    /// way it grows, in m for each m. For matching scans and pushing paths off walls. Nothing
    /// outside the grid.
    pub fn slope(&self, point: &Point<T, D>) -> Option<(T, Vector<T, D>)> {
        let at = (point - self.grid.low) / self.grid.cell - Vector::repeat(T::lit(0.5));
        if !(0..D).all(|i| at[i] >= -T::lit(0.5) && at[i].to_f64() < self.grid.size[i] as f64 - 0.5) { return None }
        let low: [usize; D] = std::array::from_fn(|i| (at[i].to_f64().max(0.0) as usize).min(self.grid.size[i].saturating_sub(2)));
        let part = Vector::<T, D>::from_fn(|i, _| at[i] - T::lit(low[i] as f64));
        let (mut value, mut slope) = (T::zero(), Vector::zeros());
        for corner in 0..1usize << D {
            let up = |i: usize| corner >> i & 1;
            let cell = std::array::from_fn(|i| (low[i] + up(i)).min(self.grid.size[i] - 1));
            let far = self.far[self.grid.index(cell)];
            let share = |i: usize| if up(i) == 1 { part[i] } else { T::one() - part[i] };
            value += far * (0..D).map(share).fold(T::one(), |all, share| all * share);
            for i in 0..D {
                let others = (0..D).filter(|k| *k != i).map(share).fold(T::one(), |all, share| all * share);
                slope[i] += if up(i) == 1 { far } else { -far } * others;
            }
        }
        Some((value, slope / self.grid.cell))
    }
}

fn join<const D: usize>(a: &[[usize; D]; 2], b: &[[usize; D]; 2]) -> [[usize; D]; 2] {
    [std::array::from_fn(|i| a[0][i].min(b[0][i])), std::array::from_fn(|i| a[1][i].max(b[1][i]))]
}

/// Every cell of an area, with x running fastest.
fn each<const D: usize>([low, high]: [[usize; D]; 2], mut visit: impl FnMut([usize; D])) {
    if (0..D).any(|i| low[i] >= high[i]) { return }
    let mut cell = low;
    loop {
        visit(cell);
        let Some(i) = (0..D).find(|&i| cell[i] + 1 < high[i]) else { return };
        cell[i] += 1;
        cell[..i].copy_from_slice(&low[..i]);
    }
}

const NONE: u32 = u32::MAX;
const FAR: i64 = 1 << 40; // farther than anything, and small enough to add to

/// The square of twice a distance, and which cell it leads to.
type Way = (i64, u32);

/// One row of cells. The square of twice the distance is the lowest of many parabolas.
#[derive(Default)]
struct Line {
    sides: Vec<Way>,         // what is known so far at the sides between two cells
    lowest: Vec<(i64, i64)>, // which side's parabola is the lowest, and from where on
}

impl Line {
    /// Cell `k` has its middle at 2k + 1 and its sides at 2k and 2k + 2. The nearest place of a cell
    /// that is in the way is on its near side, or straight beside it.
    fn pass(&mut self, cells: &mut [Way], start: usize, stride: usize, length: usize) {
        let at = |k: usize| start + k * stride;
        let nearer = |a: Way, b: Way| if b.0 < a.0 { b } else { a };
        self.sides.clear();
        self.sides.push(cells[at(0)]);
        self.sides.extend((1..length).map(|k| nearer(cells[at(k - 1)], cells[at(k)])));
        self.sides.push(cells[at(length - 1)]);
        self.lowest.clear();
        for (side, &(height, _)) in self.sides.iter().enumerate() {
            if height >= FAR { continue }
            let here = 2 * side as i64;
            let mut since = i64::MIN;
            while let Some(&(other, from)) = self.lowest.last() {
                // From here on this side's parabola is the lower one of the two.
                let there = 2 * other;
                since = (here * here - there * there + height - self.sides[other as usize].0).div_euclid(2 * (here - there)) + 1;
                if since > from { break }
                self.lowest.pop();
                since = i64::MIN;
            }
            self.lowest.push((side as i64, since));
        }
        if self.lowest.is_empty() { return }
        let mut lowest = 0;
        for k in 0..length {
            let middle = 2 * k as i64 + 1;
            while self.lowest.get(lowest + 1).is_some_and(|&(_, from)| from <= middle) { lowest += 1 }
            let side = self.lowest[lowest].0;
            let (height, near) = self.sides[side as usize];
            cells[at(k)] = nearer(cells[at(k)], ((middle - 2 * side).pow(2) + height, near));
        }
    }
}

impl<const D: usize, T: Float> Occupancy<D, T> for DistanceField<D, T> {
    fn is_free(&self, point: &Point<T, D>) -> bool {
        self.grid.cell_at(point).is_some_and(|cell| self.far[self.grid.index(cell)] > T::zero())
    }

    fn is_segment_free(&self, from: &Point<T, D>, to: &Point<T, D>) -> bool {
        self.grid.cells_along(from, to).all(|(cell, _)| cell.is_some_and(|cell| self.far[self.grid.index(cell)] > T::zero()))
    }

    /// To the nearest of the cells that the cells around this place are nearest to. That is the
    /// nearest of all but in very few places, and there it is a fifth of a cell too far at most.
    /// Outside the grid everything is in the way.
    fn clearance(&self, point: &Point<T, D>) -> Option<T> {
        let Some(here) = self.grid.cell_at(point) else { return Some(T::zero()) };
        let Bounds { low, high } = self.grid.bounds();
        let edge = (0..D).map(|i| (point[i] - low[i]).min(high[i] - point[i])).fold(T::INFINITY, |a, b| a.min(b));
        let known = (self.reach - (self.grid.center(here) - point).norm()).min(edge).max(T::zero());
        let half = self.grid.cell * T::lit(0.5);
        let (mut least, mut last) = (known * known, NONE);
        each([here.map(|at| at.saturating_sub(1)), std::array::from_fn(|i| (here[i] + 2).min(self.grid.size[i]))], |cell| {
            let near = self.near[self.grid.index(cell)];
            if near == NONE || near == last { return }
            last = near;
            let middle = self.grid.center(self.grid.cell(near as usize));
            let far = (0..D).map(|i| ((middle[i] - point[i]).abs() - half).max(T::zero())).fold(T::zero(), |sum, far| sum + far * far);
            least = least.min(far);
        });
        Some(least.sqrt())
    }

    fn first_hit(&self, from: &Point<T, D>, to: &Point<T, D>) -> Option<Point<T, D>> {
        let hit = self.grid.cells_along(from, to).find(|(cell, _)| cell.is_none_or(|cell| self.far[self.grid.index(cell)] == T::zero()));
        hit.map(|(_, along)| from.lerp(to, along))
    }
}
