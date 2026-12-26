use crate::{Result, error::check};
use thunderjaw_core::{Bounds, Float, Grid, Point2, Transform2, angle_between};

/// Finds where a flat scan lies on a picture of walls, with hardly a first guess: it looks at every
/// pose in a window, a cell apart, and gives the best of them all. It leaves out only what it can
/// prove to be worse. Olson (2009); the way to search is that of Hess and others (2016).
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(bound = "", default, deny_unknown_fields))]
pub struct Search<T: Float = f64> {
    pub reach: T, // m, to each side of the guess
    pub turn: T,  // rad, to each side. Pi looks all the way round.
    /// m. Points closer to the last one than this are left out, so that a wall counts by its length
    /// and not by how near it is.
    pub spacing: T,
    /// The share of a perfect fit, from 0 to 1, below which nothing has been found.
    pub least: T,
    /// m, or half as many radians. Poses closer than this to each other are one place.
    pub apart: T,
}

impl<T: Float> Default for Search<T> {
    fn default() -> Self { Self { reach: T::lit(2.0), turn: T::lit(0.35), spacing: T::lit(0.1), least: T::lit(0.5), apart: T::one() } }
}

/// Where a scan lies on a picture.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Found<T: Float = f64> {
    /// Of the scan's own frame. As good as a cell is wide, so let ICP finish it.
    pub pose: Transform2<T>,
    /// The share of a perfect fit, from 0 to 1.
    pub score: T,
}

/// Walls as a scan would see them: brightest where a point was, and darker the further off.
#[derive(Clone, Debug)]
pub struct Picture<T: Float = f64> {
    grid: Grid<2, T>,
    /// The picture, and then the same with every cell as bright as the brightest of 2 by 2 cells
    /// that begin at it, of 4 by 4, and so on.
    levels: Vec<Vec<u8>>,
}

const FULL: f64 = 255.0;
const LEVELS: usize = 6; // the last sees 32 by 32 cells at once

impl<T: Float> Picture<T> {
    /// Of points, with cells of this size. A point still counts a little where it is off by twice
    /// the blur.
    pub fn new(points: &[Point2<T>], cell: T, blur: T) -> Result<Self> {
        check(cell > T::zero() && cell.is_finite(), "a cell has a side longer than zero")?;
        check(blur > T::zero() && blur.is_finite(), "the blur is wider than zero")?;
        // Room for the blur, and for windows that begin before the picture does.
        let edge = blur * T::lit(3.0) + cell * T::lit((1 << (LEVELS - 1)) as f64);
        let (mut low, mut high) = (Point2::from([T::INFINITY; 2]), Point2::from([-T::INFINITY; 2]));
        for point in points { for i in 0..2 { (low[i], high[i]) = (low[i].min(point[i]), high[i].max(point[i])) } }
        if points.is_empty() { (low, high) = (Point2::origin(), Point2::origin()) }
        let area = Bounds { low: low.map(|v| ((v - edge) / cell).floor() * cell), high: high.map(|v| v + blur * T::lit(3.0) + cell) };
        let size = [0, 1].map(|i| ((area.high[i] - area.low[i]) / cell).ceil().to_f64() as usize + 1);
        check(size[0].saturating_mul(size[1]) < 1 << 28, "a picture has fewer than 250 million cells")?;
        let grid = Grid { low: area.low, cell, size };
        let mut bright = vec![0; grid.len()];
        let around = (blur / cell * T::lit(3.0)).ceil().to_f64() as isize;
        let less = T::lit(-0.5) / (blur * blur);
        for point in points {
            let [x, y] = [0, 1].map(|i| ((point[i] - grid.low[i]) / cell).floor().to_f64() as isize);
            for y in y - around..=y + around { for x in x - around..=x + around {
                let at = [x as usize, y as usize];
                let here = &mut bright[grid.index(at)];
                let off = (grid.center(at) - point).norm_squared();
                *here = (*here).max(((off * less).exp().to_f64() * FULL + 0.5) as u8);
            } }
        }
        let mut levels = vec![bright];
        for level in 1..LEVELS {
            let (before, step) = (&levels[level - 1], 1 << (level - 1));
            let at = |x: usize, y: usize| if x < size[0] && y < size[1] { before[y * size[0] + x] } else { 0 };
            let next = (0..size[1]).flat_map(|y| (0..size[0]).map(move |x| (x, y)));
            let next = next.map(|(x, y)| at(x, y).max(at(x + step, y)).max(at(x, y + step)).max(at(x + step, y + step))).collect();
            levels.push(next);
        }
        Ok(Self { grid, levels })
    }

    pub fn grid(&self) -> &Grid<2, T> { &self.grid }
    /// How bright each cell is, up to 255, with x running fastest.
    pub fn cells(&self) -> &[u8] { &self.levels[0] }
}

/// A square of shifts, in cells, that begin at these two. The order is that of the fields, so
/// that every machine takes them in the same one.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct Box2 { most: u32, fine: usize, turn: u32, shift: [i32; 2] }

impl<T: Float> Search<T> {
    /// The best pose of the window. Nothing if none of them fits well enough.
    pub fn find(&self, points: &[Point2<T>], on: &Picture<T>, guess: &Transform2<T>) -> Result<Option<Found<T>>> {
        Ok(self.places(points, on, guess, T::one(), 1)?.pop())
    }

    /// The best pose, and then the best ones elsewhere, since many places look alike. None is
    /// worse than this share of the best.
    pub fn places(&self, points: &[Point2<T>], on: &Picture<T>, guess: &Transform2<T>, share: T, most: usize) -> Result<Vec<Found<T>>> {
        check(self.reach >= T::zero() && self.reach.is_finite(), "the window is not smaller than zero")?;
        check(self.turn >= T::zero() && self.turn <= T::pi(), "the turn lies between 0 and pi")?;
        check(self.apart > T::zero(), "places are some way apart")?;
        check(self.least > T::zero() && self.least <= T::one(), "the least share lies between 0 and 1")?;
        let mut taken: Vec<Point2<T>> = vec![];
        for &point in points { if taken.last().is_none_or(|last| (point - last).norm() >= self.spacing) { taken.push(point) } }
        let far = taken.iter().fold(T::zero(), |far, point| far.max(point.coords.norm()));
        if !(far > T::zero() && far.is_finite()) { return Ok(vec![]) }
        let cell = on.grid.cell;
        // A step moves the furthest point by a cell.
        let turns = (self.turn / (cell / far)).ceil().to_f64() as i32;
        let turn_of = |turn: u32| guess.angle + self.turn * T::lit(f64::from(turn as i32 - turns) / f64::from(turns.max(1)));
        let turned: Vec<Vec<[i32; 2]>> = (0..=2 * turns as u32).map(|turn| {
            let pose = Transform2 { angle: turn_of(turn), translation: guess.translation };
            taken.iter().map(|&point| { let at = pose.to_parent(point) - on.grid.low; [0, 1].map(|i| (at[i] / cell).floor().to_f64() as i32) }).collect()
        }).collect();
        let size = on.grid.size.map(|size| size as i32);
        let sum = |level: usize, turn: u32, shift: [i32; 2]| -> u32 {
            let picture = &on.levels[level];
            turned[turn as usize].iter().map(|at| {
                let (x, y) = (at[0] + shift[0], at[1] + shift[1]);
                if x >= 0 && y >= 0 && x < size[0] && y < size[1] { u32::from(picture[(y * size[0] + x) as usize]) } else { 0 }
            }).sum()
        };
        let window = (self.reach / cell).ceil().to_f64() as i32;
        let side = 1 << (LEVELS - 1);
        let mut boxes = vec![];
        for turn in 0..=2 * turns as u32 {
            for y in (-window..=window).step_by(side) { for x in (-window..=window).step_by(side) {
                boxes.push(Box2 { most: sum(LEVELS - 1, turn, [x, y]), fine: 0, turn, shift: [x, y] });
            } }
        }
        let full = FULL * taken.len() as f64;
        let pose_of = |b: &Box2| {
            let [x, y] = b.shift.map(|shift| T::lit(f64::from(shift)) * cell);
            Transform2::new(turn_of(b.turn), guess.translation.x + x, guess.translation.y + y)
        };
        // Whether some pose of a square is far enough from those that were found before.
        let elsewhere = |b: &Box2, found: &[Found<T>]| {
            let half = T::lit(f64::from((1 << (LEVELS - 1 - b.fine)) - 1) * 0.5) * cell;
            let pose = pose_of(b);
            found.iter().all(|other| {
                let off = [0, 1].map(|i| (pose.translation[i] + half - other.pose.translation[i]).abs() + half);
                off[0].hypot(off[1]).hypot(angle_between(other.pose.angle, pose.angle) * T::lit(2.0)) >= self.apart
            })
        };
        // The square that promises most comes first, so the first single pose to come is the best.
        let mut waiting = std::collections::BinaryHeap::from(boxes);
        let mut found: Vec<Found<T>> = vec![];
        while found.len() < most && let Some(here) = waiting.pop() {
            let least = found.first().map_or(self.least, |best| best.score * share);
            if f64::from(here.most) < least.to_f64() * full { break }
            if !elsewhere(&here, &found) { continue }
            let level = LEVELS - 1 - here.fine;
            if level == 0 {
                found.push(Found { pose: pose_of(&here), score: T::lit(f64::from(here.most) / full) });
                continue;
            }
            let half = 1 << (level - 1);
            for [x, y] in [[0, 0], [half, 0], [0, half], [half, half]] {
                let shift = [here.shift[0] + x, here.shift[1] + y];
                if shift[0] > window || shift[1] > window { continue }
                waiting.push(Box2 { most: sum(level - 1, here.turn, shift), fine: here.fine + 1, shift, ..here });
            }
        }
        Ok(found)
    }
}
