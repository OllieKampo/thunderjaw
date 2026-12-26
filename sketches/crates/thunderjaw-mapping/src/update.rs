use crate::map::OccupancyMap;
use crate::{Error, OccupancyGrid, Result};
use thunderjaw_core::{Bounds, CellState, Float, Grid, LaserScan, Point, Point3, PointCloud, Transform3, cells_between};

/// How many cells before its end a beam stops clearing. A beam that comes to a wall at a flat angle
/// goes along it through the last cells, and those are not free.
const SHORT: f64 = 2.0;

impl<T: Float> OccupancyGrid<T> {
    /// Takes in a scan from a sensor that stands level at this place. A beam that came back from
    /// nowhere clears its way.
    pub fn add_scan(&mut self, scan: &LaserScan<T>, map_to_sensor: &Transform3<T>) -> Result<Vec<Bounds<2, T>>> {
        let (mut hits, mut open) = (vec![], vec![]);
        let far = scan.max_range.min(self.settings().reach);
        for (beam, &range) in scan.ranges.iter().enumerate() {
            let (sin, cos) = scan.angle(beam).sin_cos();
            let end = |range: T| map_to_sensor.to_parent(Point3::new(cos * range, sin * range, T::zero())).xy();
            if range.is_finite() { hits.push(end(range)) } else if range > T::zero() && far.is_finite() { open.push(end(far)) }
        }
        self.add(map_to_sensor.to_parent(Point3::origin()).xy(), &hits, &open)
    }
}

impl<const D: usize, T: Float> OccupancyMap<D, T> {
    /// Takes in a cloud whose frame stands at this place, seen from the cloud's `seen_from`. In
    /// the plane, the points are taken as if they were all at one height.
    pub fn add_cloud(&mut self, cloud: &PointCloud<T>, map_to_cloud: &Transform3<T>) -> Result<Vec<Bounds<D, T>>> {
        cloud.validate()?;
        let place = |point: &Point3<T>| {
            let point = map_to_cloud.to_parent(*point);
            Point::from(std::array::from_fn(|i| point[i]))
        };
        let hits: Vec<_> = cloud.points.iter().map(place).collect();
        self.add(place(&cloud.seen_from), &hits, &[])
    }

    /// Takes in beams that all start in one place: those that ended at something, and those that
    /// went on beyond the given points. It gives back boxes that hold every cell whose state has
    /// changed, for a planner that keeps its search and for a distance field.
    ///
    /// A cell changes once at most, and an end counts for more than any number of beams that went
    /// through. Otherwise the many beams that brush along a wall would rub it out.
    pub fn add(&mut self, from: Point<T, D>, hits: &[Point<T, D>], open: &[Point<T, D>]) -> Result<Vec<Bounds<D, T>>> {
        let (cell, reach) = (self.settings().cell, self.settings().reach);
        let fits = |point: &Point<T, D>| point.iter().all(|&at| (at / cell).abs() < T::lit(1e9));
        if !fits(&from) { return Err(Error::Pose) }
        if let Some(index) = hits.iter().chain(open).position(|point| !fits(point)) { return Err(Error::Point(index)) }

        let mut brush = Brush { map: self, block: usize::MAX, place: [i32::MIN; D], touched: vec![] };
        let mut ends: Vec<Point<T, D>> = Vec::with_capacity(hits.len() + open.len());
        for end in hits {
            // One beam is enough for each cell that beams end in.
            if (end - from).norm() > reach { ends.push(*end) }
            else if brush.dab(brush.map.cell_at(end), brush.map.weights.hit) { ends.push(*end) }
        }
        let count = ends.len();
        ends.extend(open);
        let start = from / cell;
        let short = cell * T::lit(SHORT);
        for (i, end) in ends.into_iter().enumerate() {
            let along = end - from;
            let long = along.norm();
            let end = if long > reach { from + along * (reach / long) } else if i < count { from + along * ((long - short).max(T::zero()) / long) } else { end };
            for (cell, _) in cells_between(start, end / cell) { brush.dab(cell.map(|at| at as i32), brush.map.weights.miss); }
        }
        let touched = brush.touched;
        Ok(self.settle(touched))
    }

    /// Writes down what is known from elsewhere, such as a floor plan, a cell of the grid at a
    /// time. The grid has to be one of this map's.
    pub fn draw(&mut self, grid: &Grid<D, T>, mut state: impl FnMut([usize; D]) -> CellState) -> Vec<Bounds<D, T>> {
        let mut brush = Brush { map: self, block: usize::MAX, place: [i32::MIN; D], touched: vec![] };
        for index in 0..grid.len() {
            let cell = grid.cell(index);
            let sure = brush.map.weights.sure(state(cell));
            brush.paint(brush.map.cell_at(&grid.center(cell)), |_, _| sure);
        }
        let touched = brush.touched;
        self.settle(touched)
    }

    /// Makes ready for the next scan.
    fn settle(&mut self, touched: Vec<usize>) -> Vec<Bounds<D, T>> {
        let bits = Self::BLOCK / 64;
        let mut boxes = vec![];
        for number in touched {
            self.done[number * bits..][..bits].fill(0);
            self.blocks[number].touched = false;
            let changed = self.blocks[number].changed.take();
            boxes.extend(changed.map(|[low, high]| Bounds { low: self.corner(low), high: self.corner(high.map(|at| at + 1)) }));
        }
        boxes
    }
}

/// Goes over the cells of a map, and remembers the block it is in, because the next cell is
/// nearly always in the same one.
struct Brush<'a, const D: usize, T: Float> {
    map: &'a mut OccupancyMap<D, T>,
    block: usize,
    place: [i32; D],
    touched: Vec<usize>,
}

impl<const D: usize, T: Float> Brush<'_, D, T> {
    /// Adds to what is known about a cell, once in each scan.
    fn dab(&mut self, cell: [i32; D], weight: i16) -> bool {
        self.paint(cell, |weights, before| weights.add(before, weight))
    }

    fn paint(&mut self, cell: [i32; D], new: impl FnOnce(&crate::settings::Weights, i16) -> i16) -> bool {
        let place = OccupancyMap::<D, T>::block_of(cell);
        if place != self.place {
            (self.place, self.block) = (place, self.map.find_or_add(place));
            if !std::mem::replace(&mut self.map.blocks[self.block].touched, true) { self.touched.push(self.block) }
        }
        let index = self.block * OccupancyMap::<D, T>::BLOCK + OccupancyMap::<D, T>::inside(cell);
        let (word, bit) = (index / 64, 1 << (index % 64));
        if self.map.done[word] & bit != 0 { return false }
        self.map.done[word] |= bit;
        let before = self.map.cells[index];
        let after = new(&self.map.weights, before);
        self.map.cells[index] = after;
        if self.map.weights.state(before) != self.map.weights.state(after) {
            let [low, high] = self.map.blocks[self.block].changed.get_or_insert([cell; 2]);
            for i in 0..D { (low[i], high[i]) = (low[i].min(cell[i]), high[i].max(cell[i])) }
        }
        true
    }
}
