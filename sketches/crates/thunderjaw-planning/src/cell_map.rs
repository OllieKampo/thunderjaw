use thunderjaw_core::{Bounds, Float, Grid, Occupancy, Point};

/// A map of square cells, each free or blocked: drawn by a person, or read from an array.
/// Everything outside it is blocked. The map that a lidar fills in comes with `mapping`.
#[derive(Clone, Debug, PartialEq)]
pub struct CellMap<const D: usize, T: Float = f64> {
    grid: Grid<D, T>,
    blocked: Vec<bool>, // x runs fastest
}

impl<const D: usize, T: Float> CellMap<D, T> {
    /// Asks about the centre of every cell.
    pub fn new(grid: Grid<D, T>, blocked: impl FnMut(Point<T, D>) -> bool) -> Self {
        let blocked = (0..grid.len()).map(|i| grid.center(grid.cell(i))).map(blocked).collect();
        Self { grid, blocked }
    }

    pub fn grid(&self) -> &Grid<D, T> { &self.grid }
    pub fn is_blocked(&self, cell: [usize; D]) -> bool { self.blocked[self.grid.index(cell)] }

    /// Draws or rubs out every cell whose centre is in a box, and gives back the box that
    /// changed, for a planner that keeps its search.
    pub fn fill(&mut self, area: &Bounds<D, T>, blocked: bool) -> Bounds<D, T> {
        for cell in self.grid.cells_in(area) { self.blocked[self.grid.index(cell)] = blocked }
        area.grown(self.grid.cell)
    }
}

impl<const D: usize, T: Float> Occupancy<D, T> for CellMap<D, T> {
    fn is_free(&self, point: &Point<T, D>) -> bool {
        self.grid.cell_at(point).is_some_and(|cell| !self.is_blocked(cell))
    }

    fn is_segment_free(&self, from: &Point<T, D>, to: &Point<T, D>) -> bool {
        self.grid.cells_along(from, to).all(|(cell, _)| cell.is_some_and(|cell| !self.is_blocked(cell)))
    }

    /// To the nearest side of a blocked cell, or of the map. It looks in a small box first and
    /// then in larger ones, so it is quick near a wall.
    fn clearance(&self, point: &Point<T, D>) -> Option<T> {
        let Bounds { low, high } = self.grid.bounds();
        let edge = (0..D).map(|i| (point[i] - low[i]).min(high[i] - point[i])).fold(T::INFINITY, |a, b| a.min(b)).max(T::zero());
        let half = self.grid.cell * T::lit(0.5);
        let mut reach = self.grid.cell * T::lit(2.0);
        loop {
            let near = Bounds { low: *point, high: *point }.grown(reach + half);
            let blocked = self.grid.cells_in(&near).filter(|cell| self.is_blocked(*cell));
            let far = blocked.map(|cell| (self.grid.center(cell) - point).map(|along| (along.abs() - half).max(T::zero())).norm());
            let clear = far.fold(edge, |least, far| least.min(far));
            if clear <= reach { return Some(clear) }
            reach *= T::lit(2.0);
        }
    }

    fn first_hit(&self, from: &Point<T, D>, to: &Point<T, D>) -> Option<Point<T, D>> {
        let hit = self.grid.cells_along(from, to).find(|(cell, _)| cell.is_none_or(|cell| self.is_blocked(cell)));
        hit.map(|(_, along)| from.lerp(to, along))
    }
}
