use crate::{Picture, Result, error::check};
use thunderjaw_core::{CellState, Float, Occupancy, Point2, Transform2, Vector2};
use thunderjaw_mapping::{DistanceField, OccupancyGrid};

/// A known map, made ready for finding a robot on it.
#[derive(Clone, Debug)]
pub struct Place<T: Float = f64> {
    field: DistanceField<2, T>, // from everything that is known to be in the way
    picture: Picture<T>,        // of the sides of walls that a lidar can see
    open: Vec<Point2<T>>,       // where a robot can be
}

impl<T: Float> Place<T> {
    /// The robot is a disc of this radius, in m, so it is never closer than that to a wall.
    pub fn new(map: &OccupancyGrid<T>, radius: T) -> Result<Self> {
        check(radius >= T::zero(), "a robot is no smaller than a point")?;
        let grid = map.grid();
        let field = DistanceField::new(&map.hopeful(), grid, radius.max(T::one()))?;
        let state = |cell: [usize; 2]| map.state(&grid.center(cell));
        let beside = |cell: [usize; 2]| [[1, 0], [-1, 0], [0, 1], [0, -1]].iter().any(|by: &[i32; 2]| {
            let at = grid.center(cell) + Vector2::new(T::lit(f64::from(by[0])), T::lit(f64::from(by[1]))) * grid.cell;
            map.state(&at) == CellState::Free
        });
        let cells = || (0..grid.len()).map(|index| grid.cell(index));
        let walls: Vec<_> = cells().filter(|&cell| state(cell) == CellState::Occupied && beside(cell)).map(|cell| grid.center(cell)).collect();
        let open = cells().filter(|&cell| state(cell) == CellState::Free && field.distances()[grid.index(cell)] >= radius).map(|cell| grid.center(cell));
        Ok(Self { open: open.collect(), picture: Picture::new(&walls, grid.cell * T::lit(2.0), grid.cell * T::lit(2.0))?, field })
    }

    pub fn field(&self) -> &DistanceField<2, T> { &self.field }
    pub fn picture(&self) -> &Picture<T> { &self.picture }
    /// The middles of all cells where the robot can be.
    pub fn open(&self) -> &[Point2<T>] { &self.open }

    /// How far a scan's points are off the walls, on the whole field or `None` beyond it.
    pub(crate) fn off(&self, pose: &Transform2<T>, point: Point2<T>) -> Option<T> {
        let grid = self.field.grid();
        grid.cell_at(&pose.to_parent(point)).map(|cell| self.field.distances()[grid.index(cell)])
    }

    /// Whether a beam would have had to pass through a wall to get where it did.
    pub(crate) fn through(&self, pose: &Transform2<T>, from: Point2<T>, point: Point2<T>) -> bool {
        let from = pose.to_parent(from);
        let way = pose.to_parent(point) - from;
        let long = way.norm();
        let short = long - self.field.grid().cell * T::lit(4.0);
        short > T::zero() && !self.field.is_segment_free(&from, &(from + way * (short / long)))
    }
}
