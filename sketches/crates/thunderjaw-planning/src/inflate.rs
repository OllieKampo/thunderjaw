use thunderjaw_core::{CellState, Float, Occupancy, Point};

/// The world as a round robot meets it: every obstacle is larger by the robot's radius, so the
/// robot itself can be planned as a point. It wraps anything that knows about free space.
///
/// Nothing is worked out ahead. A world that can sweep a circle answers at once, so an inflated
/// world costs about as much as the bare one.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Inflated<W, T: Float = f64> {
    pub world: W,
    pub radius: T, // m
    /// Room that the robot likes to have beyond its radius, and gives up where a way is narrower.
    pub margin: T,
    /// What a metre costs more where there is no such room at all. It fades out over the margin.
    pub price: T,
}

impl<W, T: Float> Inflated<W, T> {
    pub fn new(world: W, radius: T) -> Self { Self { world, radius, margin: T::zero(), price: T::zero() } }
    /// Keeps ways off the walls where there is room, without closing the narrow ones.
    pub fn shy(self, margin: T, price: T) -> Self { Self { margin, price, ..self } }
}

impl<W: Occupancy<D, T>, const D: usize, T: Float> Occupancy<D, T> for Inflated<W, T> {
    fn is_free(&self, point: &Point<T, D>) -> bool { self.world.is_sweep_free(point, point, self.radius) }

    fn is_segment_free(&self, from: &Point<T, D>, to: &Point<T, D>) -> bool { self.world.is_sweep_free(from, to, self.radius) }

    fn state(&self, point: &Point<T, D>) -> CellState {
        match self.world.state(point) {
            CellState::Free if !self.is_free(point) => CellState::Occupied,
            state => state,
        }
    }

    fn clearance(&self, point: &Point<T, D>) -> Option<T> {
        self.world.clearance(point).map(|clear| (clear - self.radius).max(T::zero()))
    }

    fn is_sweep_free(&self, from: &Point<T, D>, to: &Point<T, D>, radius: T) -> bool {
        self.world.is_sweep_free(from, to, self.radius + radius)
    }

    fn cost(&self, point: &Point<T, D>) -> T {
        let bare = self.world.cost(point);
        if self.margin <= T::zero() { return bare }
        let room = self.clearance(point).unwrap_or(self.margin);
        bare + self.price * (T::one() - room / self.margin).max(T::zero())
    }
}
