use crate::Navigator;
use thunderjaw_core::{Bounds, Float, Occupancy, Point, Vector, Vector3};
use thunderjaw_planning::{Budget, Inflated, Request, Route, Why};

/// A search that a trip needs, ready to run. It owns all it needs but the world, so it can go to
/// another thread while the robot drives on.
pub struct Search<const D: usize = 2, T: Float = f64> {
    pub(crate) route: Box<dyn Route<D, T> + Send>,
    /// The part of the present way that is kept. The new way begins where it ends.
    pub(crate) kept: Vec<Vector3<T>>,
    /// How the robot moves there.
    pub(crate) velocity: Vector3<T>, // m/s
    pub(crate) goal: Point<T, D>,
    pub(crate) within: T,
    pub(crate) changed: Vec<Bounds<D, T>>,
    /// The present way is still good, so a new one has to be better.
    pub(crate) only_better: bool,
}

/// What a search came back with, for `Navigator::take`.
pub struct Found<const D: usize = 2, T: Float = f64> {
    pub(crate) route: Box<dyn Route<D, T> + Send>,
    pub(crate) way: Result<Vec<Vector3<T>>, Why>,
    pub(crate) only_better: bool,
}

impl<const D: usize, T: Float> Search<D, T> {
    /// The slow part. The world must be the one that the changes led to.
    pub fn run(mut self, navigator: &Navigator<D, T>, world: &dyn Occupancy<D, T>) -> Found<D, T> {
        let roomy = Inflated::new(world, navigator.radius + navigator.room);
        let way = self.look(navigator, world, &roomy);
        Found { route: self.route, way, only_better: self.only_better }
    }

    fn look(&mut self, navigator: &Navigator<D, T>, world: &dyn Occupancy<D, T>, roomy: &Inflated<&dyn Occupancy<D, T>, T>) -> Result<Vec<Vector3<T>>, Why> {
        let mut start = flat(&self.kept[self.kept.len() - 1]);
        let speed = self.velocity.norm();
        let mut moving = None;
        if roomy.is_free(&start) {
            // It cannot turn at once, so the search begins where it could come to a stop.
            let ahead = |far: T| high(&start) + self.velocity * (far / speed);
            let mut far = speed * speed / (navigator.limits.slow_down * T::lit(2.0)) * T::lit(1.05);
            while far > T::lit(0.05) {
                let stop = flat(&ahead(far));
                if navigator.bounds.contains(&stop) && roomy.is_segment_free(&start, &stop) { (moving, start) = (Some(start), stop); break }
                far *= T::lit(0.8);
            }
        } else {
            // Too near to something, or its pose is a little wrong. First to where there is room.
            start = self.way_out(&start, navigator, world, roomy).ok_or(Why::StartBlocked)?;
            self.kept.push(high(&start));
        }
        // A goal with something beside it is reached as nearly as it can be.
        let tolerance = if roomy.is_free(&self.goal) { T::zero() } else { self.within * T::lit(0.5) };
        let request = Request { start, goal: self.goal, bounds: navigator.bounds, tolerance };
        // For a point among larger obstacles, more has changed than for the robot among the real ones.
        let changed: Vec<_> = self.changed.iter().map(|area| area.grown(roomy.radius)).collect();
        let mut plan = self.route.replan(&request, &changed, roomy, &Budget::nodes(navigator.nodes)).map_err(|no| no.why)?;
        if let Some(from) = moving { plan.points.insert(0, from) }
        let path = match &navigator.smooth {
            Some(smooth) => smooth.path_from(if moving.is_some() { speed } else { T::zero() }, &plan, &navigator.limits, roomy),
            None => plan.path(),
        };
        let mut way = std::mem::take(&mut self.kept);
        way.extend(path.poses.iter().map(|pose| pose.translation));
        Ok(way)
    }

    /// The nearest place with room, straight along an axis or between two.
    fn way_out(&self, start: &Point<T, D>, navigator: &Navigator<D, T>, world: &dyn Occupancy<D, T>, roomy: &Inflated<&dyn Occupancy<D, T>, T>) -> Option<Point<T, D>> {
        let step = navigator.room.max(navigator.radius * T::lit(0.1));
        (1..=10).find_map(|far| {
            let far = step * T::lit(f64::from(far));
            (0..3u32.pow(D as u32)).find_map(|way| {
                let by = Vector::<T, D>::from_fn(|i, _| T::lit(f64::from(way / 3u32.pow(i as u32) % 3) - 1.0));
                let place = start + by.try_normalize(T::zero())? * far;
                (navigator.bounds.contains(&place) && roomy.is_free(&place) && world.is_segment_free(&place, start)).then_some(place)
            })
        })
    }
}

/// A path is always 3D. In 2D it lies on the floor.
pub(crate) fn flat<const D: usize, T: Float>(place: &Vector3<T>) -> Point<T, D> { Vector::<T, D>::from_fn(|i, _| place[i]).into() }
pub(crate) fn high<const D: usize, T: Float>(place: &Point<T, D>) -> Vector3<T> { Vector3::from_fn(|i, _| if i < D { place[i] } else { T::zero() }) }
