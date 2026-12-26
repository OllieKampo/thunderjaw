use std::fmt;
use thunderjaw_core::{Bounds, Float, Occupancy, Path, Point, Vector3};

/// Where to go from and to. Every planner takes the same.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Request<const D: usize, T: Float = f64> {
    pub start: Point<T, D>,
    pub goal: Point<T, D>,
    /// No path leaves this box. Without it a search for a goal that is walled in would never end.
    pub bounds: Bounds<D, T>,
    /// How near the goal is near enough, in metres. With zero a path ends exactly on it.
    pub tolerance: T,
}

/// How long a search may take.
#[derive(Clone, Copy)]
pub struct Budget<'a> {
    /// How many nodes may be opened, or samples drawn. This limit gives the same answer on every machine.
    pub nodes: u64,
    /// Asked every now and then while the search runs. It ends when the answer is `true`.
    pub stop: &'a dyn Fn() -> bool,
}

/// What a search came to: a way to the goal, or why there is none.
pub type Outcome<const D: usize, T> = Result<Plan<D, T>, NoPlan<D, T>>;

#[derive(Clone, Debug, PartialEq)]
pub struct Plan<const D: usize, T: Float = f64> {
    /// The start, every place where the way turns, and the goal.
    pub points: Vec<Point<T, D>>,
    pub length: T, // m
    /// The length, plus what the world's `cost` added to it. This is what was kept small.
    pub cost: T,
    /// The request's. No later change to the path may leave it either.
    pub bounds: Bounds<D, T>,
    /// Why the search ended before it was done, if it did. The path is then the best so far.
    pub early: Option<Why>,
    pub stats: SearchStats,
}

#[derive(Clone, Debug, PartialEq)]
pub struct NoPlan<const D: usize, T: Float = f64> {
    pub why: Why,
    /// The way to the place nearest to the goal that was found, if the search began at the start.
    pub toward: Option<Plan<D, T>>,
    pub stats: SearchStats,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Why {
    /// Everywhere that can be reached was searched.
    NoPath,
    /// Something stands on it, or it is outside the bounds.
    StartBlocked,
    GoalBlocked,
    /// The budget's nodes are used up, or the samples that the planner may draw.
    Budget,
    /// The budget's `stop` said so.
    Stopped,
    /// The cell size is not above zero, or the bounds hold too many cells of that size.
    CellSize,
}

/// What a search took. There is no time in it, so the same search gives the same numbers anywhere.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SearchStats {
    /// Nodes taken up and looked around from, or samples drawn.
    pub opened: u64,
    /// Questions put to the world, about points and segments together.
    pub asked: u64,
}

/// One node that was opened, and the one it was reached from. Drawn one after another they show
/// how a search went.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Step<const D: usize, T: Float = f64> {
    pub at: Point<T, D>,
    pub from: Point<T, D>,
}

/// Anything that finds a way. It holds its settings and nothing else, so one planner can answer
/// many requests at once.
pub trait Planner<const D: usize, T: Float = f64> {
    /// What this planner keeps from one search to the next, for a robot that plans again and
    /// again while it drives. A planner that keeps nothing gives `Again`.
    fn route(&self) -> Box<dyn Route<D, T> + Send>;

    fn plan(&self, request: &Request<D, T>, world: &dyn Occupancy<D, T>, budget: &Budget<'_>) -> Outcome<D, T> {
        self.plan_watched(request, world, budget, &mut |_| ())
    }

    /// The same, with a look at every node as it is opened.
    fn plan_watched(
        &self, request: &Request<D, T>, world: &dyn Occupancy<D, T>, budget: &Budget<'_>, watch: &mut dyn FnMut(Step<D, T>),
    ) -> Outcome<D, T>;
}

/// The way to a goal, kept up to date while the robot drives and its map changes.
pub trait Route<const D: usize, T: Float = f64> {
    /// The way on from the request's start, which is where the robot is now. `changed` are boxes
    /// that hold every place where the world is not what it was at the last call. A new goal
    /// starts a new search.
    fn replan(
        &mut self, request: &Request<D, T>, changed: &[Bounds<D, T>], world: &dyn Occupancy<D, T>, budget: &Budget<'_>,
    ) -> Outcome<D, T> {
        self.replan_watched(request, changed, world, budget, &mut |_| ())
    }

    fn replan_watched(
        &mut self, request: &Request<D, T>, changed: &[Bounds<D, T>], world: &dyn Occupancy<D, T>, budget: &Budget<'_>,
        watch: &mut dyn FnMut(Step<D, T>),
    ) -> Outcome<D, T>;
}

/// A route for planners that keep nothing: it plans again from the beginning each time.
#[derive(Clone, Copy, Debug)]
pub struct Again<P>(pub P);

impl<P: Planner<D, T>, const D: usize, T: Float> Route<D, T> for Again<P> {
    fn replan_watched(
        &mut self, request: &Request<D, T>, _: &[Bounds<D, T>], world: &dyn Occupancy<D, T>, budget: &Budget<'_>,
        watch: &mut dyn FnMut(Step<D, T>),
    ) -> Outcome<D, T> {
        self.0.plan_watched(request, world, budget, watch)
    }
}

impl<const D: usize, T: Float> Request<D, T> {
    pub fn new(start: [T; D], goal: [T; D], bounds: Bounds<D, T>) -> Self {
        Self { start: start.into(), goal: goal.into(), bounds, tolerance: T::zero() }
    }
}

/// No limit at all.
impl Default for Budget<'_> {
    fn default() -> Self { Self { nodes: u64::MAX, stop: &|| false } }
}
impl Budget<'_> {
    pub fn nodes(nodes: u64) -> Self { Self { nodes, ..Self::default() } }

    /// Whether to end before another node is opened. `stop` is only asked now and then.
    pub(crate) fn over(&self, opened: u64) -> Option<Why> {
        if opened >= self.nodes {
            Some(Why::Budget)
        } else if opened.is_multiple_of(64) && (self.stop)() {
            Some(Why::Stopped)
        } else {
            None
        }
    }
}

/// A `stop` that says so once this much time has passed. Not for browsers, which have a clock of
/// their own.
#[cfg(not(target_family = "wasm"))]
pub fn after(limit: thunderjaw_core::Duration) -> impl Fn() -> bool {
    let end = std::time::Instant::now() + std::time::Duration::from_secs_f64(limit.as_secs());
    move || std::time::Instant::now() >= end
}

impl<const D: usize, T: Float> Plan<D, T> {
    pub(crate) fn new(bounds: &Bounds<D, T>, points: Vec<Point<T, D>>, cost: T, stats: SearchStats) -> Self {
        let points = only_turns(points);
        let length = points.windows(2).fold(T::zero(), |sum, two| sum + (two[1] - two[0]).norm());
        Self { points, length, cost, bounds: *bounds, early: None, stats }
    }

    /// For a path tracker: a pose at every turn, facing the next one. In 2D it lies on the floor.
    pub fn path(&self) -> Path<T> { path(&self.points) }
}

/// What a straight way costs: its length, plus what the world adds along it, looked up at least
/// every `detail` metres.
pub(crate) fn way<const D: usize, T: Float>(from: &Point<T, D>, to: &Point<T, D>, detail: T, world: &dyn Occupancy<D, T>) -> T {
    let long = (to - from).norm();
    let places = (long / detail).ceil().to_f64().clamp(1.0, 1e4);
    let added = (0..places as u32).fold(T::zero(), |sum, i| sum + world.cost(&from.lerp(to, T::lit((f64::from(i) + 0.5) / places))));
    long * (T::one() + added / T::lit(places))
}

/// A path in 2D lies on the floor.
pub(crate) fn path<const D: usize, T: Float>(points: &[Point<T, D>]) -> Path<T> {
    let place = |p: &Point<T, D>| Vector3::from_fn(|i, _| if i < D { p[i] } else { T::zero() });
    Path::through(&points.iter().map(place).collect::<Vec<_>>())
}

/// Leaves out the points that lie on the straight line between their neighbours.
fn only_turns<const D: usize, T: Float>(points: Vec<Point<T, D>>) -> Vec<Point<T, D>> {
    let mut kept: Vec<Point<T, D>> = vec![];
    for point in points {
        if let [.., first, middle] = kept[..] {
            let (before, after) = (middle - first, point - middle);
            // Cauchy and Schwarz: equal only when both point the same way.
            let straight = before.dot(&after) >= before.norm() * after.norm() * (T::one() - T::default_epsilon() * T::lit(64.0));
            if straight { kept.pop(); }
        }
        if kept.last() != Some(&point) { kept.push(point) }
    }
    kept
}

impl fmt::Display for Why {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::NoPath => "there is no way to the goal",
            Self::StartBlocked => "the start is blocked",
            Self::GoalBlocked => "the goal is blocked",
            Self::Budget => "the budget was spent before a way was found",
            Self::Stopped => "the search was stopped",
            Self::CellSize => "the bounds cannot be cut into cells of this size",
        })
    }
}
impl<const D: usize, T: Float> fmt::Display for NoPlan<D, T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result { write!(f, "{}, after {} nodes", self.why, self.stats.opened) }
}
impl<const D: usize, T: Float> std::error::Error for NoPlan<D, T> {}
