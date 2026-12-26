//! `thunderjaw.planning`. Two or three numbers in the start decide between 2D and 3D.
use crate::convert::{self, ArrayLike, Placed};
use crate::core::Path;
use crate::sim::{VelocityCommand, World, lock};
use crate::tracking::TrackedObject;
use numpy::ndarray::{Array2, Array3, ArrayD, IxDyn};
use numpy::{IntoPyArray, PyArray2, PyArray3, PyArrayDyn, PyReadonlyArrayDyn, prelude::*};
use pyo3::{exceptions::PyValueError, prelude::*, types::PyDict};
use std::cell::RefCell;
use std::sync::{Arc, Mutex};
use thunderjaw_core::{Bounds, Duration, Grid, Occupancy, Point};
use thunderjaw_planning as planning;
use thunderjaw_planning::{Budget, Planner, Request, Step, Why};

/// Shared until somebody draws in it, because a navigator looks at the map at every step.
#[derive(Clone)]
pub enum Cells { Two(Arc<planning::CellMap<2>>), Three(Arc<planning::CellMap<3>>) }

/// A map of square cells, from an array of bools: `[y, x]` or `[z, y, x]`.
#[pyclass(frozen, module = "thunderjaw.planning")]
struct CellMap(Mutex<Cells>);

#[pymethods]
impl CellMap {
    #[new]
    #[pyo3(signature = (blocked, cell=0.1, low=None))]
    fn new(blocked: PyReadonlyArrayDyn<'_, bool>, cell: f64, low: Option<ArrayLike<'_>>) -> PyResult<Self> {
        let blocked = blocked.as_array();
        let mut in_order = blocked.iter().copied(); // the last axis runs fastest, and is x
        let mut next = |_| in_order.next().unwrap();
        let cells = match *blocked.shape() {
            [y, x] => Cells::Two(Arc::new(planning::CellMap::new(Grid { low: corner(low)?, cell, size: [x, y] }, |p: Point<f64, 2>| next(p.x)))),
            [z, y, x] => Cells::Three(Arc::new(planning::CellMap::new(Grid { low: corner(low)?, cell, size: [x, y, z] }, |p: Point<f64, 3>| next(p.x)))),
            _ => return Err(PyValueError::new_err(format!("expected a 2D or 3D array, got shape {:?}", blocked.shape()))),
        };
        Ok(Self(Mutex::new(cells)))
    }

    /// Draws or rubs out a box, and gives it back a little larger, for `Route.replan`.
    #[pyo3(signature = (low, high, blocked=true))]
    fn fill<'py>(&self, py: Python<'py>, low: ArrayLike<'_>, high: ArrayLike<'_>, blocked: bool) -> PyResult<Bound<'py, PyArray2<f64>>> {
        Ok(match &mut *lock(&self.0) {
            Cells::Two(map) => corners(py, Arc::make_mut(map).fill(&Bounds { low: point(&low)?, high: point(&high)? }, blocked)),
            Cells::Three(map) => corners(py, Arc::make_mut(map).fill(&Bounds { low: point(&low)?, high: point(&high)? }, blocked)),
        })
    }

    /// A copy of the cells as they are now.
    #[getter]
    fn blocked<'py>(&self, py: Python<'py>) -> Bound<'py, PyArrayDyn<bool>> {
        fn all<const D: usize>(map: &planning::CellMap<D>) -> ArrayD<bool> {
            let grid = map.grid();
            let shape: Vec<_> = grid.size.iter().rev().copied().collect();
            ArrayD::from_shape_vec(IxDyn(&shape), (0..grid.len()).map(|i| map.is_blocked(grid.cell(i))).collect()).unwrap()
        }
        match &*lock(&self.0) { Cells::Two(map) => all(map), Cells::Three(map) => all(map) }.into_pyarray(py)
    }
}

/// A world with every obstacle larger by a robot's radius. It goes wherever a world goes.
#[pyclass(frozen, get_all, module = "thunderjaw.planning")]
struct Inflated { world: Py<PyAny>, radius: f64, margin: f64, price: f64 }

#[pymethods]
impl Inflated {
    #[new]
    #[pyo3(signature = (world, radius, margin=0.0, price=1.0))]
    fn new(world: Py<PyAny>, radius: f64, margin: f64, price: f64) -> Self { Self { world, radius, margin, price } }
}

/// The way that was found. It counts as true.
#[pyclass(frozen, module = "thunderjaw.planning")]
struct Plan { points: Array2<f64>, bounds: [Vec<f64>; 2], #[pyo3(get)] length: f64, #[pyo3(get)] cost: f64, #[pyo3(get)] early: Option<&'static str>, #[pyo3(get)] opened: u64, #[pyo3(get)] asked: u64, steps: Option<Array3<f64>> }

/// Why there is none. It counts as false.
#[pyclass(frozen, module = "thunderjaw.planning")]
struct NoPlan { #[pyo3(get)] why: &'static str, #[pyo3(get)] toward: Option<Py<Plan>>, #[pyo3(get)] opened: u64, #[pyo3(get)] asked: u64, steps: Option<Array3<f64>> }

#[pymethods]
impl Plan {
    /// One row for the start, for each turn and for the goal.
    #[getter]
    fn points<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray2<f64>> { self.points.clone().into_pyarray(py) }
    /// With `steps=True`: every node in the order it was opened, and where it was reached from.
    #[getter]
    fn steps<'py>(&self, py: Python<'py>) -> Option<Bound<'py, PyArray3<f64>>> { Some(self.steps.clone()?.into_pyarray(py)) }
    fn path(&self) -> PyResult<Path> { Ok(Path(if self.points.ncols() == 2 { self.back::<2>().path() } else { self.back::<3>().path() })) }
    fn __bool__(&self) -> bool { true }
    fn __repr__(&self) -> String { format!("Plan({} points, {:.2} m, {} nodes opened)", self.points.nrows(), self.length, self.opened) }
}

impl Plan {
    fn back<const D: usize>(&self) -> planning::Plan<D> {
        let points = self.points.rows().into_iter().map(|row| Point::from(std::array::from_fn(|k| row[k]))).collect();
        let bounds = Bounds { low: Point::from_slice(&self.bounds[0]), high: Point::from_slice(&self.bounds[1]) };
        planning::Plan { points, length: self.length, cost: self.cost, bounds, early: None, stats: Default::default() }
    }
}

#[pymethods]
impl NoPlan {
    #[getter]
    fn steps<'py>(&self, py: Python<'py>) -> Option<Bound<'py, PyArray3<f64>>> { Some(self.steps.clone()?.into_pyarray(py)) }
    fn __bool__(&self) -> bool { false }
    fn __repr__(&self) -> String { format!("NoPlan(why='{}', opened={})", self.why, self.opened) }
}

/// The settings of any planner here.
#[derive(Clone, Copy)]
pub enum Method { AStar(planning::AStar), Theta(planning::ThetaStar), DStar(planning::DStarLite), Rrt(planning::Rrt), Star(planning::RrtStar), Prm(planning::Prm) }

impl Method {
    fn as_planner<const D: usize>(&self) -> &dyn Planner<D> {
        match self { Self::AStar(p) => p, Self::Theta(p) => p, Self::DStar(p) => p, Self::Rrt(p) => p, Self::Star(p) => p, Self::Prm(p) => p }
    }
    pub fn boxed<const D: usize>(self) -> Box<dyn Planner<D> + Send + Sync> {
        match self { Self::AStar(p) => Box::new(p), Self::Theta(p) => Box::new(p), Self::DStar(p) => Box::new(p), Self::Rrt(p) => Box::new(p), Self::Star(p) => Box::new(p), Self::Prm(p) => Box::new(p) }
    }
}

impl<'a, 'py> FromPyObject<'a, 'py> for Method {
    type Error = PyErr;
    fn extract(given: Borrowed<'a, 'py, PyAny>) -> PyResult<Self> {
        if let Ok(p) = given.cast::<AStar>() { return Ok(Self::AStar(p.get().0)) }
        if let Ok(p) = given.cast::<ThetaStar>() { return Ok(Self::Theta(p.get().0)) }
        if let Ok(p) = given.cast::<DStarLite>() { return Ok(Self::DStar(p.get().0)) }
        if let Ok(p) = given.cast::<Rrt>() { return Ok(Self::Rrt(p.get().0)) }
        if let Ok(p) = given.cast::<RrtStar>() { return Ok(Self::Star(p.get().0)) }
        if let Ok(p) = given.cast::<Prm>() { return Ok(Self::Prm(p.get().0)) }
        Err(pyo3::exceptions::PyTypeError::new_err("the planner is one of thunderjaw.planning"))
    }
}

/// A planner's search, kept while a robot drives. The same call as `plan`, and what has changed.
#[pyclass(frozen, module = "thunderjaw.planning")]
struct Route { method: Method, kept: Mutex<Kept> }

enum Kept { Two(Box<dyn planning::Route<2> + Send>), Three(Box<dyn planning::Route<3> + Send>) }

#[pymethods]
impl Route {
    #[pyo3(signature = (world, start, goal, changed=vec![], **options))]
    fn replan(
        &self, py: Python<'_>, world: &Bound<'_, PyAny>, start: ArrayLike<'_>, goal: ArrayLike<'_>, changed: Vec<ArrayLike<'_>>,
        options: Option<&Bound<'_, PyDict>>,
    ) -> PyResult<Py<PyAny>> {
        let kept = &mut *lock(&self.kept);
        let (as_2d, as_3d) = (self.method.as_planner::<2>(), self.method.as_planner::<3>());
        match (start.len(), &mut *kept) {
            (2, Kept::Three(_)) => *kept = Kept::Two(as_2d.route()),
            (3, Kept::Two(_)) => *kept = Kept::Three(as_3d.route()),
            _ => (),
        }
        match kept {
            Kept::Two(route) => {
                let changed: Vec<_> = changed.iter().map(bounds).collect::<PyResult<_>>()?;
                answer(py, world, &start, &goal, options, |r, w, b, s| route.replan_watched(r, &changed, w, b, s))
            }
            Kept::Three(route) => {
                let changed: Vec<_> = changed.iter().map(bounds).collect::<PyResult<_>>()?;
                answer(py, world, &start, &goal, options, |r, w, b, s| route.replan_watched(r, &changed, w, b, s))
            }
        }
    }
}

/// What every planner class can do. A macro, because a Python class cannot be generic.
macro_rules! planner {
    ($name:ident, $kind:ident, ($($field:ident: $type:ty = $default:literal),+)) => {
        #[pyclass(frozen, module = "thunderjaw.planning")]
        struct $name(planning::$name);
        #[pymethods]
        impl $name {
            #[new]
            #[pyo3(signature = ($($field=$default),+))]
            fn new($($field: $type),+) -> Self { Self(planning::$name { $($field),+ }) }
            $(#[getter] fn $field(&self) -> $type { self.0.$field })+

            /// `bounds`, `tolerance`, `nodes`, `seconds`, `stop` and `steps` go by name.
            #[pyo3(signature = (world, start, goal, **options))]
            fn plan(
                &self, py: Python<'_>, world: &Bound<'_, PyAny>, start: ArrayLike<'_>, goal: ArrayLike<'_>,
                options: Option<&Bound<'_, PyDict>>,
            ) -> PyResult<Py<PyAny>> {
                match start.len() {
                    3 => answer::<3>(py, world, &start, &goal, options, |r, w, b, s| self.0.plan_watched(r, w, b, s)),
                    _ => answer::<2>(py, world, &start, &goal, options, |r, w, b, s| self.0.plan_watched(r, w, b, s)),
                }
            }

            fn route(&self) -> Route {
                let method = Method::$kind(self.0);
                Route { method, kept: Mutex::new(Kept::Two(method.as_planner::<2>().route())) }
            }
        }
    };
}
planner!(AStar, AStar, (cell: f64 = 0.1, weight: f64 = 1.0));
planner!(ThetaStar, Theta, (cell: f64 = 0.1, weight: f64 = 1.0));
planner!(DStarLite, DStar, (cell: f64 = 0.1));
planner!(Rrt, Rrt, (step: f64 = 1.0, toward_goal: f64 = 0.1, samples: u64 = 100_000, seed: u64 = 0));
planner!(RrtStar, Star, (step: f64 = 2.0, toward_start: f64 = 0.1, samples: u64 = 5000, seed: u64 = 0));
planner!(Prm, Prm, (samples: u32 = 2000, seed: u64 = 0));

/// The roads through one world, for any number of starts and goals.
#[pyclass(frozen, module = "thunderjaw.planning")]
struct Roadmap(Roads);
enum Roads { Two(planning::Roadmap<2>), Three(planning::Roadmap<3>) }

#[pymethods]
impl Roadmap {
    /// Built by a `Prm`. The bounds say whether it is in 2D or 3D.
    #[new]
    #[pyo3(signature = (prm, world, bounds))]
    fn new(py: Python<'_>, prm: &Prm, world: &Bound<'_, PyAny>, bounds: ArrayLike<'_>) -> PyResult<Self> {
        fn build<const D: usize>(py: Python<'_>, prm: planning::Prm, world: &Seen, area: &ArrayLike<'_>) -> PyResult<planning::Roadmap<D>>
        where Of: Dimension<D>, thunderjaw_sim::World: Occupancy<D> {
            let (area, world) = (self::bounds(area)?, world.occupancy::<D>()?);
            Ok(py.detach(|| prm.build(&area, &*world, &Budget::default(), &mut |_| ()).0))
        }
        let world = Seen::new(world)?;
        Ok(Self(if bounds.shape().last() == Some(&3) { Roads::Three(build(py, prm.0, &world, &bounds)?) } else { Roads::Two(build(py, prm.0, &world, &bounds)?) }))
    }

    #[pyo3(signature = (world, start, goal, **options))]
    fn plan(
        &self, py: Python<'_>, world: &Bound<'_, PyAny>, start: ArrayLike<'_>, goal: ArrayLike<'_>, options: Option<&Bound<'_, PyDict>>,
    ) -> PyResult<Py<PyAny>> {
        match &self.0 {
            Roads::Two(map) => answer(py, world, &start, &goal, options, |r, w, b, s| map.plan_watched(r, w, b, s)),
            Roads::Three(map) => answer(py, world, &start, &goal, options, |r, w, b, s| map.plan_watched(r, w, b, s)),
        }
    }

    /// Both ends of every road, for drawing.
    #[getter]
    fn roads<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray3<f64>> {
        fn all<const D: usize>(map: &planning::Roadmap<D>) -> Array3<f64> {
            let ends: Vec<_> = map.roads().flatten().flat_map(<[f64; D]>::from).collect();
            Array3::from_shape_vec((ends.len() / (2 * D), 2, D), ends).unwrap()
        }
        match &self.0 { Roads::Two(map) => all(map), Roads::Three(map) => all(map) }.into_pyarray(py)
    }
    fn __len__(&self) -> usize { match &self.0 { Roads::Two(map) => map.len(), Roads::Three(map) => map.len() } }
}

#[pyclass(frozen, from_py_object, module = "thunderjaw.planning")]
#[derive(Clone)]
pub struct SpeedLimits(pub planning::SpeedLimits);

#[pymethods]
impl SpeedLimits {
    #[new]
    #[pyo3(signature = (top=1.0, speed_up=0.5, slow_down=0.5, sideways=0.5, turn=1.5, off=0.02, spacing=0.05))]
    fn new(top: f64, speed_up: f64, slow_down: f64, sideways: f64, turn: f64, off: f64, spacing: f64) -> Self {
        Self(planning::SpeedLimits { top, speed_up, slow_down, sideways, turn, off, spacing })
    }
    /// The same path with the fastest speeds within these limits.
    #[pyo3(signature = (path, now=0.0, end=0.0))]
    fn along(&self, path: &Path, now: f64, end: f64) -> Path { Path(self.0.along(&path.0, now, end)) }
}

#[pyclass(frozen, from_py_object, module = "thunderjaw.planning")]
#[derive(Clone)]
pub struct Smooth(pub planning::Smooth);

#[pymethods]
impl Smooth {
    #[new]
    #[pyo3(signature = (tries=500, seed=0, curve=2.0, spacing=0.05))]
    fn new(tries: u32, seed: u64, curve: f64, spacing: f64) -> Self { Self(planning::Smooth { tries, seed, curve, spacing }) }
    /// The world is the one that the plan was made in.
    fn path(&self, py: Python<'_>, plan: &Plan, limits: &SpeedLimits, world: &Bound<'_, PyAny>) -> PyResult<Path> {
        let world = Seen::new(world)?;
        Ok(Path(if plan.points.ncols() == 2 {
            let (plan, world) = (plan.back::<2>(), world.occupancy::<2>()?);
            py.detach(|| self.0.path(&plan, &limits.0, &*world))
        } else {
            let (plan, world) = (plan.back::<3>(), world.occupancy::<3>()?);
            py.detach(|| self.0.path(&plan, &limits.0, &*world))
        }))
    }
}

/// Steers round what is on the way right now.
#[pyclass(frozen, from_py_object, module = "thunderjaw.planning")]
#[derive(Clone)]
pub struct DynamicWindow(pub planning::DynamicWindow);

/// What a robot should do for now, how near it then comes to anything, and when it touches it, if
/// there is no way round.
#[pyclass(frozen, get_all, module = "thunderjaw.planning")]
struct Choice { order: VelocityCommand, room: f64, touches: Option<f64> }

#[pymethods]
impl DynamicWindow {
    #[new]
    #[pyo3(signature = (*, ahead=2.5, tick=0.1, back=0.2, sideways=0.0, up=0.0, circle=0.0, turn_up=4.0, size=0.4, room=0.3, price=1.0, directions=24, speeds=5))]
    #[expect(clippy::too_many_arguments)]
    fn new(ahead: f64, tick: f64, back: f64, sideways: f64, up: f64, circle: f64, turn_up: f64, size: f64, room: f64, price: f64, directions: usize, speeds: usize) -> Self {
        let (ahead, tick) = (Duration::from_secs(ahead), Duration::from_secs(tick));
        Self(planning::DynamicWindow { ahead, tick, back, sideways, up, circle, turn_up, size, room, price, directions, speeds })
    }

    /// Two or three numbers in `aim` decide between 2D and 3D.
    #[pyo3(signature = (pose, velocity, aim, world, *, radius, limits=SpeedLimits(planning::SpeedLimits::default()), points=None, tracks=vec![], dt))]
    #[expect(clippy::too_many_arguments)]
    fn choose(
        &self, py: Python<'_>, pose: Placed, velocity: &VelocityCommand, aim: ArrayLike<'_>, world: &Bound<'_, PyAny>, radius: f64,
        limits: SpeedLimits, points: Option<ArrayLike<'_>>, tracks: Vec<PyRef<'_, TrackedObject>>, dt: f64,
    ) -> PyResult<Choice> {
        let robot = planning::Moving { pose: pose.0, velocity: velocity.0, radius };
        let (world, tracks): (_, Vec<_>) = (Seen::new(world)?, tracks.iter().map(|track| track.0).collect());
        let dt = Duration::from_secs(dt);
        let chosen = if aim.len() == 3 {
            let (aim, world, points) = (point::<3>(&aim)?, world.occupancy::<3>()?, rows::<3>(points.as_ref())?);
            py.detach(|| self.0.choose(&robot, &aim, &limits.0, &planning::Sight { world: &*world, points: &points, tracks: &tracks }, dt))
        } else {
            let (aim, world, points) = (point::<2>(&aim)?, world.occupancy::<2>()?, rows::<2>(points.as_ref())?);
            py.detach(|| self.0.choose(&robot, &aim, &limits.0, &planning::Sight { world: &*world, points: &points, tracks: &tracks }, dt))
        };
        Ok(Choice { order: VelocityCommand(chosen.order), room: chosen.room, touches: chosen.touches.map(|time| time.as_secs()) })
    }
}

/// N points. Those with three numbers lose their height on the ground.
pub fn rows<const D: usize>(points: Option<&ArrayLike<'_>>) -> PyResult<Vec<Point<f64, D>>> {
    let Some(points) = points else { return Ok(vec![]) };
    let all = convert::matrix(points)?;
    if all.nrows() > 0 && !(D..=3).contains(&all.ncols()) { return Err(PyValueError::new_err(format!("expected N rows of {D} numbers, got shape {:?}", points.shape()))) }
    Ok(all.row_iter().map(|row| Point::from(std::array::from_fn(|k| row[k]))).collect())
}

/// A copy of a world as it is now, so nobody has to wait for a search, and nothing moves under it.
pub struct Seen { map: Map, inflated: Option<[f64; 3]> }
pub enum Map { Cells(Cells), Solid(thunderjaw_sim::World), Flat(Told<2>), Space(Told<3>) }

/// A map or a field of `thunderjaw.mapping`, and the box it knows about.
pub struct Told<const D: usize> { pub world: Arc<dyn Occupancy<D> + Send + Sync>, pub bounds: Bounds<D> }

impl Seen {
    pub fn new(world: &Bound<'_, PyAny>) -> PyResult<Self> {
        if let Ok(wide) = world.cast::<Inflated>() {
            let wide = wide.get();
            let bare = Self::new(wide.world.bind(world.py()))?;
            if bare.inflated.is_some() { return Err(PyValueError::new_err("this world is inflated already")) }
            return Ok(Self { inflated: Some([wide.radius, wide.margin, wide.price]), ..bare });
        }
        let map = if let Ok(map) = world.cast::<CellMap>() { Map::Cells(lock(&map.get().0).clone()) }
            else if let Ok(world) = world.cast::<World>() { Map::Solid(world.get().copy()) }
            else if let Some(map) = crate::mapping::seen(world) { map }
            else { return Err(PyValueError::new_err("the world is a thunderjaw.sim.World, a thunderjaw.planning.CellMap, something from thunderjaw.mapping, or one of them Inflated")) };
        Ok(Self { map, inflated: None })
    }

    pub fn occupancy<const D: usize>(&self) -> PyResult<Box<dyn Occupancy<D> + Send + Sync + '_>>
    where Of: Dimension<D>, thunderjaw_sim::World: Occupancy<D> {
        fn wide<'a, const D: usize>(world: impl Occupancy<D> + Send + Sync + 'a, by: Option<[f64; 3]>) -> Box<dyn Occupancy<D> + Send + Sync + 'a> {
            match by {
                Some([radius, margin, price]) => Box::new(planning::Inflated { world, radius, margin, price }),
                None => Box::new(world),
            }
        }
        let other = || PyValueError::new_err(format!("the start has {D} numbers, and the map has another number of axes"));
        Ok(match &self.map {
            Map::Solid(world) => wide(world, self.inflated),
            Map::Cells(cells) => wide(Of::cells(cells).ok_or_else(other)?, self.inflated),
            map => wide(&*Of::told(map).ok_or_else(other)?.world, self.inflated),
        })
    }

    fn bounds<const D: usize>(&self) -> Option<Bounds<D>> where Of: Dimension<D> {
        if let Map::Cells(cells) = &self.map { Of::cells(cells).map(|map| map.grid().bounds()) } else { Of::told(&self.map).map(|told| told.bounds) }
    }
}

/// Either kind of map, by its dimension.
pub trait Dimension<const D: usize> {
    fn cells(cells: &Cells) -> Option<&planning::CellMap<D>>;
    fn told(map: &Map) -> Option<&Told<D>>;
}
pub struct Of;
impl Dimension<2> for Of {
    fn cells(cells: &Cells) -> Option<&planning::CellMap<2>> { if let Cells::Two(map) = cells { Some(map) } else { None } }
    fn told(map: &Map) -> Option<&Told<2>> { if let Map::Flat(told) = map { Some(told) } else { None } }
}
impl Dimension<3> for Of {
    fn cells(cells: &Cells) -> Option<&planning::CellMap<3>> { if let Cells::Three(map) = cells { Some(map) } else { None } }
    fn told(map: &Map) -> Option<&Told<3>> { if let Map::Space(told) = map { Some(told) } else { None } }
}

type Search<'a, const D: usize> = &'a mut dyn FnMut(Step<D>);

/// Reads what the caller gave, searches without holding up other Python threads, and turns the
/// outcome into a `Plan` or a `NoPlan`.
fn answer<const D: usize>(
    py: Python<'_>, world: &Bound<'_, PyAny>, start: &ArrayLike<'_>, goal: &ArrayLike<'_>, options: Option<&Bound<'_, PyDict>>,
    search: impl FnOnce(&Request<D>, &dyn Occupancy<D>, &Budget<'_>, Search<'_, D>) -> planning::Outcome<D, f64> + Send,
) -> PyResult<Py<PyAny>>
where
    Of: Dimension<D>,
    thunderjaw_sim::World: Occupancy<D>,
{
    let seen = Seen::new(world)?;
    let world = seen.occupancy::<D>()?;

    let (mut within, mut tolerance, mut limit, mut seconds, mut keep, mut asked) = (None, 0.0, u64::MAX, None, false, None);
    for (name, value) in options.into_iter().flatten() {
        match name.extract::<String>()?.as_str() {
            "bounds" => within = Some(bounds(&value.extract()?)?),
            "tolerance" => tolerance = value.extract()?,
            "nodes" => limit = value.extract()?,
            "seconds" => seconds = Some(value.extract::<f64>()?),
            "stop" => asked = Some(value.unbind()),
            "steps" => keep = value.extract()?,
            other => return Err(pyo3::exceptions::PyTypeError::new_err(format!("there is no option {other:?}"))),
        }
    }
    let within = within.or(seen.bounds());
    let within = within.ok_or_else(|| PyValueError::new_err("a simulator world has no edge, so say how far to search with bounds=(low, high)"))?;
    let request = Request { start: point(start)?, goal: point(goal)?, bounds: within, tolerance };

    let (outcome, steps, trouble) = py.detach(|| {
        let (trouble, mut steps) = (RefCell::new(None), vec![]);
        let late = seconds.map(|seconds| planning::after(Duration::from_secs(seconds)));
        // Ctrl-C ends a search too, and so does an error in the caller's own `stop`.
        let ask = || Python::attach(|py| {
            py.check_signals()?;
            asked.as_ref().map_or(Ok(false), |stop| stop.call0(py)?.extract(py))
        });
        let stop = || late.as_ref().is_some_and(|late| late()) || ask().unwrap_or_else(|e: PyErr| { trouble.replace(Some(e)); true });
        let mut watch = |step: Step<D>| if keep { steps.extend(step.at.iter().chain(step.from.iter()).copied()) };
        let outcome = search(&request, &*world, &Budget { nodes: limit, stop: &stop }, &mut watch);
        (outcome, steps, trouble.into_inner())
    });
    if let Some(error) = trouble { return Err(error) }
    let steps = keep.then(|| Array3::from_shape_vec((steps.len() / (2 * D), 2, D), steps).unwrap());
    let found = |plan: planning::Plan<D>, steps| {
        let points = Array2::from_shape_fn((plan.points.len(), D), |(i, k)| plan.points[i][k]);
        let bounds = [plan.bounds.low, plan.bounds.high].map(|p| p.iter().copied().collect());
        Py::new(py, Plan { points, bounds, length: plan.length, cost: plan.cost, early: plan.early.map(name), opened: plan.stats.opened, asked: plan.stats.asked, steps })
    };
    Ok(match outcome {
        Ok(plan) => found(plan, steps)?.into_any(),
        Err(no) => {
            let toward = no.toward.map(|plan| found(plan, None)).transpose()?;
            Py::new(py, NoPlan { why: name(no.why), toward, opened: no.stats.opened, asked: no.stats.asked, steps })?.into_any()
        }
    })
}

pub fn name(why: Why) -> &'static str {
    match why {
        Why::NoPath => "no_path",
        Why::StartBlocked => "start_blocked",
        Why::GoalBlocked => "goal_blocked",
        Why::Budget => "budget",
        Why::Stopped => "stopped",
        Why::CellSize => "cell_size",
        _ => "other",
    }
}

pub fn point<const D: usize>(from: &ArrayLike<'_>) -> PyResult<Point<f64, D>> {
    let numbers: Vec<f64> = from.as_array().iter().copied().collect();
    let numbers: [f64; D] = numbers.try_into().map_err(|_| PyValueError::new_err(format!("expected {D} numbers, got shape {:?}", from.shape())))?;
    Ok(numbers.into())
}

fn corner<const D: usize>(low: Option<ArrayLike<'_>>) -> PyResult<Point<f64, D>> { low.map_or(Ok(Point::origin()), |low| point(&low)) }

pub fn bounds<const D: usize>(from: &ArrayLike<'_>) -> PyResult<Bounds<D>> {
    if *from.shape() != [2, D] { return Err(PyValueError::new_err(format!("a box is two rows of {D} numbers, got shape {:?}", from.shape()))) }
    let all = from.as_array();
    Ok(Bounds { low: Point::from(std::array::from_fn(|k| all[[0, k]])), high: Point::from(std::array::from_fn(|k| all[[1, k]])) })
}

fn corners<const D: usize>(py: Python<'_>, area: Bounds<D>) -> Bound<'_, PyArray2<f64>> {
    Array2::from_shape_fn((2, D), |(i, k)| if i == 0 { area.low[k] } else { area.high[k] }).into_pyarray(py)
}

/// What Python finds in this area.
#[pymodule(name = "planning")]
pub mod area {
    #[pymodule_export]
    use super::{AStar, CellMap, Choice, DStarLite, DynamicWindow, Inflated, NoPlan, Plan, Prm, Roadmap, Route, Rrt, RrtStar, Smooth, SpeedLimits, ThetaStar};
}
