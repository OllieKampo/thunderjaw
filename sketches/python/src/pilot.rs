//! The part of `thunderjaw.nav` that carries out orders, explores, and shares that out in a group.
use crate::convert::{ArrayLike, Placed};
use crate::core::{Path, Transform3};
use crate::nav::{Either, Navigator, raise};
use crate::planning::{self, Seen};
use crate::sensors::LaserScan;
use crate::sim::{Order, VelocityCommand, lock};
use crate::tracking::TrackedObject;
use numpy::ndarray::Array2;
use numpy::{IntoPyArray, PyArray1, PyArray2, ToPyArray};
use pyo3::{exceptions::PyValueError, prelude::*};
use std::sync::Mutex;
use thunderjaw_core::{self as tj, Bounds, CellState, Duration, Grid, Point2, RobotId, Tile, Time};
use thunderjaw_nav::{self as tn, Around};

/// What Python finds in this area.
#[pymodule(name = "pilot")]
pub mod area {
    #[pymodule_export]
    use super::{Activity, Among, Explorer, Frontier, FrontierBoard, Pilot, Post, Shift};
}

pub fn time(seconds: f64) -> Time { Time::ZERO + Duration::from_secs(seconds) }
pub fn seconds(time: Time) -> f64 { (time - Time::ZERO).as_secs() }

fn places<'py>(py: Python<'py>, all: &[Point2<f64>]) -> Bound<'py, PyArray2<f64>> { Array2::from_shape_fn((all.len(), 2), |(k, i)| all[k][i]).into_pyarray(py) }

/// Where a robot goes to see more. Lengths in m, `refresh` in s.
#[pyclass(frozen, eq, from_py_object, module = "thunderjaw.nav")]
#[derive(Clone, PartialEq)]
struct Explorer(tn::Explorer);

#[pymethods]
impl Explorer {
    #[new]
    #[pyo3(signature = (cell = 0.05, *, least = 0.3, deep = 0.5, gap = 1.0, arm = 1.0, spread = 5.0, refresh = 1.0))]
    fn new(cell: f64, least: f64, deep: f64, gap: f64, arm: f64, spread: f64, refresh: f64) -> Self {
        Self(tn::Explorer { cell, least, deep, gap, arm, spread, refresh: Duration::from_secs(refresh) })
    }

    /// Where a map ends, as a robot of this radius at `place` can get to: the nearest first. For
    /// drawing, or for a choice of your own. `world` is a `DistanceField` of the map's `hopeful()`.
    fn frontiers(&self, py: Python<'_>, known: &Bound<'_, PyAny>, world: &Bound<'_, PyAny>, bounds: ArrayLike<'_>, radius: f64, place: ArrayLike<'_>) -> PyResult<Vec<Frontier>> {
        let (known, world, from) = (Seen::new(known)?, Seen::new(world)?, planning::point::<2>(&place)?);
        let (known, world) = (known.occupancy::<2>()?, world.occupancy::<2>()?);
        let grid = Grid::over(&planning::bounds(&bounds)?, self.0.cell).ok_or_else(|| PyValueError::new_err("no cells of this size fill these bounds"))?;
        Ok(py.detach(|| self.0.frontiers(&*known, &*world, &grid, radius, &from, &|_, _| false)).into_iter().map(Frontier).collect())
    }
}

/// An edge between what is known to be free and what nobody has seen.
#[pyclass(frozen, module = "thunderjaw.nav")]
struct Frontier(tn::Frontier);

#[pymethods]
impl Frontier {
    #[getter]
    fn cells<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray2<f64>> { places(py, &self.0.cells) }
    #[getter]
    fn long(&self) -> f64 { self.0.long }
    #[getter]
    fn middle<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> { self.0.middle.coords.as_slice().to_pyarray(py) }
    /// Where to look at it from, and how far that is to drive.
    #[getter]
    fn place<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> { self.0.from.coords.as_slice().to_pyarray(py) }
    #[getter]
    fn away(&self) -> f64 { self.0.away }
}

/// Carries out whatever a robot is told. Settings only, as a `Navigator` is.
#[pyclass(frozen, module = "thunderjaw.nav")]
struct Pilot(tn::Pilot);

/// What one robot is doing.
#[pyclass(frozen, module = "thunderjaw.nav")]
struct Shift(Mutex<tn::Shift>);

/// The robots that a robot works with, for one step. `origin` is where its map begins, in the frame
/// that all of them share.
#[pyclass(frozen, module = "thunderjaw.nav")]
struct Among { board: Py<FrontierBoard>, me: RobotId, now: Time, origin: tj::Transform3 }

#[pymethods]
impl Among {
    #[new]
    #[pyo3(signature = (board, me, now, *, origin = None))]
    fn new(board: Py<FrontierBoard>, me: u16, now: f64, origin: Option<Placed>) -> Self {
        Self { board, me: RobotId(me), now: time(now), origin: origin.map_or(tj::Transform3::identity(), |origin| origin.0) }
    }
}

#[pymethods]
impl Pilot {
    #[new]
    #[pyo3(signature = (navigator, explorer = Explorer(tn::Explorer::default())))]
    fn new(navigator: &Navigator, explorer: Explorer) -> PyResult<Self> {
        let Either::Flat(navigator) = &navigator.0 else { return Err(PyValueError::new_err("a pilot drives on the ground, so its navigator needs bounds in 2D")) };
        Ok(Self(tn::Pilot { navigator: navigator.clone(), explorer: explorer.0 }))
    }

    /// A `VelocityCommand`, a place, a `Transform3`, `"explore"` or `"stop"`. It ends what the robot
    /// was doing.
    fn take(&self, shift: &Shift, order: Order) -> PyResult<()> { self.0.take(&mut lock(&shift.0), &order.0).map_err(raise) }

    /// How to move for the next `dt`. `known` is the map and says what is unknown, for exploring.
    /// `world` is what stands in the way, and takes the unknown to be free.
    #[pyo3(signature = (shift, pose, world, dt, *, known = None, changed = vec![], points = None, tracks = vec![], among = None))]
    #[expect(clippy::too_many_arguments)]
    fn step(
        &self, py: Python<'_>, shift: &Shift, pose: Placed, world: &Bound<'_, PyAny>, dt: f64, known: Option<&Bound<'_, PyAny>>, changed: Vec<ArrayLike<'_>>,
        points: Option<ArrayLike<'_>>, tracks: Vec<PyRef<'_, TrackedObject>>, among: Option<&Among>,
    ) -> PyResult<VelocityCommand> {
        let (world, points, known) = (Seen::new(world)?, planning::rows::<2>(points.as_ref())?, known.map(Seen::new).transpose()?);
        let changed: Vec<Bounds<2>> = changed.iter().map(planning::bounds).collect::<PyResult<_>>()?;
        let tracks: Vec<_> = tracks.iter().map(|track| track.0).collect();
        let (world, known) = (world.occupancy::<2>()?, known.as_ref().map(|known| known.occupancy::<2>()).transpose()?);
        let step = || {
            // Only one robot at a time looks at a board and writes on it.
            let mut board = among.map(|among| (lock(&among.board.get().0), among));
            let among = board.as_mut().map(|(board, among)| tn::Among { board, me: among.me, now: among.now, shared_to_map: among.origin });
            let around = Around::new(&*world).changed(&changed).points(&points).tracks(&tracks);
            let scene = tn::Scene { pose: pose.0, known: known.as_ref().map(|known| &**known as &dyn tj::Occupancy<2>), around, among };
            self.0.step(&mut lock(&shift.0), scene, Duration::from_secs(dt))
        };
        py.detach(step).map(VelocityCommand).map_err(raise)
    }
}

#[pymethods]
impl Shift {
    #[new]
    fn new() -> Self { Self(Mutex::default()) }
    #[getter]
    fn activity(&self) -> Activity { Activity(lock(&self.0).activity()) }
    /// Its way to the goal, or to the next place to look at.
    #[getter]
    fn path(&self) -> Option<Path> { lock(&self.0).trip().and_then(|trip| trip.path().cloned()).map(Path) }
    /// Where its map ends, as it last looked. Empty if it is not exploring.
    #[getter]
    fn frontiers(&self) -> Vec<Frontier> { lock(&self.0).outing().map_or(vec![], |outing| outing.frontiers().iter().cloned().map(Frontier).collect()) }
    #[getter]
    fn target(&self) -> Option<Frontier> { lock(&self.0).outing().and_then(|outing| outing.target().cloned()).map(Frontier) }
}

/// What a robot is doing: `state` is `"idle"`, `"steered"`, `"driving"`, `"blocked"`, `"arrived"`,
/// `"exploring"`, `"explored"` or `"failed"`. The other fields are `None` where they say nothing.
#[pyclass(frozen, eq, from_py_object, module = "thunderjaw.nav")]
#[derive(Clone, PartialEq)]
pub struct Activity(pub tj::Activity);

#[pymethods]
impl Activity {
    #[getter]
    fn state(&self) -> &'static str {
        use tj::Activity as A;
        match self.0 {
            A::Idle => "idle",
            A::Steered => "steered",
            A::Driving { .. } => "driving",
            A::Blocked { .. } => "blocked",
            A::Arrived => "arrived",
            A::Exploring { .. } => "exploring",
            A::Explored => "explored",
            A::Failed(_) => "failed",
            _ => "something newer",
        }
    }
    /// In metres.
    #[getter]
    fn left(&self) -> Option<f64> { if let tj::Activity::Driving { left, .. } | tj::Activity::Blocked { left } = self.0 { Some(left) } else { None } }
    /// In seconds.
    #[getter]
    fn time_left(&self) -> Option<f64> { if let tj::Activity::Driving { time, .. } = self.0 { time.map(|time| time.as_secs()) } else { None } }
    /// How many places it knows of where its map ends.
    #[getter]
    fn places(&self) -> Option<u32> { if let tj::Activity::Exploring { places } = self.0 { Some(places) } else { None } }
    #[getter]
    fn why(&self) -> Option<&str> { if let tj::Activity::Failed(why) = &self.0 { Some(why) } else { None } }
    fn __repr__(&self) -> String { format!("{:?}", self.0) }
}

/// What the robots of a group know of each other. In one program they share one board.
#[pyclass(frozen, module = "thunderjaw.nav")]
struct FrontierBoard(Mutex<tn::FrontierBoard>);

#[pymethods]
impl FrontierBoard {
    /// A robot that is silent for longer than `keep` seconds is taken to be switched off.
    #[new]
    #[pyo3(signature = (keep = 10.0))]
    fn new(keep: f64) -> Self {
        let mut board = tn::FrontierBoard::default();
        board.keep = Duration::from_secs(keep);
        Self(Mutex::new(board))
    }

    /// Takes in what a robot in another program has told.
    fn put(&self, post: &Post) { lock(&self.0).put(post.0.clone()); }
    /// What a robot of this program has to tell the others, or `None` before its first step.
    fn news(&self, me: u16) -> Option<Post> { lock(&self.0).news(RobotId(me)).map(Post) }
    /// The last post of every robot, with all that it has seen.
    #[getter]
    fn posts(&self) -> Vec<Post> { lock(&self.0).posts().iter().cloned().map(Post).collect() }
    /// The other robots as things that move, for a `Navigator` of your own.
    fn tracks(&self, me: u16, now: f64) -> Vec<TrackedObject> { lock(&self.0).tracks(RobotId(me), time(now)).into_iter().map(TrackedObject).collect() }
    /// The scan without the beams that end on another robot, so that no map takes it for a wall.
    fn without_robots(&self, scan: &LaserScan, sensor: Placed, me: u16, now: f64) -> LaserScan {
        let mut scan = scan.0.clone();
        lock(&self.0).without_robots(&mut scan, &sensor.0, RobotId(me), time(now));
        LaserScan(scan)
    }

    /// What all of them have seen, for drawing, as `OccupancyGrid.states` gives it.
    fn states<'py>(&self, py: Python<'py>) -> (Bound<'py, PyArray2<i8>>, Bound<'py, PyArray2<f64>>) {
        let board = lock(&self.0);
        let tiles = || board.posts().iter().flat_map(|post| post.tiles.iter().map(|tile| tile.at));
        let low = [0, 1].map(|i| tiles().map(|at| at[i]).min().unwrap_or(0) * Tile::SQUARES);
        let high = [0, 1].map(|i| tiles().map(|at| at[i] + 1).max().unwrap_or(0) * Tile::SQUARES);
        let size = [0, 1].map(|i| (high[i] - low[i]) as usize);
        let states = Array2::from_shape_fn((size[1], size[0]), |(y, x)| {
            match board.seen_by_others(None, &Tile::middle([low[0] + x as i32, low[1] + y as i32])) { CellState::Unknown => -1, CellState::Free => 0, CellState::Occupied => 1 }
        });
        (states.into_pyarray(py), Array2::from_shape_fn((2, 2), |(end, i)| f64::from(if end == 0 { low[i] } else { high[i] }) * Tile::SQUARE).into_pyarray(py))
    }
}

/// What one robot tells the others.
#[pyclass(frozen, eq, module = "thunderjaw.nav")]
#[derive(PartialEq)]
pub struct Post(pub tj::Post);

#[pymethods]
impl Post {
    #[getter]
    fn robot(&self) -> u16 { self.0.robot.0 }
    #[getter]
    fn time(&self) -> f64 { seconds(self.0.time) }
    #[getter]
    fn pose(&self) -> Transform3 { Transform3(self.0.pose) }
    /// The next few metres of its way.
    #[getter]
    fn way<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray2<f64>> { places(py, &self.0.way) }
    /// The place that it is going to look at, and how far it still is.
    #[getter]
    fn claim(&self) -> Option<([f64; 2], f64)> { self.0.claim.map(|claim| (claim.place.coords.into(), claim.away)) }
    /// How many pieces of its map come with it.
    #[getter]
    fn tiles(&self) -> usize { self.0.tiles.len() }
}
