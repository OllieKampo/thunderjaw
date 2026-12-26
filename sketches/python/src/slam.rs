//! `thunderjaw.slam`. Poses in the plane are rows of x, y and heading, and poses in space are 4×4
//! matrices, since a graph has thousands of them.
use crate::convert::{self, ArrayLike, Placed, array2, matrix};
use crate::core::{PointCloud, Transform3};
use crate::mapping::{self, MapSettings, OccupancyGrid};
use crate::planning;
use crate::sensors::{ImuSample, LaserScan, Odometry, Stamped};
use crate::sim::lock;
use numpy::ndarray::{Array1, Array2, Array3};
use numpy::{IntoPyArray, PyArray1, PyArray2, PyArray3, PyUntypedArrayMethods};
use pyo3::{exceptions::PyValueError, prelude::*};
use std::sync::Mutex;
use thunderjaw_cloud::Icp;
use thunderjaw_core::{self as tj, Duration, Matrix, Reading, Time, Transform2, Transform3 as Pose3};
use thunderjaw_filters::ParticleFilter;
use thunderjaw_slam::{self as ts, Edge, Method};

/// What Python finds in this area.
#[pymodule(name = "slam")]
pub mod area {
    #[pymodule_export]
    use super::{Localizer, Located, LoopClosure, News, Picture, Place, PoseGraph, PoseGraph3, Rig, Search, Slam2d, Solve, Solved, Survey, Tracked};
}

fn raise(error: ts::Error) -> PyErr { PyValueError::new_err(error.to_string()) }

fn planar(row: &[f64]) -> Transform2 { Transform2::new(row[2], row[0], row[1]) }
fn row(pose: &Transform2) -> [f64; 3] { [pose.translation.x, pose.translation.y, pose.angle] }

fn rows3(from: &ArrayLike<'_>) -> PyResult<Vec<Transform2>> { Ok(planning::rows::<3>(Some(from))?.iter().map(|row| planar(row.coords.as_slice())).collect()) }

fn poses3(from: &ArrayLike<'_>) -> PyResult<Vec<Pose3>> {
    let (&[.., 4, 4], 2 | 3) = (from.shape(), from.shape().len()) else { return Err(PyValueError::new_err(format!("expected N matrices of 4 by 4, got shape {:?}", from.shape()))) };
    let all: Vec<f64> = from.as_array().iter().copied().collect();
    all.chunks_exact(16).map(|m| {
        let whole = nalgebra::Matrix4::from_row_slice(m);
        convert::rigid(&whole)
    }).collect()
}

/// One information matrix for each edge, or one for all.
fn sure<const N: usize>(from: &ArrayLike<'_>, count: usize) -> PyResult<Vec<Matrix<f64, N, N>>> {
    let all: Vec<f64> = from.as_array().iter().copied().collect();
    let one = |m: &[f64]| Matrix::<f64, N, N>::from_row_slice(m);
    match *from.shape() {
        [a, b] if a == N && b == N => Ok(vec![one(&all); count]),
        [k, a, b] if k == count && a == N && b == N => Ok(all.chunks_exact(N * N).map(one).collect()),
        _ => Err(PyValueError::new_err(format!("expected {N} by {N} numbers, or that for each of {count} edges, got shape {:?}", from.shape()))),
    }
}

macro_rules! graph {
    ($name:ident, $size:literal, $pose:ty, $read:ident, $array:ident, $write:expr, $what:literal) => {
        #[doc = $what]
        #[pyclass(frozen, module = "thunderjaw.slam")]
        struct $name(Mutex<ts::$name>);

        #[pymethods]
        impl $name {
            #[new]
            fn new(poses: ArrayLike<'_>) -> PyResult<Self> { Ok(Self(Mutex::new(ts::$name { poses: $read(&poses)?, edges: vec![] }))) }

            /// Edges from one pose to another: K pairs of indices, K steps between them, and how sure
            /// those are, the linear part first. A `doubted` one, such as a closed loop, may be wrong.
            #[pyo3(signature = (pairs, measured, information, *, doubted = false))]
            fn add(&self, pairs: Vec<[usize; 2]>, measured: ArrayLike<'_>, information: ArrayLike<'_>, doubted: bool) -> PyResult<()> {
                let (measured, information) = ($read(&measured)?, sure::<$size>(&information, pairs.len())?);
                if measured.len() != pairs.len() { return Err(PyValueError::new_err(format!("{} pairs of poses, and {} steps", pairs.len(), measured.len()))) }
                let edges = pairs.into_iter().zip(measured).zip(information);
                lock(&self.0).edges.extend(edges.map(|(([from, to], measured), information)| Edge { from, to, measured, information, doubted }));
                Ok(())
            }

            #[getter]
            fn poses<'py>(&self, py: Python<'py>) -> Bound<'py, $array<f64>> { $write(&lock(&self.0).poses).into_pyarray(py) }
            #[getter]
            fn pairs<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray2<u32>> {
                let graph = lock(&self.0);
                Array2::from_shape_fn((graph.edges.len(), 2), |(k, end)| if end == 0 { graph.edges[k].from } else { graph.edges[k].to } as u32).into_pyarray(py)
            }
            /// Which edges are doubted.
            #[getter]
            fn doubted<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<bool>> { lock(&self.0).edges.iter().map(|edge| edge.doubted).collect::<Array1<_>>().into_pyarray(py) }
            /// How far each edge is from what it measured: the square of it, in deviations.
            fn strain<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
                let graph = lock(&self.0);
                graph.edges.iter().map(|edge| graph.strain(edge)).collect::<Array1<_>>().into_pyarray(py)
            }
            fn __len__(&self) -> usize { lock(&self.0).poses.len() }
            fn __copy__(&self) -> Self { Self(Mutex::new(lock(&self.0).clone())) }
        }
    };
}
fn write2(poses: &Vec<Transform2>) -> Array2<f64> { Array2::from_shape_fn((poses.len(), 3), |(k, i)| row(&poses[k])[i]) }
fn write3(poses: &Vec<Pose3>) -> Array3<f64> {
    let all: Vec<_> = poses.iter().map(|pose| pose.rotation.to_homogeneous()).collect();
    Array3::from_shape_fn((poses.len(), 4, 4), |(k, i, j)| if j == 3 && i < 3 { poses[k].translation[i] } else { all[k][(i, j)] })
}
graph!(PoseGraph, 3, Transform2, rows3, PyArray2, write2, "Poses in the plane, and what was measured between them.");
graph!(PoseGraph3, 6, Pose3, poses3, PyArray3, write3, "The same in space.");

/// Moves the poses of a graph to where they agree best with everything that was measured.
#[pyclass(frozen, module = "thunderjaw.slam")]
#[derive(Clone, Copy)]
struct Solve(ts::Solve);

/// The strain before the first step and after each one, and whether it came to rest.
#[pyclass(frozen, get_all, module = "thunderjaw.slam")]
struct Solved { strain: Vec<f64>, settled: bool }

#[derive(FromPyObject)]
enum AnyGraph<'py> { Flat(Bound<'py, PoseGraph>), Space(Bound<'py, PoseGraph3>) }

#[pymethods]
impl Solve {
    #[new]
    #[pyo3(signature = (method = "levenberg_marquardt", *, steps = 50, tolerance = 1e-6, doubt = 3.0))]
    fn new(method: &str, steps: u32, tolerance: f64, doubt: f64) -> PyResult<Self> {
        let method = match method {
            "levenberg_marquardt" => Method::LevenbergMarquardt,
            "gauss_newton" => Method::GaussNewton,
            _ => return Err(PyValueError::new_err("the method is \"levenberg_marquardt\" or \"gauss_newton\"")),
        };
        Ok(Self(ts::Solve { method, steps, tolerance, doubt }))
    }
    /// Changes the graph, unless it cannot be solved.
    fn run(&self, py: Python<'_>, graph: AnyGraph<'_>) -> PyResult<Solved> {
        let told = match graph {
            AnyGraph::Flat(graph) => { let graph = graph.get(); py.detach(|| self.0.run(&mut *lock(&graph.0))) }
            AnyGraph::Space(graph) => { let graph = graph.get(); py.detach(|| self.0.run(&mut *lock(&graph.0))) }
        }.map_err(raise)?;
        Ok(Solved { strain: told.strain, settled: told.settled })
    }
}

/// Finds where a flat scan lies on a picture of walls, with hardly a first guess.
#[pyclass(frozen, module = "thunderjaw.slam")]
struct Search(ts::Search);

/// Walls as a scan would see them: brightest where a point was, and darker the further off.
#[pyclass(frozen, module = "thunderjaw.slam")]
struct Picture(ts::Picture);

#[pymethods]
impl Picture {
    #[new]
    #[pyo3(signature = (points, cell = 0.05, blur = 0.05))]
    fn new(points: ArrayLike<'_>, cell: f64, blur: f64) -> PyResult<Self> { ts::Picture::new(&planning::rows::<2>(Some(&points))?, cell, blur).map(Self).map_err(raise) }
}

#[pymethods]
impl Search {
    #[new]
    #[pyo3(signature = (reach = 2.0, turn = 0.35, *, spacing = 0.1, least = 0.5, apart = 1.0))]
    fn new(reach: f64, turn: f64, spacing: f64, least: f64, apart: f64) -> Self { Self(ts::Search { reach, turn, spacing, least, apart }) }
    /// Up to `most` places around a guess of x, y and heading, best first, and how well the scan
    /// fits at each, up to 1. None is worse than `share` of the best.
    #[pyo3(signature = (points, on, guess = [0.0; 3], *, share = 1.0, most = 1))]
    fn places<'py>(&self, py: Python<'py>, points: ArrayLike<'_>, on: &Picture, guess: [f64; 3], share: f64, most: usize) -> PyResult<(Bound<'py, PyArray2<f64>>, Bound<'py, PyArray1<f64>>)> {
        let points = planning::rows::<2>(Some(&points))?;
        let found = py.detach(|| self.0.places(&points, &on.0, &planar(&guess), share, most)).map_err(raise)?;
        let poses = found.iter().map(|found| found.pose).collect();
        Ok((write2(&poses).into_pyarray(py), found.iter().map(|found| found.score).collect::<Array1<_>>().into_pyarray(py)))
    }
}

/// Where the sensors sit on a robot, and which of what the lidar sees is a wall.
#[pyclass(frozen, from_py_object, module = "thunderjaw.slam")]
#[derive(Clone, Copy)]
struct Rig(ts::Rig);

#[pymethods]
impl Rig {
    #[new]
    #[pyo3(signature = (lidar = None, *, imu = None, height = 0.0, low = 0.05, reach = 30.0, nothing = 5.0))]
    fn new(lidar: Option<Placed>, imu: Option<Placed>, height: f64, low: f64, reach: f64, nothing: f64) -> Self {
        let placed = |given: Option<Placed>| given.map_or(Pose3::identity(), |given| given.0);
        let level = ts::Level { low, reach, nothing, ..ts::Level::default() };
        Self(ts::Rig { lidar: placed(lidar), imu: placed(imu), height, level, ..ts::Rig::default() })
    }
}

/// Notices that a robot has come back to a place it has seen before.
#[pyclass(frozen, from_py_object, module = "thunderjaw.slam")]
#[derive(Clone, Copy)]
struct LoopClosure(ts::LoopClosure);

#[pymethods]
impl LoopClosure {
    #[new]
    #[pyo3(signature = (near = 2.0, *, drift = 0.03, reach = 5.0, rival = 0.9, apart = 10.0, every = 1.0, around = 10, least = 0.7))]
    #[expect(clippy::too_many_arguments)]
    fn new(near: f64, drift: f64, reach: f64, rival: f64, apart: f64, every: f64, around: usize, least: f64) -> Self {
        let own = ts::LoopClosure::default();
        Self(ts::LoopClosure { near, drift, rival, apart, every, around, least, search: ts::Search { reach, ..own.search }, ..own })
    }
}

/// Makes a map of a place that nobody knows, and says where on it the robot is.
#[pyclass(frozen, module = "thunderjaw.slam")]
struct Slam2d(ts::Slam2d);

/// What a robot has seen, and where it was.
#[pyclass(frozen, module = "thunderjaw.slam")]
struct Survey(Mutex<ts::Survey>);

/// What came of a reading. `kept` and `closed` are poses of the graph: the new one, and the old one
/// where the robot had been before.
#[pyclass(frozen, get_all, module = "thunderjaw.slam")]
struct News { overlap: Option<f64>, lost: bool, kept: Option<usize>, closed: Option<usize>, changed: Py<PyArray3<f64>> }

/// A reading of ours, or nothing if neither SLAM nor localisation has a use for it.
fn heard(reading: &Stamped, py: Python<'_>) -> Option<tj::Stamped<Reading>> {
    let value = reading.value.bind(py);
    let value = if let Ok(v) = value.cast::<LaserScan>() { Reading::Scan(v.get().0.clone()) }
        else if let Ok(v) = value.cast::<Odometry>() { Reading::Odometry(v.get().0) }
        else if let Ok(v) = value.cast::<ImuSample>() { Reading::Imu(v.get().0) }
        else if let Ok(v) = value.cast::<PointCloud>() { Reading::Cloud(v.get().0.clone()) }
        else { return None };
    Some(tj::Stamped { time: Time::ZERO + Duration::from_secs(reading.time), frame: tj::FrameId::named("body"), value })
}

#[pymethods]
impl Slam2d {
    /// `closing=None` for one that never looks back.
    #[new]
    #[pyo3(signature = (rig = Rig(ts::Rig::default()), *, reach = 0.5, window = 20, every = 0.3, every_turn = 0.3, noise = 0.05, least = 0.5, closing = Some(LoopClosure(ts::LoopClosure::default())), solve = None, map = None, redraw = 50))]
    #[expect(clippy::too_many_arguments)]
    fn new(
        rig: Rig, reach: f64, window: usize, every: f64, every_turn: f64, noise: f64, least: f64, closing: Option<LoopClosure>,
        solve: Option<&Solve>, map: Option<MapSettings>, redraw: usize,
    ) -> Self {
        let own = ts::Slam2d::default();
        Self(ts::Slam2d {
            rig: rig.0, icp: Icp { reach, ..own.icp }, window, least, every, every_turn, noise, closing: closing.map(|closing| closing.0),
            solve: solve.map_or(own.solve, |solve| solve.0), map: map.map_or(own.map, |map| map.0), redraw, ..own
        })
    }
    /// The map's origin is where the robot is at the first scan.
    fn start(&self) -> PyResult<Survey> { Ok(Survey(Mutex::new(self.0.start().map_err(raise)?))) }
    /// Takes in stamped odometry, IMU samples, scans and clouds, and passes over all others.
    fn hear(&self, py: Python<'_>, survey: &Survey, reading: &Stamped) -> PyResult<News> {
        let news = match heard(reading, py) {
            Some(reading) => py.detach(|| self.0.hear(&mut lock(&survey.0), &reading)).map_err(raise)?,
            None => ts::News::default(),
        };
        Ok(News { overlap: news.overlap, lost: news.lost, kept: news.kept, closed: news.closed, changed: mapping::boxes(py, &news.changed).unbind() })
    }
}

#[pymethods]
impl Survey {
    /// Where the robot is now on the map.
    #[getter]
    fn pose(&self) -> Transform3 { Transform3(lock(&self.0).pose().to_spatial(0.0)) }
    /// As it is now. A later scan changes the next one that is asked for, and not this one.
    #[getter]
    fn map(&self) -> OccupancyGrid { OccupancyGrid::of(lock(&self.0).map().clone()) }
    #[getter]
    fn graph(&self) -> PoseGraph { PoseGraph(Mutex::new(lock(&self.0).graph().clone())) }
    /// The walls that the scan at one pose of the graph saw, seen from there.
    fn walls(&self, index: usize) -> PyResult<PointCloud> {
        let survey = lock(&self.0);
        let scan = survey.scans().get(index).ok_or_else(|| pyo3::exceptions::PyIndexError::new_err("there is no such pose"))?;
        Ok(PointCloud(scan.walls.clone()))
    }
    fn __copy__(&self) -> Self { Self(Mutex::new(lock(&self.0).clone())) }
}

/// A known map, made ready for finding a robot on it.
#[pyclass(frozen, module = "thunderjaw.slam")]
struct Place(ts::Place);

#[pymethods]
impl Place {
    /// The robot is a disc of this radius.
    #[new]
    fn new(py: Python<'_>, map: &OccupancyGrid, radius: f64) -> PyResult<Self> {
        let map = map.now();
        py.detach(|| ts::Place::new(&map, radius)).map(Self).map_err(raise)
    }
}

/// Finds a robot on a map that it already has. Monte Carlo localisation.
#[pyclass(frozen, module = "thunderjaw.slam")]
struct Localizer(ts::Localizer);

/// A crowd of guesses at where the robot is.
#[pyclass(frozen, module = "thunderjaw.slam")]
struct Tracked(Mutex<ts::Tracked>);

/// Where the robot seems to be. `sure` is the share of all guesses that are near this one.
#[pyclass(frozen, module = "thunderjaw.slam")]
struct Located(ts::Located);

#[pymethods]
impl Localizer {
    #[new]
    #[pyo3(signature = (rig = Rig(ts::Rig::default()), *, count = 500, seed = 0, beams = 60, blur = 0.1, stray = 0.1, trust = 0.3, every = 0.1, every_turn = 0.1, slip = 0.05, least = 0.7, places = 20))]
    #[expect(clippy::too_many_arguments)]
    fn new(
        rig: Rig, count: usize, seed: u64, beams: usize, blur: f64, stray: f64, trust: f64, every: f64, every_turn: f64, slip: f64, least: f64, places: usize,
    ) -> Self {
        let own = ts::Localizer::default();
        Self(ts::Localizer { rig: rig.0, filter: ParticleFilter { count, seed, ..own.filter }, beams, blur, stray, trust, every, every_turn, slip, least, places, ..own })
    }
    /// From a pose and how sure that is, or with guesses `spread` over the whole map. With neither,
    /// the first scan is searched for.
    #[pyo3(signature = (place, *, near = None, covariance = None, spread = None))]
    fn start(&self, place: &Place, near: Option<Placed>, covariance: Option<ArrayLike<'_>>, spread: Option<usize>) -> PyResult<Tracked> {
        let start = match (near, spread) {
            (Some(near), None) => {
                let covariance = covariance.map_or(Ok(Matrix::<f64, 3, 3>::from_diagonal(&[0.04, 0.04, 0.01].into())), |given| {
                    let given = matrix(&given)?;
                    if given.shape() == (3, 3) { Ok(given.fixed_view::<3, 3>(0, 0).into()) } else { Err(PyValueError::new_err("the covariance is 3 by 3: along x, along y, and the turn")) }
                })?;
                ts::Start::Near(near.0.to_planar(), covariance)
            }
            (None, Some(count)) => ts::Start::Spread(count),
            (None, None) => ts::Start::Search,
            _ => return Err(PyValueError::new_err("it starts near a pose or spread over the map, and not both")),
        };
        self.0.start(&place.0, &start).map(|tracked| Tracked(Mutex::new(tracked))).map_err(raise)
    }
    /// The share of beams that fit the map, when it has looked at a scan.
    fn hear(&self, py: Python<'_>, place: &Place, tracked: &Tracked, reading: &Stamped) -> PyResult<Option<f64>> {
        let Some(reading) = heard(reading, py) else { return Ok(None) };
        py.detach(|| self.0.hear(&place.0, &mut lock(&tracked.0), &reading)).map_err(raise)
    }
    /// `None` until the robot has been found.
    fn located(&self, tracked: &Tracked) -> Option<Located> { self.0.located(&lock(&tracked.0)).map(Located) }
}

#[pymethods]
impl Tracked {
    /// Every guess, as rows of x, y and heading, and how much each weighs. For drawing them.
    #[getter]
    fn guesses<'py>(&self, py: Python<'py>) -> (Bound<'py, PyArray2<f64>>, Bound<'py, PyArray1<f64>>) {
        let tracked = lock(&self.0);
        let (poses, weights) = tracked.crowd().map_or((vec![], vec![]), |crowd| (crowd.states.clone(), crowd.weights.clone()));
        (write2(&poses).into_pyarray(py), weights.into_pyarray(py))
    }
}

#[pymethods]
impl Located {
    #[getter]
    fn pose(&self) -> Transform3 { Transform3(self.0.pose.to_spatial(0.0)) }
    /// Of a small motion at the pose: along x, along y, and the turn.
    #[getter]
    fn covariance<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray2<f64>> { array2(py, &self.0.covariance) }
    #[getter]
    fn sure(&self) -> f64 { self.0.sure }
}
