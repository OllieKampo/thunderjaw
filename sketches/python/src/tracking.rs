use crate::convert::{self, ArrayLike};
use crate::filters::particles::ParticleFilter;
use crate::filters::{self, ConstantAcceleration, ConstantVelocity, CoordinatedTurn, Ekf, Gaussian, Ukf};
use crate::sensors::Detection;
use nalgebra::DMatrix;
use numpy::{PyArray1, PyArray2, ToPyArray};
use pyo3::{exceptions::PyTypeError, exceptions::PyValueError, prelude::*};
use std::any::Any;
use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};
use thunderjaw_core::{self as tj, Duration, Time, TrackId};
use thunderjaw_filters::{self as tf, Filter};
use thunderjaw_tracking::{self as tt, Assignment, Costs, Error, TargetModel, TrackStatus};

/// What Python finds in this area.
#[pymodule(name = "tracking")]
pub mod area {
    #[pymodule_export]
    use super::{Greedy, Hungarian, Score, Track, TrackedObject, Tracker, Tracks, gate};
}

fn raise(error: Error) -> PyErr {
    match error {
        Error::Filter(error) => filters::raise(error),
        other => PyValueError::new_err(other.to_string()),
    }
}
fn time(seconds: f64) -> Time { Time::ZERO + Duration::from_secs(seconds) }
fn seconds(time: Time) -> f64 { (time - Time::ZERO).as_secs() }

// --- tracks

#[pyclass(frozen, module = "thunderjaw.core")]
#[derive(Clone)]
pub struct TrackedObject(pub tj::TrackedObject);
#[pymethods]
impl TrackedObject {
    /// For one that is known by other means than a tracker. Without a covariance it is certain.
    #[new]
    #[pyo3(signature = (id, position, velocity, covariance = None))]
    fn new(id: u32, position: [f64; 3], velocity: [f64; 3], covariance: Option<ArrayLike<'_>>) -> PyResult<Self> {
        let covariance = covariance.map_or(Ok(DMatrix::zeros(6, 6)), |given| convert::matrix(&given))?;
        if covariance.shape() != (6, 6) { return Err(PyValueError::new_err("the covariance has 6 rows and 6 columns: position, then velocity")) }
        let covariance = tj::Matrix::from_column_slice(covariance.as_slice());
        Ok(Self(tj::TrackedObject { id: tj::TrackId(id), position: position.into(), velocity: velocity.into(), covariance }))
    }
    #[getter]
    fn id(&self) -> u32 { self.0.id.0 }
    #[getter]
    fn position<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> { self.0.position.coords.as_slice().to_pyarray(py) }
    #[getter]
    fn velocity<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> { self.0.velocity.as_slice().to_pyarray(py) }
    #[getter]
    fn covariance<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray2<f64>> { convert::array2(py, &self.0.covariance) }
}

#[pyclass(frozen, module = "thunderjaw.tracking")]
#[derive(Clone)]
pub struct Track { of: tt::Track<tf::dynamic::Gaussian> }
#[pymethods]
impl Track {
    #[getter]
    fn status(&self) -> &'static str {
        match self.of.status {
            TrackStatus::Tentative => "tentative",
            TrackStatus::Confirmed => "confirmed",
            TrackStatus::Lost => "lost",
        }
    }
    #[getter]
    fn object(&self) -> TrackedObject { TrackedObject(self.of.object) }
    /// Of the whole state, as its filter sums it up.
    #[getter]
    fn belief(&self) -> Gaussian { Gaussian(self.of.belief.clone()) }
    #[getter]
    fn started(&self) -> f64 { seconds(self.of.started) }
    #[getter]
    fn seen(&self) -> f64 { seconds(self.of.seen) }
    #[getter]
    fn evidence(&self) -> f64 { self.of.evidence }
}

/// The tracks as the Rust tracker keeps them, whatever its model and filter, and a copy of each
/// for Python to look at.
#[pyclass(frozen, module = "thunderjaw.tracking")]
pub struct Tracks {
    kept: Option<Arc<dyn Any + Send + Sync>>, // nothing before the first step
    list: Vec<Track>,
    time: Option<Time>,
}
#[pymethods]
impl Tracks {
    #[new]
    fn new() -> Self { Self { kept: None, list: vec![], time: None } }
    fn __len__(&self) -> usize { self.list.len() }
    fn __getitem__(&self, index: usize) -> PyResult<Track> {
        self.list.get(index).cloned().ok_or_else(|| pyo3::exceptions::PyIndexError::new_err("no such track"))
    }
    /// The confirmed ones, which is what is out there.
    #[getter]
    fn objects(&self) -> Vec<TrackedObject> {
        let sure = self.list.iter().filter(|track| track.of.status == TrackStatus::Confirmed);
        sure.map(|track| TrackedObject(track.of.object)).collect()
    }
    #[getter]
    fn time(&self) -> Option<f64> { self.time.map(seconds) }
}

// --- the tracker

/// A tracker whose model and filter are settled.
trait Follow: Send + Sync {
    fn step(&self, tracks: &Tracks, time: Time, seen: &[tj::Detection]) -> PyResult<(Tracks, Vec<TrackId>)>;
}

struct Fixed<P, F, const N: usize, const D: usize>(tt::Tracker<P, F, Solver>);

impl<P, F, const N: usize, const D: usize> Follow for Fixed<P, F, N, D>
where
    P: TargetModel<N, D> + Send + Sync,
    F: Filter<N> + Send + Sync,
    F::Belief: Send + Sync + 'static,
{
    fn step(&self, tracks: &Tracks, time: Time, seen: &[tj::Detection]) -> PyResult<(Tracks, Vec<TrackId>)> {
        let mut next = match &tracks.kept {
            None => tt::Tracks::new(),
            Some(kept) => kept.downcast_ref::<tt::Tracks<F::Belief>>().cloned().ok_or_else(|| {
                PyTypeError::new_err("these tracks come from a tracker with another model or filter")
            })?,
        };
        let ids = self.0.step(&mut next, time, seen).map_err(raise)?;
        let copy = |track: &tt::Track<F::Belief>| {
            let tt::Track { status, object, ref belief, started, seen, evidence } = *track;
            Track { of: tt::Track { status, object, belief: self.0.filter.summary(belief).into(), started, seen, evidence } }
        };
        let list = next.iter().map(copy).collect();
        Ok((Tracks { list, time: next.time(), kept: Some(Arc::new(next)) }, ids))
    }
}

#[pyclass(frozen, module = "thunderjaw.tracking")]
pub struct Tracker(Box<dyn Follow>);
#[pymethods]
impl Tracker {
    #[new]
    #[pyo3(signature = (model, *, filter = None, solver = None, gate = 0.999, detects = 0.9, clutter = 1e-3, speed = 3.0, confirm = 1e5, drop = 5e-3, forget = 1.0))]
    #[allow(clippy::too_many_arguments)]
    fn new(
        model: &Bound<'_, PyAny>, filter: Option<&Bound<'_, PyAny>>, solver: Option<Solver>,
        gate: f64, detects: f64, clutter: f64, speed: f64, confirm: f64, drop: f64, forget: f64,
    ) -> PyResult<Self> {
        let forget = Duration::from_secs(forget);
        let settings = tt::Tracker { gate, detects, clutter, speed, confirm, drop, forget, ..tt::Tracker::new(()) };
        let settings = settings.with_solver(solver.unwrap_or(Solver::Hungarian));
        if let Ok(found) = model.cast::<ConstantVelocity>() {
            let ConstantVelocity { dimensions, wander } = *found.get();
            return match dimensions {
                2 => fit::<4, 2, _>(settings, tf::ConstantVelocity::<2> { wander }, filter),
                3 => fit::<6, 3, _>(settings, tf::ConstantVelocity::<3> { wander }, filter),
                _ => Err(PyValueError::new_err("a tracker works in 2 or 3 dimensions")),
            };
        }
        if let Ok(found) = model.cast::<ConstantAcceleration>() {
            let ConstantAcceleration { dimensions, wander } = *found.get();
            return match dimensions {
                2 => fit::<6, 2, _>(settings, tf::ConstantAcceleration::<2> { wander }, filter),
                3 => fit::<9, 3, _>(settings, tf::ConstantAcceleration::<3> { wander }, filter),
                _ => Err(PyValueError::new_err("a tracker works in 2 or 3 dimensions")),
            };
        }
        if let Ok(found) = model.cast::<CoordinatedTurn>() {
            return fit::<5, 2, _>(settings, found.get().0, filter);
        }
        Err(PyTypeError::new_err("a tracker takes ConstantVelocity, ConstantAcceleration or CoordinatedTurn"))
    }

    /// Gives the next tracks, and for each detection the number of the track it is in.
    fn step(&self, tracks: &Tracks, time: f64, detections: Vec<PyRef<'_, Detection>>) -> PyResult<(Tracks, Vec<u32>)> {
        let seen: Vec<_> = detections.iter().map(|detection| detection.0).collect();
        let (tracks, ids) = self.0.step(tracks, self::time(time), &seen)?;
        Ok((tracks, ids.into_iter().map(|id| id.0).collect()))
    }
}

/// One copy of the tracker is built for each model with each filter, fifteen in all.
fn fit<const N: usize, const D: usize, P>(settings: tt::Tracker<(), tf::Ekf, Solver>, model: P, filter: Option<&Bound<'_, PyAny>>) -> PyResult<Tracker>
where
    P: TargetModel<N, D> + Send + Sync + 'static,
{
    let tt::Tracker { solver, gate, detects, clutter, speed, confirm, drop, forget, .. } = settings;
    let tracker = tt::Tracker { model, filter: tf::Ekf, solver, gate, detects, clutter, speed, confirm, drop, forget };
    let Some(filter) = filter else {
        return Ok(Tracker(Box::new(Fixed::<_, _, N, D>(tracker))));
    };
    if filter.cast::<Ekf>().is_ok() {
        return Ok(Tracker(Box::new(Fixed::<_, _, N, D>(tracker))));
    }
    if let Ok(found) = filter.cast::<Ukf>() {
        return Ok(Tracker(Box::new(Fixed::<_, _, N, D>(tracker.with_filter(found.get().0)))));
    }
    if let Ok(found) = filter.cast::<ParticleFilter>() {
        return Ok(Tracker(Box::new(Fixed::<_, _, N, D>(tracker.with_filter(found.get().0)))));
    }
    Err(PyTypeError::new_err("a tracker takes Ekf, Ukf or ParticleFilter"))
}

// --- assignment

#[derive(Clone, Copy)]
enum Solver { Hungarian, Greedy }
impl Assignment for Solver {
    fn solve(&self, costs: &Costs) -> Vec<Option<usize>> {
        match self {
            Self::Hungarian => tt::Hungarian.solve(costs),
            Self::Greedy => tt::Greedy.solve(costs),
        }
    }
}
impl<'a, 'py> FromPyObject<'a, 'py> for Solver {
    type Error = PyErr;
    fn extract(given: Borrowed<'a, 'py, PyAny>) -> PyResult<Self> {
        if given.cast::<Hungarian>().is_ok() {
            Ok(Self::Hungarian)
        } else if given.cast::<Greedy>().is_ok() {
            Ok(Self::Greedy)
        } else {
            Err(PyTypeError::new_err("a tracker takes Hungarian or Greedy"))
        }
    }
}

type Pairs<'py> = (Bound<'py, PyArray1<i64>>, Bound<'py, PyArray1<i64>>);

/// The rows and the columns of the pairs, so that `costs[rows, columns]` is what they cost.
/// Infinity forbids a pair. SciPy's `linear_sum_assignment` answers the same way.
fn solve<'py>(py: Python<'py>, solver: Solver, costs: &ArrayLike<'_>, skip: Option<f64>) -> PyResult<Pairs<'py>> {
    let given = convert::matrix(costs)?;
    let mut costs = Costs::new(given.nrows(), given.ncols(), |row, column| given[(row, column)]);
    costs.skip = skip;
    let columns = solver.solve(&costs);
    let pairs = columns.iter().enumerate().filter_map(|(row, column)| Some((row as i64, (*column)? as i64)));
    let (rows, columns): (Vec<_>, Vec<_>) = pairs.unzip();
    Ok((rows.to_pyarray(py), columns.to_pyarray(py)))
}

macro_rules! solver {
    ($($name:ident)*) => { $(
        #[pyclass(frozen, module = "thunderjaw.tracking")]
        pub struct $name;
        #[pymethods]
        impl $name {
            #[new]
            fn new() -> Self { Self }
            #[pyo3(signature = (costs, *, skip = None))]
            fn solve<'py>(&self, py: Python<'py>, costs: ArrayLike<'_>, skip: Option<f64>) -> PyResult<Pairs<'py>> {
                solve(py, Solver::$name, &costs, skip)
            }
        }
    )* };
}
solver!(Hungarian Greedy);

#[pyfunction]
fn gate(share: f64, numbers: usize) -> PyResult<f64> {
    match (share, numbers) {
        (0.0..1.0, 1..=15) => Ok(tt::gate(share, numbers)),
        _ => Err(PyValueError::new_err("share must be between 0 and 1, and numbers from 1 to 15")),
    }
}

// --- how well it did

/// Adds up over a run, so unlike a filter's belief it changes in place.
#[pyclass(frozen, module = "thunderjaw.tracking")]
pub struct Score(Mutex<tt::Score>);
#[pymethods]
impl Score {
    #[new]
    #[pyo3(signature = (within = 1.0))]
    fn new(within: f64) -> Self { Self(Mutex::new(tt::Score::new(within))) }

    /// `truth` maps a number for each target to its true place.
    fn add(&self, truth: BTreeMap<u32, [f64; 3]>, objects: Vec<PyRef<'_, TrackedObject>>) {
        let truth: Vec<_> = truth.into_iter().map(|(target, place)| (target, place.into())).collect();
        self.0.lock().unwrap().add(&truth, objects.iter().map(|object| &object.0));
    }
    #[getter]
    fn found(&self) -> u64 { self.0.lock().unwrap().found }
    #[getter]
    fn missed(&self) -> u64 { self.0.lock().unwrap().missed }
    #[getter]
    fn ghosts(&self) -> u64 { self.0.lock().unwrap().ghosts }
    #[getter]
    fn swaps(&self) -> u64 { self.0.lock().unwrap().swaps }
    #[getter]
    fn error(&self) -> f64 { self.0.lock().unwrap().error() }
}
