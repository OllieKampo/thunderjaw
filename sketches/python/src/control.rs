//! `thunderjaw.control`. A step gives back the push and what to remember until the next one.
use crate::convert::{ArrayLike, Placed, array1, array2, matrix, vector};
use crate::core::Path;
use crate::sim::{VelocityCommand, lock};
use nalgebra::{DMatrix, DVector};
use numpy::{PyArray1, PyArray2};
use pyo3::{exceptions::PyValueError, prelude::*};
use std::sync::Mutex;
use thunderjaw_control::{self as tc, Tracker, dynamic};
use thunderjaw_core::{Angles, Duration};

/// What Python finds in this area.
#[pymodule(name = "control")]
pub mod area {
    #[pymodule_export]
    use super::{Following, Lqr, Pid, PidState, PurePursuit, Stanley, linear_around, linear_from_rates, price};
}

fn raise(error: tc::Error) -> PyErr { PyValueError::new_err(error.to_string()) }

fn places(places: &[usize]) -> PyResult<Angles> {
    match places.iter().find(|place| **place >= 64) {
        Some(_) => Err(PyValueError::new_err("only the first 64 numbers can be angles")),
        None => Ok(Angles::at(places)),
    }
}

#[pyclass(frozen, eq, module = "thunderjaw.control")]
#[derive(Clone, PartialEq)]
struct Pid(tc::Pid);

/// What a loop remembers. `None` stands for a loop that has not begun.
#[pyclass(frozen, eq, module = "thunderjaw.control")]
#[derive(Clone, PartialEq)]
struct PidState(tc::PidState);

#[pymethods]
impl PidState {
    #[getter]
    fn integral(&self) -> f64 { self.0.integral }
}

#[pymethods]
impl Pid {
    #[new]
    #[pyo3(signature = (p, i = 0.0, d = 0.0, *, limits = [f64::NEG_INFINITY, f64::INFINITY], smoothing = 0.0, angle = false))]
    fn new(p: f64, i: f64, d: f64, limits: [f64; 2], smoothing: f64, angle: bool) -> PyResult<Self> {
        if limits[0] > limits[1] || limits[0].is_nan() || limits[1].is_nan() { return Err(PyValueError::new_err("the first limit must be the lower one")) }
        Ok(Self(tc::Pid { p, i, d, limits, smoothing, angle }))
    }

    /// `known` is a push that is known to be needed, such as the one that carries a weight.
    #[pyo3(signature = (state, target, measured, dt, *, known = 0.0))]
    fn step(&self, state: Option<&PidState>, target: f64, measured: f64, dt: f64, known: f64) -> PyResult<(f64, PidState)> {
        let mut state = state.map(|state| state.0).unwrap_or_default();
        let push = self.0.step_on(&mut state, target, measured, known, Duration::from_secs(dt)).map_err(raise)?;
        Ok((push, PidState(state)))
    }
}

/// `off` and `effort` are matrices of prices, or `price` makes them.
#[pyclass(frozen, module = "thunderjaw.control")]
struct Lqr(dynamic::Lqr);

#[pymethods]
impl Lqr {
    #[new]
    #[pyo3(signature = (a, b, off, effort, *, angles = vec![]))]
    fn new(a: ArrayLike<'_>, b: ArrayLike<'_>, off: ArrayLike<'_>, effort: ArrayLike<'_>, angles: Vec<usize>) -> PyResult<Self> {
        let made = dynamic::Lqr::new(&matrix(&a)?, &matrix(&b)?, &matrix(&off)?, &matrix(&effort)?, places(&angles)?);
        Ok(Self(made.map_err(raise)?))
    }
    #[getter]
    fn gain<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray2<f64>> { array2(py, &self.0.gain) }

    /// Without a target it holds the state at zero.
    #[pyo3(signature = (state, target = None))]
    fn push<'py>(&self, py: Python<'py>, state: ArrayLike<'py>, target: Option<ArrayLike<'py>>) -> PyResult<Bound<'py, PyArray1<f64>>> {
        let state = vector(&state)?;
        let target = target.map_or(Ok(DVector::zeros(state.len())), |target| vector(&target))?;
        Ok(array1(py, self.0.push(&state, &target).map_err(raise)?.as_slice().to_vec()))
    }
}

type Pair<'py> = (Bound<'py, PyArray2<f64>>, Bound<'py, PyArray2<f64>>);

fn pair<'py>(py: Python<'py>, (a, b): (DMatrix<f64>, DMatrix<f64>)) -> Pair<'py> { (array2(py, &a), array2(py, &b)) }

/// A and B of any `next(state, push)` that gives the state one step later.
#[pyfunction]
#[pyo3(signature = (next, state, push, *, angles = vec![]))]
fn linear_around<'py>(py: Python<'py>, next: &Bound<'py, PyAny>, state: ArrayLike<'py>, push: ArrayLike<'py>, angles: Vec<usize>) -> PyResult<Pair<'py>> {
    let array = |numbers: &DVector<f64>| array1(py, numbers.as_slice().to_vec());
    let made = dynamic::around(|x, u| {
        let later = vector(&next.call1((array(x), array(u)))?.extract()?)?;
        if later.len() == x.len() { Ok(later) } else { Err(raise(tc::Error::WrongSize)) }
    }, &vector(&state)?, &vector(&push)?, places(&angles)?);
    Ok(pair(py, made?))
}

/// A and B of one step from the A and B of a textbook, which give the rate of change.
#[pyfunction]
fn linear_from_rates<'py>(py: Python<'py>, a: ArrayLike<'py>, b: ArrayLike<'py>, dt: f64) -> PyResult<Pair<'py>> {
    let made = dynamic::from_rates(&matrix(&a)?, &matrix(&b)?, Duration::from_secs(dt));
    Ok(pair(py, made.map_err(raise)?))
}

/// Prices that call it equally bad when each number is off by its own `much`.
#[pyfunction]
fn price<'py>(py: Python<'py>, much: ArrayLike<'py>) -> PyResult<Bound<'py, PyArray2<f64>>> {
    Ok(array2(py, &DMatrix::from_diagonal(&vector(&much)?.map(|much| 1.0 / (much * much)))))
}

/// A path that is being driven, and how far along it the robot is.
#[pyclass(frozen, module = "thunderjaw.control")]
pub struct Following(Mutex<tc::Following>);

#[pymethods]
impl Following {
    #[new]
    fn new(path: &Path) -> PyResult<Self> { Ok(Self(Mutex::new(tc::Following::new(path.0.clone()).map_err(raise)?))) }
    #[getter]
    fn done(&self) -> f64 { lock(&self.0).done() }
    #[getter]
    fn left(&self) -> f64 { lock(&self.0).left() }
    #[getter]
    fn off(&self) -> f64 { lock(&self.0).off() }
}

fn step(tracker: &impl Tracker, way: &Following, pose: Placed, dt: f64) -> PyResult<VelocityCommand> {
    tracker.step(&mut lock(&way.0), &pose.0, Duration::from_secs(dt)).map(VelocityCommand).map_err(raise)
}

#[pyclass(frozen, eq, module = "thunderjaw.control")]
#[derive(Clone, PartialEq)]
pub struct PurePursuit(pub tc::PurePursuit);

#[pymethods]
impl PurePursuit {
    /// `spin=None` is for a car, which cannot turn on the spot.
    #[new]
    #[pyo3(signature = (*, ahead = 0.5, least = 0.2, spin = 1.5, delay = 0.0))]
    fn new(ahead: f64, least: f64, spin: Option<f64>, delay: f64) -> Self { Self(tc::PurePursuit { ahead, least, spin, delay }) }
    fn step(&self, way: &Following, pose: Placed, dt: f64) -> PyResult<VelocityCommand> { step(&self.0, way, pose, dt) }
}

#[pyclass(frozen, eq, module = "thunderjaw.control")]
#[derive(Clone, PartialEq)]
pub struct Stanley(pub tc::Stanley);

#[pymethods]
impl Stanley {
    #[new]
    #[pyo3(signature = (*, wheel_base = 0.5, max_steer = 0.6, gain = 2.0, soft = 0.3, delay = 0.0))]
    fn new(wheel_base: f64, max_steer: f64, gain: f64, soft: f64, delay: f64) -> Self {
        Self(tc::Stanley { wheel_base, max_steer, gain, soft, delay })
    }
    fn step(&self, way: &Following, pose: Placed, dt: f64) -> PyResult<VelocityCommand> { step(&self.0, way, pose, dt) }
}
