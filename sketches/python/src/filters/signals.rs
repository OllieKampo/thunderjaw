use super::raise;
use crate::convert::{self, ArrayLike, Placed};
use crate::core::Transform3;
use crate::sensors::ImuSample;
use numpy::{PyArray1, ToPyArray};
use pyo3::{exceptions::PyValueError, prelude::*};
use thunderjaw_core::{Duration, Transform3 as Pose, Vector3};
use thunderjaw_filters as tf;
/// A number in and a number out, or an array in and an array out.
#[derive(FromPyObject)]
enum Signal<'py> {
    Number(f64),
    Array(ArrayLike<'py>),
}

impl Signal<'_> {
    fn values(&self) -> PyResult<Vec<f64>> {
        match self {
            Self::Number(number) => Ok(vec![*number]),
            Self::Array(array) => Ok(convert::vector(array)?.as_slice().to_vec()),
        }
    }
    fn like<'py>(&self, py: Python<'py>, values: Vec<f64>) -> PyResult<Bound<'py, PyAny>> {
        Ok(match self {
            Self::Number(_) => values[0].into_pyobject(py)?.into_any(),
            Self::Array(_) => convert::array1(py, values).into_any(),
        })
    }
}

/// Runs a filter of single numbers over every one of them.
fn each<'py>(
    py: Python<'py>,
    old: Option<Signal<'py>>,
    given: &Signal<'py>,
    mut step: impl FnMut(&mut Option<f64>, usize, f64) -> tf::Result<f64>,
) -> PyResult<Bound<'py, PyAny>> {
    let given_values = given.values()?;
    let old = old.map(|old| old.values()).transpose()?;
    if old.as_ref().is_some_and(|old| old.len() != given_values.len()) {
        return Err(PyValueError::new_err("the reading is not as long as the last one"));
    }
    let next = given_values.iter().enumerate().map(|(i, value)| step(&mut old.as_ref().map(|old| old[i]), i, *value));
    given.like(py, next.collect::<tf::Result<_>>().map_err(raise)?)
}

#[pyclass(frozen, eq, module = "thunderjaw.filters")]
#[derive(Clone, PartialEq)]
pub struct LowPass(tf::LowPass);
#[pymethods]
impl LowPass {
    #[new]
    #[pyo3(signature = (*, cutoff))]
    fn new(cutoff: f64) -> Self { Self(tf::LowPass { cutoff }) }
    fn step<'py>(&self, py: Python<'py>, smooth: Option<Signal<'py>>, reading: Signal<'py>, dt: f64) -> PyResult<Bound<'py, PyAny>> {
        each(py, smooth, &reading, |old, _, value| self.0.step(old, value, Duration::from_secs(dt)))
    }
}

#[pyclass(frozen, eq, module = "thunderjaw.filters")]
#[derive(Clone, PartialEq)]
pub struct Complementary(tf::Complementary);
#[pymethods]
impl Complementary {
    #[new]
    #[pyo3(signature = (*, crossover))]
    fn new(crossover: f64) -> Self { Self(tf::Complementary { crossover }) }
    fn step<'py>(&self, py: Python<'py>, value: Option<Signal<'py>>, rate: Signal<'py>, reading: Signal<'py>, dt: f64) -> PyResult<Bound<'py, PyAny>> {
        let rates = rate.values()?;
        if rates.len() != reading.values()?.len() {
            return Err(PyValueError::new_err("the rate is not as long as the reading"));
        }
        each(py, value, &reading, |old, i, value| self.0.step(old, rates[i], value, Duration::from_secs(dt)))
    }
    fn step_angle(&self, value: Option<f64>, rate: f64, reading: f64, dt: f64) -> PyResult<f64> {
        let mut value = value;
        self.0.step_angle(&mut value, rate, reading, Duration::from_secs(dt)).map_err(raise)
    }
}

#[pyclass(frozen, eq, module = "thunderjaw.filters")]
#[derive(Clone, PartialEq)]
pub struct Attitude(tf::Attitude);
#[pymethods]
impl Attitude {
    /// Only the pose's rotation is used.
    #[new]
    #[pyo3(signature = (pose = None))]
    fn new(pose: Option<Placed>) -> Self {
        let pose = pose.map_or(Pose::identity(), |pose| pose.0);
        Self(tf::Attitude { rotation: pose.rotation, ..Default::default() })
    }
    /// With its middle at the origin.
    #[getter]
    fn pose(&self) -> Transform3 { Transform3(Pose::new(self.0.rotation, Vector3::zeros())) }
    #[getter]
    fn gyro_bias<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> { self.0.gyro_bias.as_slice().to_pyarray(py) }
}

#[pyclass(frozen, eq, module = "thunderjaw.filters")]
#[derive(Clone, PartialEq)]
pub struct ComplementaryAttitude(tf::ComplementaryAttitude);
#[pymethods]
impl ComplementaryAttitude {
    #[new]
    #[pyo3(signature = (*, settle = 5.0, tolerance = 1.0))]
    fn new(settle: f64, tolerance: f64) -> Self { Self(tf::ComplementaryAttitude { settle, tolerance }) }
    #[pyo3(signature = (attitude, reading, dt, heading = None))]
    fn step(&self, attitude: &Attitude, reading: &ImuSample, dt: f64, heading: Option<f64>) -> PyResult<Attitude> {
        let mut next = attitude.0;
        self.0.step(&mut next, &reading.0, heading, Duration::from_secs(dt)).map_err(raise)?;
        Ok(Attitude(next))
    }
}

/// Which way a body faces while it stands still, from its accelerometer and a heading.
#[pyfunction]
#[pyo3(signature = (acceleration, heading = 0.0))]
pub fn level(acceleration: ArrayLike<'_>, heading: f64) -> PyResult<Attitude> {
    let rotation = tf::level(&convert::vector3(&acceleration)?, heading);
    Ok(Attitude(tf::Attitude { rotation, ..Default::default() }))
}
