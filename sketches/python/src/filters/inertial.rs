//! The error-state filter. Python gets it with the ready-made `Navigation` state.
use super::{Array1, Array2, Innovation, raise};
use crate::convert::{self, ArrayLike, Placed};
use crate::core::Transform3;
use crate::sensors::{ImuSample, Odometry, PositionFix};
use numpy::ToPyArray;
use pyo3::{exceptions::PyTypeError, prelude::*};
use thunderjaw_core::{Duration, ImuNoise as Noise, Vector};
use thunderjaw_filters::error_state::{self, MeasurementModel};
use thunderjaw_filters::{self as tf, dynamic};
#[pyclass(frozen, eq, module = "thunderjaw.filters")]
#[derive(Clone, PartialEq)]
pub struct Navigation(tf::Navigation);
#[pymethods]
impl Navigation {
    #[new]
    #[pyo3(signature = (pose, velocity, gyro_bias = None, accelerometer_bias = None))]
    fn new(pose: Placed, velocity: ArrayLike<'_>, gyro_bias: Option<ArrayLike<'_>>, accelerometer_bias: Option<ArrayLike<'_>>) -> PyResult<Self> {
        let or_zero = |bias: Option<ArrayLike<'_>>| bias.map_or(Ok(Default::default()), |bias| convert::vector3(&bias));
        let (gyro_bias, accelerometer_bias) = (or_zero(gyro_bias)?, or_zero(accelerometer_bias)?);
        Ok(Self(tf::Navigation { pose: pose.0, velocity: convert::vector3(&velocity)?, gyro_bias, accelerometer_bias }))
    }
    #[getter]
    fn pose(&self) -> Transform3 { Transform3(self.0.pose) }
    #[getter]
    fn velocity<'py>(&self, py: Python<'py>) -> Array1<'py> { self.0.velocity.as_slice().to_pyarray(py) }
    #[getter]
    fn gyro_bias<'py>(&self, py: Python<'py>) -> Array1<'py> { self.0.gyro_bias.as_slice().to_pyarray(py) }
    #[getter]
    fn accelerometer_bias<'py>(&self, py: Python<'py>) -> Array1<'py> { self.0.accelerometer_bias.as_slice().to_pyarray(py) }
    fn plus(&self, change: ArrayLike<'_>) -> PyResult<Self> { Ok(Self(error_state::State::plus(&self.0, &fifteen(&change)?))) }
    /// The fifteen numbers that take `other` to this one.
    fn minus<'py>(&self, py: Python<'py>, other: &Self) -> Array1<'py> { error_state::State::minus(&self.0, &other.0).as_slice().to_pyarray(py) }
}

fn fifteen(from: &ArrayLike<'_>) -> PyResult<Vector<f64, 15>> {
    let given = convert::vector(from)?;
    let wrong = |_| raise(tf::Error::WrongSize { what: "the change", expected: 15, found: given.len() });
    <[f64; 15]>::try_from(given.as_slice()).map(Vector::from).map_err(wrong)
}

#[pyclass(frozen, module = "thunderjaw.filters")]
pub struct NavigationBelief(error_state::Belief<tf::Navigation, 15>);
#[pymethods]
impl NavigationBelief {
    #[getter]
    fn state(&self) -> Navigation { Navigation(self.0.state) }
    #[getter]
    fn covariance<'py>(&self, py: Python<'py>) -> Array2<'py> { convert::array2(py, &self.0.covariance) }
    #[getter]
    fn deviations<'py>(&self, py: Python<'py>) -> Array1<'py> { self.0.covariance.diagonal().map(f64::sqrt).as_slice().to_pyarray(py) }
}

#[pyclass(frozen, eq, from_py_object, module = "thunderjaw.core")]
#[derive(Clone, PartialEq)]
pub struct ImuNoise(pub Noise);
#[pymethods]
impl ImuNoise {
    #[new]
    #[pyo3(signature = (*, density, bias_walk, start_bias))]
    fn new(density: f64, bias_walk: f64, start_bias: f64) -> Self { Self(Noise { density, bias_walk, start_bias }) }
}

#[pyclass(frozen, eq, module = "thunderjaw.filters")]
#[derive(Clone, PartialEq)]
pub struct Inertial(pub tf::Inertial);
#[pymethods]
impl Inertial {
    /// A small, cheap IMU unless told otherwise.
    #[new]
    #[pyo3(signature = (*, gyro = None, accelerometer = None))]
    fn new(gyro: Option<&ImuNoise>, accelerometer: Option<&ImuNoise>) -> Self {
        let small = tf::Inertial::default();
        Self(tf::Inertial { gyro: gyro.map_or(small.gyro, |n| n.0), accelerometer: accelerometer.map_or(small.accelerometer, |n| n.0) })
    }
    fn at_rest(&self, reading: &ImuSample, place: &PositionFix, heading: f64, deviation: f64) -> NavigationBelief {
        NavigationBelief(self.0.at_rest(&reading.0, &place.0, heading, deviation))
    }
}

type Read<'py, S> = (S, Array1<'py>);

#[pyclass(frozen, module = "thunderjaw.filters")]
pub struct Antenna(tf::Antenna);
#[pymethods]
impl Antenna {
    #[staticmethod]
    #[pyo3(signature = (fix, arm = [0.0; 3]))]
    fn of<'py>(py: Python<'py>, fix: &PositionFix, arm: [f64; 3]) -> Read<'py, Self> {
        let (model, reading) = tf::Antenna::of(&fix.0, arm.into());
        (Self(model), reading.as_slice().to_pyarray(py))
    }
}

#[pyclass(frozen, module = "thunderjaw.filters")]
pub struct BodyVelocity(tf::BodyVelocity);
#[pymethods]
impl BodyVelocity {
    #[staticmethod]
    fn of<'py>(py: Python<'py>, wheels: &Odometry) -> Read<'py, Self> {
        let (model, reading) = tf::BodyVelocity::of(&wheels.0);
        (Self(model), reading.as_slice().to_pyarray(py))
    }
}

#[pyclass(frozen, module = "thunderjaw.filters")]
pub struct Heading(tf::Heading);
#[pymethods]
impl Heading {
    #[new]
    fn new(deviation: f64) -> Self { Self(tf::Heading { deviation }) }
}

#[pyclass(frozen, module = "thunderjaw.filters")]
pub struct ErrorStateEkf(tf::ErrorStateEkf);

/// The sizes are known here, so the fixed form does the work and only the answer is loosened.
fn update<const M: usize>(belief: &NavigationBelief, sensor: &impl MeasurementModel<tf::Navigation, 15, M>, reading: &ArrayLike<'_>) -> PyResult<(NavigationBelief, Innovation)> {
    let given = convert::vector(reading)?;
    let wrong = |_| raise(tf::Error::WrongSize { what: "the reading", expected: M, found: given.len() });
    let reading = <[f64; M]>::try_from(given.as_slice()).map(Vector::from).map_err(wrong)?;
    let mut next = belief.0;
    let told = tf::ErrorStateEkf.update(&mut next, sensor, &reading).map_err(raise)?;
    Ok((NavigationBelief(next), Innovation(dynamic::Innovation::from(told))))
}

#[pymethods]
impl ErrorStateEkf {
    #[new]
    fn new() -> Self { Self(tf::ErrorStateEkf) }

    #[pyo3(signature = (belief, model, dt, control))]
    fn predict(&self, belief: &NavigationBelief, model: &Inertial, dt: f64, control: &ImuSample) -> PyResult<NavigationBelief> {
        let mut next = belief.0;
        self.0.predict(&mut next, &model.0, &control.0, Duration::from_secs(dt)).map_err(raise)?;
        Ok(NavigationBelief(next))
    }

    fn update(&self, belief: &NavigationBelief, sensor: &Bound<'_, PyAny>, reading: ArrayLike<'_>) -> PyResult<(NavigationBelief, Innovation)> {
        if let Ok(antenna) = sensor.cast::<Antenna>() {
            return update(belief, &antenna.get().0, &reading);
        }
        if let Ok(wheels) = sensor.cast::<BodyVelocity>() {
            return update(belief, &wheels.get().0, &reading);
        }
        if let Ok(heading) = sensor.cast::<Heading>() {
            return update(belief, &heading.get().0, &reading);
        }
        Err(PyTypeError::new_err("the error-state filter takes Antenna, BodyVelocity and Heading"))
    }
}
