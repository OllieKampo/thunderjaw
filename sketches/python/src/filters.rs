use crate::convert::{self, ArrayLike, Placed};
use crate::sensors::{Odometry, PositionFix, RangeBearing};
use nalgebra::{DMatrix, DVector};
use numpy::{PyArray1, PyArray2, ToPyArray};
use pyo3::{exceptions::PyTypeError, exceptions::PyValueError, prelude::*, types::PyTuple};
use thunderjaw_core::{Duration, Matrix, Point2, Transform2};
use thunderjaw_filters::dynamic::{self, Filter, FixedMotion, FixedSensor};
use thunderjaw_filters::{self as tf, Angles, Error};

pub mod inertial;
pub mod particles;
mod signals;

/// What Python finds in this area.
#[pymodule(name = "filters")]
pub mod area {
    #[pymodule_export]
    use super::{BodySpeed, ConstantAcceleration, ConstantVelocity, CoordinatedTurn, DeadReckoning, Ekf, Gaussian, Innovation, KalmanFilter, Landmark, MeasurementModel, MotionModel, Position, TurnRate, Ukf, Unicycle};
    #[pymodule_export]
    use super::inertial::{Antenna, BodyVelocity, ErrorStateEkf, Heading, ImuNoise, Inertial, Navigation, NavigationBelief};
    #[pymodule_export]
    use super::particles::{ParticleFilter, Particles};
    #[pymodule_export]
    use super::signals::{Attitude, Complementary, ComplementaryAttitude, LowPass, level};
}

type Array1<'py> = Bound<'py, PyArray1<f64>>;
type Array2<'py> = Bound<'py, PyArray2<f64>>;

pub fn raise(error: Error) -> PyErr {
    match error {
        Error::Outside(error) => convert::outside(error),
        other => PyValueError::new_err(other.to_string()),
    }
}

// --- the belief

#[pyclass(frozen, module = "thunderjaw.filters")]
pub struct Gaussian(pub dynamic::Gaussian);
#[pymethods]
impl Gaussian {
    #[new]
    fn new(mean: ArrayLike<'_>, covariance: ArrayLike<'_>) -> PyResult<Self> {
        dynamic::Gaussian::new(convert::vector(&mean)?, convert::matrix(&covariance)?).map(Self).map_err(raise)
    }
    #[getter]
    fn mean<'py>(&self, py: Python<'py>) -> Array1<'py> { self.0.mean.as_slice().to_pyarray(py) }
    #[getter]
    fn covariance<'py>(&self, py: Python<'py>) -> Array2<'py> { convert::array2(py, &self.0.covariance) }
    /// How unsure each number is, on its own.
    #[getter]
    fn deviations<'py>(&self, py: Python<'py>) -> Array1<'py> {
        convert::array1(py, self.0.covariance.diagonal().iter().map(|v| v.sqrt()).collect())
    }
}

#[pyclass(frozen, module = "thunderjaw.filters")]
pub struct Innovation(dynamic::Innovation);
#[pymethods]
impl Innovation {
    /// Compares a reading with what was expected, without taking it in.
    #[new]
    #[pyo3(signature = (expected, reading, angles = vec![]))]
    fn new(expected: &Gaussian, reading: ArrayLike<'_>, angles: Vec<usize>) -> PyResult<Self> {
        let angles = places(&angles)?;
        dynamic::Innovation::new(&expected.0, &convert::vector(&reading)?, angles).map(Self).map_err(raise)
    }
    #[getter]
    fn difference<'py>(&self, py: Python<'py>) -> Array1<'py> { self.0.difference.as_slice().to_pyarray(py) }
    #[getter]
    fn covariance<'py>(&self, py: Python<'py>) -> Array2<'py> { convert::array2(py, &self.0.covariance) }
    #[getter]
    fn distance_squared(&self) -> f64 { self.0.distance_squared }
    #[getter]
    fn log_likelihood(&self) -> f64 { self.0.log_likelihood }
}

// --- the filters

#[pyclass(frozen, module = "thunderjaw.filters")]
pub struct KalmanFilter(tf::KalmanFilter);
#[pyclass(frozen, module = "thunderjaw.filters")]
pub struct Ekf(pub tf::Ekf);
#[pyclass(frozen, module = "thunderjaw.filters")]
pub struct Ukf(pub tf::Ukf);

/// The three filters differ only in how they are made. A belief goes in and a new one comes out.
macro_rules! filter {
    ($name:ident, $($new:tt)*) => {
        #[pymethods]
        impl $name {
            $($new)*

            #[pyo3(signature = (guess, angles = vec![]))]
            fn start(&self, guess: &Gaussian, angles: Vec<usize>) -> PyResult<Gaussian> {
                self.0.start(&guess.0, places(&angles)?).map(Gaussian).map_err(raise)
            }

            /// The belief itself, which is one best guess already.
            fn summary(&self, belief: &Gaussian) -> Gaussian { Gaussian(belief.0.clone()) }

            #[pyo3(signature = (belief, model, dt, control = None))]
            fn predict(&self, belief: &Gaussian, model: &Bound<'_, PyAny>, dt: f64, control: Option<&Bound<'_, PyAny>>) -> PyResult<Gaussian> {
                let mut next = belief.0.clone();
                let model = motion(model, control)?;
                self.0.predict(&mut next, &*model, &(), Duration::from_secs(dt)).map_err(raise)?;
                Ok(Gaussian(next))
            }

            fn expect(&self, belief: &Gaussian, sensor: &Bound<'_, PyAny>) -> PyResult<Gaussian> {
                self.0.expect(&belief.0, &*measurement(sensor)?).map(Gaussian).map_err(raise)
            }

            fn update(&self, belief: &Gaussian, sensor: &Bound<'_, PyAny>, reading: ArrayLike<'_>) -> PyResult<(Gaussian, Innovation)> {
                let mut next = belief.0.clone();
                let told = self.0.update(&mut next, &*measurement(sensor)?, &convert::vector(&reading)?);
                Ok((Gaussian(next), Innovation(told.map_err(raise)?)))
            }
        }
    };
}
filter!(KalmanFilter, #[new] fn new() -> Self { Self(tf::KalmanFilter) });
filter!(Ekf, #[new] fn new() -> Self { Self(tf::Ekf) });
filter!(Ukf,
    #[new]
    #[pyo3(signature = (*, reach = std::f64::consts::SQRT_2))]
    fn new(reach: f64) -> Self { Self(tf::Ukf { reach }) }
);

// --- the ready-made models

macro_rules! straight {
    ($($name:ident)*) => { $(
        #[pyclass(frozen, eq, module = "thunderjaw.filters")]
        #[derive(Clone, PartialEq)]
        pub struct $name { pub dimensions: usize, pub wander: f64 }
        #[pymethods]
        impl $name {
            #[new]
            #[pyo3(signature = (dimensions, *, wander))]
            fn new(dimensions: usize, wander: f64) -> PyResult<Self> {
                match dimensions {
                    1..=3 => Ok(Self { dimensions, wander }),
                    _ => Err(PyValueError::new_err("dimensions must be 1, 2 or 3")),
                }
            }
        }
    )* };
}
straight!(ConstantVelocity ConstantAcceleration);

#[pyclass(frozen, eq, module = "thunderjaw.filters")]
#[derive(Clone, PartialEq)]
pub struct CoordinatedTurn(pub tf::CoordinatedTurn);
#[pymethods]
impl CoordinatedTurn {
    #[new]
    #[pyo3(signature = (*, wander, turn_wander))]
    fn new(wander: f64, turn_wander: f64) -> Self { Self(tf::CoordinatedTurn { wander, turn_wander }) }
}

#[pyclass(frozen, eq, module = "thunderjaw.filters")]
#[derive(Clone, PartialEq)]
pub struct Unicycle(tf::Unicycle);
#[pymethods]
impl Unicycle {
    #[new]
    #[pyo3(signature = (*, speed_wander = 1.0, turn_wander = 2.0))]
    fn new(speed_wander: f64, turn_wander: f64) -> Self { Self(tf::Unicycle { speed_wander, turn_wander }) }
    #[classattr]
    fn angles() -> (usize,) { (2,) }
}

#[pyclass(frozen, eq, module = "thunderjaw.filters")]
#[derive(Clone, PartialEq)]
pub struct DeadReckoning(pub tf::DeadReckoning);
#[pymethods]
impl DeadReckoning {
    #[new]
    #[pyo3(signature = (*, doubt = 1.0))]
    fn new(doubt: f64) -> Self { Self(tf::DeadReckoning { doubt }) }
    #[classattr]
    fn angles() -> (usize,) { (2,) }
}

/// A sensor's model and what it read, ready for `update(belief, *...)`.
type Read<'py, S> = (S, Array1<'py>);

#[pyclass(frozen, module = "thunderjaw.filters")]
pub struct Position(DMatrix<f64>);
#[pymethods]
impl Position {
    #[new]
    fn new(covariance: ArrayLike<'_>) -> PyResult<Self> {
        let covariance = convert::matrix(&covariance)?;
        match covariance.shape() {
            (1, 1) | (2, 2) | (3, 3) => Ok(Self(covariance)),
            shape => Err(PyValueError::new_err(format!("expected 1, 2 or 3 rows and as many columns, got {shape:?}"))),
        }
    }
    /// In the plane unless told otherwise.
    #[staticmethod]
    #[pyo3(signature = (fix, dimensions = 2))]
    fn of<'py>(py: Python<'py>, fix: &PositionFix, dimensions: usize) -> PyResult<Read<'py, Self>> {
        if !(1..=3).contains(&dimensions) {
            return Err(PyValueError::new_err("dimensions must be 1, 2 or 3"));
        }
        let covariance = fix.0.covariance.view((0, 0), (dimensions, dimensions)).into_owned();
        Ok((Self(covariance), fix.0.position.coords.as_slice()[..dimensions].to_pyarray(py)))
    }
}

#[pyclass(frozen, eq, module = "thunderjaw.filters")]
#[derive(Clone, PartialEq)]
pub struct Landmark(tf::Landmark);
#[pymethods]
impl Landmark {
    #[new]
    #[pyo3(signature = (place, *, range_deviation, bearing_deviation, body_to_sensor = None))]
    fn new(place: [f64; 2], range_deviation: f64, bearing_deviation: f64, body_to_sensor: Option<Placed>) -> Self {
        let body_to_sensor = planar(body_to_sensor);
        Self(tf::Landmark { place: place.into(), body_to_sensor, range_deviation, bearing_deviation })
    }
    #[staticmethod]
    #[pyo3(signature = (heard, place, body_to_sensor = None))]
    fn of<'py>(py: Python<'py>, heard: &RangeBearing, place: [f64; 2], body_to_sensor: Option<Placed>) -> Read<'py, Self> {
        let (model, reading) = tf::Landmark::of(&heard.0, Point2::from(place), planar(body_to_sensor));
        (Self(model), reading.as_slice().to_pyarray(py))
    }
    #[classattr]
    fn angles() -> (usize,) { (1,) }
}

fn planar(body_to_sensor: Option<Placed>) -> Transform2 {
    body_to_sensor.map_or(Transform2::identity(), |at| at.0.to_planar())
}

#[pyclass(frozen, eq, module = "thunderjaw.filters")]
#[derive(Clone, PartialEq)]
pub struct BodySpeed(tf::BodySpeed);
#[pymethods]
impl BodySpeed {
    #[staticmethod]
    fn of<'py>(py: Python<'py>, wheels: &Odometry) -> Read<'py, Self> {
        let (model, reading) = tf::BodySpeed::of(&wheels.0);
        (Self(model), reading.as_slice().to_pyarray(py))
    }
}

#[pyclass(frozen, eq, module = "thunderjaw.filters")]
#[derive(Clone, PartialEq)]
pub struct TurnRate(tf::TurnRate);
#[pymethods]
impl TurnRate {
    #[new]
    fn new(deviation: f64) -> Self { Self(tf::TurnRate { deviation }) }
}

// --- models written in Python

/// The base class for a motion model written in Python. A subclass gives `predict` and
/// `process_noise`, and `jacobian` if it knows the slope.
#[pyclass(subclass, module = "thunderjaw.filters")]
pub struct MotionModel;
#[pymethods]
impl MotionModel {
    #[new]
    #[pyo3(signature = (*_args, **_kwargs))]
    fn new(_args: &Bound<'_, PyAny>, _kwargs: Option<&Bound<'_, PyAny>>) -> Self { Self }
    #[classattr]
    fn linear() -> bool { false }
    #[classattr]
    fn angles(py: Python<'_>) -> Bound<'_, PyTuple> { PyTuple::empty(py) }
}

/// And for a sensor's. A subclass gives `predict` and `noise`.
#[pyclass(subclass, module = "thunderjaw.filters")]
pub struct MeasurementModel;
#[pymethods]
impl MeasurementModel {
    #[new]
    #[pyo3(signature = (*_args, **_kwargs))]
    fn new(_args: &Bound<'_, PyAny>, _kwargs: Option<&Bound<'_, PyAny>>) -> Self { Self }
    #[classattr]
    fn linear() -> bool { false }
    #[classattr]
    fn angles(py: Python<'_>) -> Bound<'_, PyTuple> { PyTuple::empty(py) }
}

/// The Rust side of both: asks Python for every answer. Whether the model is linear and which
/// numbers are angles are asked once per call of the filter.
struct PythonModel<'a, 'py> {
    model: &'a Bound<'py, PyAny>,
    control: Option<&'a Bound<'py, PyAny>>,
    linear: bool,
    angles: Angles,
}

fn places(places: &[usize]) -> PyResult<Angles> {
    match places.iter().find(|place| **place >= 64) {
        Some(_) => Err(PyValueError::new_err("only the first 64 numbers can be angles")),
        None => Ok(Angles::at(places)),
    }
}

impl<'a, 'py> PythonModel<'a, 'py> {
    fn new(model: &'a Bound<'py, PyAny>, control: Option<&'a Bound<'py, PyAny>>) -> PyResult<Self> {
        let angles = places(&model.getattr("angles")?.extract::<Vec<usize>>()?)?;
        Ok(Self { model, control, linear: model.getattr("linear")?.extract()?, angles })
    }
    fn state(&self, state: &DVector<f64>) -> Array1<'py> { state.as_slice().to_pyarray(self.model.py()) }
}

fn vector(given: PyResult<Bound<'_, PyAny>>) -> tf::Result<DVector<f64>> {
    given.and_then(|given| convert::vector(&given.extract()?)).map_err(|e| Error::Outside(Box::new(e)))
}

fn matrix(given: PyResult<Bound<'_, PyAny>>) -> tf::Result<DMatrix<f64>> {
    given.and_then(|given| convert::matrix(&given.extract()?)).map_err(|e| Error::Outside(Box::new(e)))
}

impl dynamic::MotionModel for PythonModel<'_, '_> {
    type Control = ();

    fn predict(&self, state: &DVector<f64>, _: &(), dt: Duration) -> tf::Result<DVector<f64>> {
        vector(self.model.call_method1("predict", (self.state(state), self.control, dt.as_secs::<f64>())))
    }
    fn process_noise(&self, state: &DVector<f64>, _: &(), dt: Duration) -> tf::Result<DMatrix<f64>> {
        matrix(self.model.call_method1("process_noise", (self.state(state), self.control, dt.as_secs::<f64>())))
    }
    fn linear(&self) -> bool { self.linear }
    fn angles(&self) -> Angles { self.angles }
    fn jacobian(&self, state: &DVector<f64>, _: &(), dt: Duration) -> tf::Result<DMatrix<f64>> {
        if let Ok(slope) = self.model.getattr("jacobian") {
            return matrix(slope.call1((self.state(state), self.control, dt.as_secs::<f64>())));
        }
        dynamic::slope(state, self.angles, |x| dynamic::MotionModel::predict(self, x, &(), dt))
    }
}

impl dynamic::MeasurementModel for PythonModel<'_, '_> {
    fn predict(&self, state: &DVector<f64>) -> tf::Result<DVector<f64>> {
        vector(self.model.call_method1("predict", (self.state(state),)))
    }
    fn noise(&self) -> tf::Result<DMatrix<f64>> { matrix(self.model.call_method0("noise")) }
    fn linear(&self) -> bool { self.linear }
    fn angles(&self) -> Angles { self.angles }
    fn jacobian(&self, state: &DVector<f64>) -> tf::Result<DMatrix<f64>> {
        if let Ok(slope) = self.model.getattr("jacobian") {
            return matrix(slope.call1((self.state(state),)));
        }
        dynamic::slope(state, self.angles, |x| dynamic::MeasurementModel::predict(self, x))
    }
}

/// A model and the control that goes with it, so the filter needs to know about neither.
struct Driven<P: dynamic::MotionModel>(P, P::Control) where P::Control: Sized;

impl<P: dynamic::MotionModel> dynamic::MotionModel for Driven<P> where P::Control: Sized {
    type Control = ();
    fn predict(&self, state: &DVector<f64>, _: &(), dt: Duration) -> tf::Result<DVector<f64>> { self.0.predict(state, &self.1, dt) }
    fn process_noise(&self, state: &DVector<f64>, _: &(), dt: Duration) -> tf::Result<DMatrix<f64>> { self.0.process_noise(state, &self.1, dt) }
    fn linear(&self) -> bool { self.0.linear() }
    fn angles(&self) -> Angles { self.0.angles() }
    fn jacobian(&self, state: &DVector<f64>, _: &(), dt: Duration) -> tf::Result<DMatrix<f64>> { self.0.jacobian(state, &self.1, dt) }
}

type Motion<'a> = Box<dyn dynamic::MotionModel<Control = ()> + 'a>;
type Measurement<'a> = Box<dyn dynamic::MeasurementModel + 'a>;

/// Whichever motion model this is.
fn motion<'a>(model: &'a Bound<'_, PyAny>, control: Option<&'a Bound<'_, PyAny>>) -> PyResult<Motion<'a>> {
    if let Ok(found) = model.cast::<Unicycle>() {
        return Ok(Box::new(FixedMotion(found.get().0)));
    }
    if let Ok(found) = model.cast::<ConstantVelocity>() {
        let ConstantVelocity { dimensions, wander } = *found.get();
        return Ok(match dimensions {
            1 => Box::new(FixedMotion::<_, 2>(tf::ConstantVelocity::<1> { wander })),
            2 => Box::new(FixedMotion::<_, 4>(tf::ConstantVelocity::<2> { wander })),
            _ => Box::new(FixedMotion::<_, 6>(tf::ConstantVelocity::<3> { wander })),
        });
    }
    if let Ok(found) = model.cast::<ConstantAcceleration>() {
        let ConstantAcceleration { dimensions, wander } = *found.get();
        return Ok(match dimensions {
            1 => Box::new(FixedMotion::<_, 3>(tf::ConstantAcceleration::<1> { wander })),
            2 => Box::new(FixedMotion::<_, 6>(tf::ConstantAcceleration::<2> { wander })),
            _ => Box::new(FixedMotion::<_, 9>(tf::ConstantAcceleration::<3> { wander })),
        });
    }
    if let Ok(found) = model.cast::<CoordinatedTurn>() {
        return Ok(Box::new(FixedMotion(found.get().0)));
    }
    if let Ok(found) = model.cast::<DeadReckoning>() {
        let wheels = control.and_then(|control| control.cast::<Odometry>().ok());
        let wheels = wheels.ok_or_else(|| PyTypeError::new_err("DeadReckoning is driven by an Odometry: pass control="))?;
        return Ok(Box::new(Driven(FixedMotion(found.get().0), wheels.get().0)));
    }
    if model.cast::<MotionModel>().is_ok() {
        return Ok(Box::new(PythonModel::new(model, control)?));
    }
    Err(PyTypeError::new_err("not a motion model: derive from thunderjaw.filters.MotionModel to write your own"))
}

/// Whichever sensor this is.
fn measurement<'a>(sensor: &'a Bound<'_, PyAny>) -> PyResult<Measurement<'a>> {
    if let Ok(found) = sensor.cast::<Position>() {
        fn of<'a, const D: usize>(covariance: &DMatrix<f64>) -> Measurement<'a> {
            let covariance = Matrix::<f64, D, D>::from_column_slice(covariance.as_slice());
            Box::new(FixedSensor::<_, D, D>(tf::Position { covariance }))
        }
        let covariance = &found.get().0;
        return Ok(match covariance.nrows() { 1 => of::<1>(covariance), 2 => of::<2>(covariance), _ => of::<3>(covariance) });
    }
    if let Ok(found) = sensor.cast::<Landmark>() {
        return Ok(Box::new(FixedSensor::<_, 3, 2>(found.get().0)));
    }
    if let Ok(found) = sensor.cast::<BodySpeed>() {
        return Ok(Box::new(FixedSensor::<_, 5, 2>(found.get().0)));
    }
    if let Ok(found) = sensor.cast::<TurnRate>() {
        return Ok(Box::new(FixedSensor::<_, 5, 1>(found.get().0)));
    }
    if sensor.cast::<MeasurementModel>().is_ok() {
        return Ok(Box::new(PythonModel::new(sensor, None)?));
    }
    Err(PyTypeError::new_err("not a sensor model: derive from thunderjaw.filters.MeasurementModel to write your own"))
}
