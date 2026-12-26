use super::{Array1, Array2, Gaussian, Innovation, measurement, motion, places, raise};
use crate::convert::{self, ArrayLike};
use nalgebra::DVector;
use numpy::ndarray::Array2 as Grid;
use numpy::{IntoPyArray, ToPyArray};
use pyo3::{exceptions::PyValueError, prelude::*};
use thunderjaw_core::Duration;
use thunderjaw_filters::dynamic::Filter;
use thunderjaw_filters::{self as tf, Angles, Resampling};
/// Many states, one row each, and their weights.
#[pyclass(frozen, module = "thunderjaw.filters")]
pub struct Particles(tf::Particles<DVector<f64>>);

fn rows(states: &ArrayLike<'_>) -> PyResult<Vec<DVector<f64>>> {
    let all = convert::matrix(states)?;
    Ok(all.row_iter().map(|row| row.transpose()).collect())
}

#[pymethods]
impl Particles {
    /// All equally likely, such as spread over a whole map.
    #[new]
    #[pyo3(signature = (states, angles = vec![], seed = 0))]
    fn new(states: ArrayLike<'_>, angles: Vec<usize>, seed: u64) -> PyResult<Self> {
        tf::Particles::new(rows(&states)?, places(&angles)?, seed).map(Self).map_err(raise)
    }
    #[getter]
    fn states<'py>(&self, py: Python<'py>) -> Array2<'py> {
        let (rows, columns) = (self.0.states.len(), self.0.states[0].len());
        Grid::from_shape_fn((rows, columns), |(row, column)| self.0.states[row][column]).into_pyarray(py)
    }
    #[getter]
    fn weights<'py>(&self, py: Python<'py>) -> Array1<'py> { self.0.weights.to_pyarray(py) }
    #[getter]
    fn best<'py>(&self, py: Python<'py>) -> Array1<'py> { self.0.best().as_slice().to_pyarray(py) }
    #[getter]
    fn effective(&self) -> f64 { self.0.effective() }

    /// Weighs every row by the logarithm of how likely it makes a reading, worked out with NumPy
    /// for all of them at once.
    fn weigh(&self, log_likelihoods: ArrayLike<'_>) -> PyResult<(Self, f64)> {
        let logs = convert::vector(&log_likelihoods)?;
        let count = self.0.states.len();
        if logs.len() != count {
            return Err(raise(tf::Error::WrongSize { what: "the likelihoods", expected: count, found: logs.len() }));
        }
        let mut next = self.0.clone();
        let mut each = logs.iter();
        let whole = next.weigh(|_| *each.next().expect("as many as there are rows")).map_err(raise)?;
        Ok((Self(next), whole))
    }

    /// The same weights on states that NumPy has moved.
    fn moved(&self, states: ArrayLike<'_>) -> PyResult<Self> {
        let states = rows(&states)?;
        if (states.len(), states[0].len()) != (self.0.states.len(), self.0.states[0].len()) {
            return Err(PyValueError::new_err("the states must keep their shape"));
        }
        let mut next = self.0.clone();
        next.states = states;
        Ok(Self(next))
    }
}

#[pyclass(frozen, module = "thunderjaw.filters")]
pub struct ParticleFilter(pub tf::ParticleFilter);
#[pymethods]
impl ParticleFilter {
    #[new]
    #[pyo3(signature = (count = 1000, *, seed = 0, resample_below = 0.5, resampling = "systematic"))]
    fn new(count: usize, seed: u64, resample_below: f64, resampling: &str) -> PyResult<Self> {
        let resampling = match resampling {
            "systematic" => Resampling::Systematic,
            "stratified" => Resampling::Stratified,
            "multinomial" => Resampling::Multinomial,
            other => return Err(PyValueError::new_err(format!("resampling is 'systematic', 'stratified' or 'multinomial', not '{other}'"))),
        };
        Ok(Self(tf::ParticleFilter { count, seed, resample_below, resampling }))
    }

    #[pyo3(signature = (guess, angles = vec![]))]
    fn start(&self, guess: &Gaussian, angles: Vec<usize>) -> PyResult<Particles> {
        let angles: Angles = places(&angles)?;
        self.0.start(&guess.0, angles).map(Particles).map_err(raise)
    }

    #[pyo3(signature = (belief, model, dt, control = None))]
    fn predict(&self, belief: &Particles, model: &Bound<'_, PyAny>, dt: f64, control: Option<&Bound<'_, PyAny>>) -> PyResult<Particles> {
        let mut next = belief.0.clone();
        self.0.predict(&mut next, &*motion(model, control)?, &(), Duration::from_secs(dt)).map_err(raise)?;
        Ok(Particles(next))
    }

    fn expect(&self, belief: &Particles, sensor: &Bound<'_, PyAny>) -> PyResult<Gaussian> {
        self.0.expect(&belief.0, &*measurement(sensor)?).map(Gaussian).map_err(raise)
    }

    fn update(&self, belief: &Particles, sensor: &Bound<'_, PyAny>, reading: ArrayLike<'_>) -> PyResult<(Particles, Innovation)> {
        let mut next = belief.0.clone();
        let told = self.0.update(&mut next, &*measurement(sensor)?, &convert::vector(&reading)?).map_err(raise)?;
        Ok((Particles(next), Innovation(told)))
    }

    /// `predict` does this by itself. Only for states that NumPy moves.
    fn resample(&self, belief: &Particles) -> Particles {
        let mut next = belief.0.clone();
        self.0.refresh(&mut next);
        Particles(next)
    }

    fn summary(&self, belief: &Particles) -> Gaussian { Gaussian(self.0.summary(&belief.0)) }
}
