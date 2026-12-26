//! `thunderjaw.gym`. The only place where Python sees f32, because that is what a network takes.
use crate::convert::outside;
use crate::lockstep::Senses;
use crate::scenario::Scenario;
use crate::sim::{Dynamic, lock};
use numpy::ndarray::Array;
use numpy::{AllowTypeChange, IntoPyArray, PyArray1, PyArray2, PyArrayLike2, ToPyArray, prelude::*};
use pyo3::{exceptions::{PyTypeError, PyValueError}, prelude::*, types::{PyBool, PyDict, PyFloat, PyInt, PyString}};
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use thunderjaw_core::JointCommand;
use thunderjaw_gym::{self as tg, Env, Error};
use thunderjaw_sim::ControlLoop as _;

/// What Python finds in this area.
#[pymodule(name = "gym")]
pub mod area {
    #[pymodule_export]
    use super::{Batch, Policy, PolicyLoop, Robots, Step, Tally, Task};
}

pub fn raise(error: Error) -> PyErr {
    match error {
        Error::Sim(thunderjaw_sim::Error::Outside(error)) => outside(error),
        Error::File(error) => error.into(),
        other => PyValueError::new_err(other.to_string()),
    }
}

type Rows1<'py, T> = Bound<'py, PyArray1<T>>;
type Rows2<'py> = Bound<'py, PyArray2<f32>>;
type Given2<'py> = PyArrayLike2<'py, f32, AllowTypeChange>;

/// The numbers move into the array, and nothing is copied.
fn table(py: Python<'_>, rows: usize, numbers: Vec<f32>) -> Rows2<'_> {
    Array::from_shape_vec((rows, numbers.len() / rows), numbers).expect("whole rows").into_pyarray(py)
}

// --- settings are dicts, with the names that they have in a file

pub fn value(given: &Bound<'_, PyAny>) -> PyResult<toml::Value> {
    // A bool is an int in Python, so it has to be asked first.
    if given.is_instance_of::<PyBool>() { return Ok(toml::Value::Boolean(given.extract()?)) }
    if given.is_instance_of::<PyInt>() { return Ok(toml::Value::Integer(given.extract()?)) }
    if given.is_instance_of::<PyFloat>() { return Ok(toml::Value::Float(given.extract()?)) }
    if given.is_instance_of::<PyString>() { return Ok(toml::Value::String(given.extract()?)) }
    if let Ok(dict) = given.cast::<PyDict>() {
        let mut table = toml::Table::new();
        change(&mut table, dict)?;
        return Ok(toml::Value::Table(table));
    }
    let list = given.try_iter().map_err(|_| PyTypeError::new_err(format!("a setting is a number, a word, a list or a dict, not {given}")))?;
    list.map(|item| value(&item?)).collect::<PyResult<Vec<_>>>().map(toml::Value::Array)
}

/// Puts what is given in the place of what is there.
fn change(table: &mut toml::Table, given: &Bound<'_, PyDict>) -> PyResult<()> {
    for (name, new) in given {
        let name: String = name.extract()?;
        match (table.get_mut(&name), new.cast::<PyDict>()) {
            (Some(toml::Value::Table(old)), Ok(new)) => change(old, new)?,
            _ => { table.insert(name, value(&new)?); }
        }
    }
    Ok(())
}

/// What to learn. Its settings are those of its TOML file, and a dict changes only what it names.
#[pyclass(frozen, eq, from_py_object, module = "thunderjaw.gym")]
#[derive(Clone, PartialEq)]
pub struct Task(tg::Task);

impl Task {
    fn with(task: tg::Task, settings: Option<&Bound<'_, PyDict>>) -> PyResult<Self> {
        let Some(settings) = settings else { return Ok(Self(task)) };
        let mut table: toml::Table = task.to_toml().map_err(raise)?.parse().expect("just written");
        // What belongs to the arena is given like the rest.
        let settings = settings.copy()?;
        for name in ["step", "period", "randomizer"] {
            let Some(given) = settings.get_item(name)?.filter(|_| table.contains_key("arena")) else { continue };
            settings.del_item(name)?;
            let one = PyDict::new(given.py());
            one.set_item(name, given)?;
            change(table["arena"].as_table_mut().expect("it is one"), &one)?;
        }
        change(&mut table, &settings)?;
        table.try_into().map(Self).map_err(|e: toml::de::Error| PyValueError::new_err(e.message().to_owned()))
    }
}

#[pymethods]
impl Task {
    #[staticmethod]
    #[pyo3(signature = (**settings))]
    fn pendulum(settings: Option<&Bound<'_, PyDict>>) -> PyResult<Self> { Self::with(tg::PendulumTask::default().into(), settings) }
    #[staticmethod]
    #[pyo3(signature = (**settings))]
    fn cart_pole(settings: Option<&Bound<'_, PyDict>>) -> PyResult<Self> { Self::with(tg::CartPoleTask::default().into(), settings) }

    /// The ground is that of the scenario, if there is one.
    #[staticmethod]
    #[pyo3(signature = (robot, *, scenario = None, **settings))]
    fn quadruped_velocity(robot: &Dynamic, scenario: Option<&Scenario>, settings: Option<&Bound<'_, PyDict>>) -> PyResult<Self> {
        let mut task = tg::QuadrupedVelocity::new(robot.0.clone());
        if let Some(scenario) = scenario { task.arena.world = lock(&scenario.0).world.clone() }
        Self::with(task.into(), settings)
    }

    /// The same task with other settings.
    #[pyo3(signature = (**settings))]
    fn but(&self, settings: Option<&Bound<'_, PyDict>>) -> PyResult<Self> { Self::with(self.0.clone(), settings) }

    #[staticmethod]
    fn from_toml(text: &str) -> PyResult<Self> { tg::Task::from_toml(text).map(Self).map_err(raise) }
    fn to_toml(&self) -> PyResult<String> { self.0.to_toml().map_err(raise) }
}

/// A batch that runs on threads of its own if it has any, and on all there are if not. It is only ever
/// waited for without the interpreter, or two threads could wait for one another.
struct Crowd<E> { batch: Mutex<tg::BatchEnv<E>>, pool: Option<rayon::ThreadPool>, count: usize, sizes: tg::Sizes }

impl<E: Env> Crowd<E> {
    fn new(batch: tg::BatchEnv<E>, threads: Option<usize>) -> PyResult<Self> {
        let make = |count| rayon::ThreadPoolBuilder::new().num_threads(count).build().map_err(|e| PyValueError::new_err(e.to_string()));
        Ok(Self { count: batch.len(), sizes: batch.sizes(), batch: Mutex::new(batch), pool: threads.map(make).transpose()? })
    }

    fn with<R: Send>(&self, py: Python<'_>, f: impl FnOnce(&mut tg::BatchEnv<E>) -> R + Send) -> R {
        py.detach(|| {
            let batch = &mut *lock(&self.batch);
            match &self.pool { Some(pool) => pool.install(|| f(batch)), None => f(batch) }
        })
    }

    fn step(&self, py: Python<'_>, actions: &Given2<'_>) -> PyResult<tg::Rows> {
        let actions = actions.as_array();
        let (count, wanted) = (self.count, self.sizes.action);
        if actions.shape() != [count, wanted] { return Err(PyValueError::new_err(format!("expected {count} rows of {wanted} numbers, got shape {:?}", actions.shape()))) }
        let actions = actions.as_standard_layout();
        let actions = actions.as_slice().expect("standard layout");
        let mut rows = tg::Rows::new(count, self.sizes);
        self.with(py, |batch| batch.step(actions, rows.each())).map_err(raise)?;
        Ok(rows)
    }

    fn troubles(&self, py: Python<'_>) -> Vec<(usize, u64, String)> {
        self.with(py, |batch| batch.take_troubles()).into_iter().map(|t| (t.env, t.seed, t.error.to_string())).collect()
    }
}

/// Many environments that take their steps together. Every array has a row for each of them.
#[pyclass(frozen, module = "thunderjaw.gym")]
struct Batch { crowd: Crowd<Box<dyn Env>>, #[pyo3(get)] task: Task }

/// What came of one step. The arrays are new each time, so whoever keeps them may.
#[pyclass(frozen, get_all, module = "thunderjaw.gym")]
struct Step {
    /// What each one sees next. After an attempt that ended, that is the first of the next one.
    observations: Py<PyArray2<f32>>,
    rewards: Py<PyArray1<f32>>,
    failed: Py<PyArray1<bool>>,
    timed_out: Py<PyArray1<bool>>,
    /// What was seen at the end of the attempts that ended. Only those rows mean anything.
    last: Py<PyArray2<f32>>,
}

#[pymethods]
impl Step {
    /// For a batch written in Python.
    #[new]
    fn new(observations: Py<PyArray2<f32>>, rewards: Py<PyArray1<f32>>, failed: Py<PyArray1<bool>>, timed_out: Py<PyArray1<bool>>, last: Py<PyArray2<f32>>) -> Self { Self { observations, rewards, failed, timed_out, last } }
}

/// How the attempts went that ended since the last tally, on average.
#[pyclass(frozen, get_all, module = "thunderjaw.gym")]
struct Tally { episodes: u64, failed: u64, length: f64, reward: f64, terms: Py<PyDict> }

#[pymethods]
impl Tally {
    #[new]
    fn new(episodes: u64, failed: u64, length: f64, reward: f64, terms: Py<PyDict>) -> Self { Self { episodes, failed, length, reward, terms } }
    fn __repr__(&self) -> String { format!("Tally(episodes={}, failed={}, length={:.1}, reward={:.3})", self.episodes, self.failed, self.length, self.reward) }
}

#[pymethods]
impl Batch {
    /// The same seed gives the same numbers, however many threads there are.
    #[new]
    #[pyo3(signature = (task, count, *, seed = 0, threads = None))]
    fn new(py: Python<'_>, task: Task, count: usize, seed: u64, threads: Option<usize>) -> PyResult<Self> {
        let batch = py.detach(|| task.0.batch::<f64>(count, seed)).map_err(raise)?;
        Ok(Self { crowd: Crowd::new(batch, threads)?, task })
    }

    fn __len__(&self) -> usize { self.crowd.count }
    /// How many numbers of an observation the robot can sense. The rest is for training alone.
    #[getter]
    fn seen(&self) -> usize { self.crowd.sizes.seen }
    #[getter]
    fn hidden(&self) -> usize { self.crowd.sizes.hidden }
    #[getter]
    fn actions(&self) -> usize { self.crowd.sizes.action }
    /// How many steps an attempt has.
    #[getter]
    fn limit(&self, py: Python<'_>) -> u32 { self.crowd.with(py, |batch| batch.limit()) }

    #[getter]
    fn ages(&self, py: Python<'_>) -> Py<PyArray1<i64>> { self.crowd.with(py, |batch| batch.ages().map(i64::from).collect::<Vec<_>>()).into_pyarray(py).unbind() }
    /// Lets each attempt be this many steps old, so that they do not all run out of time together.
    #[setter]
    fn set_ages(&self, py: Python<'_>, ages: Vec<u32>) -> PyResult<()> { self.crowd.with(py, |batch| batch.set_ages(&ages)).map_err(raise) }

    fn reset<'py>(&self, py: Python<'py>) -> PyResult<Rows2<'py>> {
        let mut seen = vec![0.0; self.crowd.count * self.crowd.sizes.observation()];
        self.crowd.with(py, |batch| batch.reset(&mut seen)).map_err(raise)?;
        Ok(table(py, self.crowd.count, seen))
    }

    /// An action is a row of numbers, 0 for nothing out of the ordinary.
    fn step(&self, py: Python<'_>, actions: Given2<'_>) -> PyResult<Step> {
        let (count, rows) = (self.crowd.count, self.crowd.step(py, &actions)?);
        Ok(Step {
            observations: table(py, count, rows.observations).unbind(),
            rewards: rows.rewards.into_pyarray(py).unbind(),
            failed: rows.failed.into_pyarray(py).unbind(),
            timed_out: rows.timed_out.into_pyarray(py).unbind(),
            last: table(py, count, rows.last).unbind(),
        })
    }

    fn tally(&self, py: Python<'_>) -> PyResult<Tally> {
        let tally = self.crowd.with(py, |batch| batch.take_tally());
        let terms = PyDict::new(py);
        tally.terms.iter().try_for_each(|(name, sum)| terms.set_item(name, sum))?;
        Ok(Tally { episodes: tally.episodes, failed: tally.failed, length: tally.length, reward: tally.reward, terms: terms.unbind() })
    }

    /// Attempts that the physics could not carry on with, as the environment, its seed and what was
    /// wrong. They count as failed.
    fn troubles(&self, py: Python<'_>) -> Vec<(usize, u64, String)> { self.crowd.troubles(py) }
}

/// Many copies of a robot, each in a world of its own, and no task: for a task written in NumPy.
/// Its numbers are attributes, such as `positions`, with a row for each robot.
#[pyclass(frozen, module = "thunderjaw.gym")]
struct Robots { crowd: Crowd<tg::RobotEnv>, now: Mutex<Py<PyArray2<f32>>>, layout: Vec<tg::Field>, stance: Vec<f32>, period: f64 }

#[pymethods]
impl Robots {
    /// `settings` are `step`, `period` and `randomizer`, as for a walking task.
    #[new]
    #[pyo3(signature = (robot, count, *, seed = 0, scenario = None, threads = None, **settings))]
    fn new(py: Python<'_>, robot: &Dynamic, count: usize, seed: u64, scenario: Option<&Scenario>, threads: Option<usize>, settings: Option<&Bound<'_, PyDict>>) -> PyResult<Self> {
        // The arena of a walking task is all that is needed of one.
        let mut arena = tg::Arena::new(robot.0.clone());
        if let Some(scenario) = scenario { arena.world = lock(&scenario.0).world.clone() }
        if let Some(settings) = settings {
            let mut table = toml::Table::try_from(&arena).expect("it can be written");
            change(&mut table, settings)?;
            arena = table.try_into().map_err(|e: toml::de::Error| PyValueError::new_err(e.message().to_owned()))?;
        }
        let one = arena.env::<f64>().map_err(raise)?;
        let (layout, stance) = (one.layout(), one.0.start().positions.iter().map(|&p| p as f32).collect());
        let batch = tg::BatchEnv::new(count, seed, |_| Ok(one.clone())).map_err(raise)?;
        let new = Self { crowd: Crowd::new(batch, threads)?, now: Mutex::new(PyArray2::zeros(py, [count, 0], false).unbind()), layout, stance, period: arena.period.as_secs() };
        new.reset(py, None)?;
        Ok(new)
    }

    fn __len__(&self) -> usize { self.crowd.count }
    /// Seconds between one step and the next.
    #[getter]
    fn period(&self) -> f64 { self.period }
    /// Where each joint is when the robot stands.
    #[getter]
    fn stance<'py>(&self, py: Python<'py>) -> Rows1<'py, f32> { self.stance.to_pyarray(py) }
    /// The names of the numbers, each with the columns it takes.
    #[getter]
    fn names(&self) -> Vec<(&'static str, usize)> { self.layout.iter().map(|field| (field.name, field.size)).collect() }

    fn __getattr__<'py>(&self, py: Python<'py>, name: &str) -> PyResult<Bound<'py, PyAny>> {
        let field = self.layout.iter().find(|field| field.name == name).ok_or_else(|| pyo3::exceptions::PyAttributeError::new_err(format!("a robot has no {name:?}")))?;
        let all = lock(&self.now).clone_ref(py).into_bound(py);
        let columns = pyo3::types::PySlice::new(py, field.start as isize, (field.start + field.size) as isize, 1);
        all.get_item((pyo3::types::PySlice::full(py), columns))
    }

    /// Lets every robot's motors hold these positions, in rad, for one period.
    fn step(&self, py: Python<'_>, targets: Given2<'_>) -> PyResult<()> {
        let rows = self.crowd.step(py, &targets)?;
        *lock(&self.now) = table(py, self.crowd.count, rows.observations).unbind();
        Ok(())
    }

    /// Begins again everywhere, or in the marked worlds.
    #[pyo3(signature = (which = None))]
    fn reset(&self, py: Python<'_>, which: Option<Vec<bool>>) -> PyResult<()> {
        let count = self.crowd.count;
        let mut all = match &which { Some(_) => lock(&self.now).bind(py).to_vec().expect("made in one piece"), None => vec![0.0; count * self.crowd.sizes.observation()] };
        self.crowd.with(py, |batch| match &which { Some(which) => batch.reset_where(which, &mut all), None => batch.reset(&mut all) }).map_err(raise)?;
        *lock(&self.now) = table(py, count, all).unbind();
        Ok(())
    }

    /// Robots that broke the physics since this was last asked. They have begun again.
    fn troubles(&self, py: Python<'_>) -> Vec<(usize, u64, String)> { self.crowd.troubles(py) }
}

/// A small trained network that runs anywhere without the library that trained it.
#[pyclass(frozen, module = "thunderjaw.gym")]
pub struct Policy(pub Arc<tg::Policy>);

#[pymethods]
impl Policy {
    /// `layers` are pairs of weights, with a row for each number that comes out, and biases.
    #[new]
    fn new(task: Task, mean: Vec<f32>, scale: Vec<f32>, layers: Vec<(Given2<'_>, Vec<f32>)>) -> PyResult<Self> {
        let layers = layers.into_iter().map(|(weights, biases)| tg::Layer { weights: weights.as_array().iter().copied().collect(), biases }).collect();
        tg::Policy::new(task.0, mean, scale, layers).map(|policy| Self(Arc::new(policy))).map_err(raise)
    }
    #[staticmethod]
    fn load(path: PathBuf) -> PyResult<Self> { tg::Policy::load(path).map(|policy| Self(Arc::new(policy))).map_err(raise) }
    fn save(&self, path: PathBuf) -> PyResult<()> { self.0.save(path).map_err(raise) }

    #[getter]
    fn task(&self) -> Task { Task(self.0.task.clone()) }

    /// The loop that runs it on a robot, for `Lockstep.drive` or for the robot itself.
    fn control(&self) -> PyResult<PolicyLoop> { self.0.control().map(|new| PolicyLoop(Mutex::new(new))).map_err(raise) }

    /// A row of actions for every row of what is seen.
    fn act<'py>(&self, py: Python<'py>, seen: Given2<'_>) -> PyResult<Rows2<'py>> {
        let seen = seen.as_array();
        let rows = seen.rows().into_iter().map(|row| self.0.act(&row.to_vec())).collect::<Result<Vec<_>, _>>().map_err(raise)?;
        Ok(table(py, rows.len().max(1), rows.concat()))
    }
}

/// A policy with what it needs around it: which way is up, and what it last did.
#[pyclass(frozen, module = "thunderjaw.gym")]
pub struct PolicyLoop(pub Mutex<tg::PolicyLoop>);

#[pymethods]
impl PolicyLoop {
    /// The joints' targets for what is sensed now.
    fn __call__<'py>(&self, py: Python<'py>, senses: &Senses) -> PyResult<Bound<'py, PyArray1<f64>>> {
        match lock(&self.0).step(&senses.0).map_err(crate::sim::raise)? {
            JointCommand::Targets { positions, .. } => Ok(positions.into_pyarray(py)),
            JointCommand::Torques(_) => unreachable!("a policy gives targets"),
        }
    }
    /// Forgets the last run.
    fn restart(&self) { lock(&self.0).restart() }
}
