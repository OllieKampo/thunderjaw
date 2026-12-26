use crate::convert::{self, ArrayLike};
use crate::core::{Shape, Transform3};
use crate::sensors;
use crate::sim::{Ackermann, CartPole, DiffDrive, Dynamic, Held, Mounted, Omni, Pendulum, Quadrotor, Report, Robot, Simulation, VelocityCommand, lock, raise};
use numpy::{PyArray1, PyArray2, ToPyArray, prelude::*};
use pyo3::exceptions::{PyTypeError, PyValueError};
use pyo3::{prelude::*, types::PyDict};
use std::fs::File;
use std::io::{BufReader, BufWriter};
use std::path::PathBuf;
use std::sync::Mutex;
use thunderjaw_core as tj;
use thunderjaw_sim as sim;

/// What Python finds in this area.
#[pymodule(name = "scenario")]
pub mod area {
    #[pymodule_export]
    use super::{At, CheckResult, Difference, Entry, Measure, Replay, RobotSpec, Run, Scenario, Verdict, at_limit, collisions, distance, fallen, note, speed_error};
}

pub fn seconds(time: tj::Time) -> f64 { (time - tj::Time::ZERO).as_secs() }
fn moment(secs: f64) -> tj::Time { tj::Time::ZERO + tj::Duration::from_secs(secs) }

#[pyclass(frozen, eq, from_py_object, module = "thunderjaw.sim")]
#[derive(Clone, Copy, PartialEq)]
pub struct At(sim::At<f64>);

#[pymethods]
impl At {
    #[new]
    #[pyo3(signature = (x = 0.0, y = 0.0, yaw = 0.0, *, z = 0.0, pitch = 0.0, roll = 0.0))]
    fn new(x: f64, y: f64, yaw: f64, z: f64, pitch: f64, roll: f64) -> Self { Self(sim::At { x, y, z, yaw, pitch, roll }) }
    #[getter]
    fn pose(&self) -> Transform3 { Transform3(self.0.transform()) }
}

/// Behind a lock like everything with state, and only ever changed through its methods. For
/// reading one there is TOML: `tomllib.loads(scenario.to_toml())` is a dict.
#[pyclass(frozen, module = "thunderjaw.sim")]
pub struct Scenario(pub Mutex<sim::Scenario<f64>>);

impl From<sim::Scenario> for Scenario {
    fn from(scenario: sim::Scenario) -> Self { Self(Mutex::new(scenario)) }
}

impl Scenario {
    fn generate(&self, generate: sim::WorldGen) -> PyResult<([f64; 2], [f64; 2])> {
        let made = generate.build().map_err(raise)?;
        lock(&self.0).world.generate = Some(generate);
        Ok((made.start.into(), made.goal.into()))
    }
}

#[pymethods]
impl Scenario {
    #[new]
    #[pyo3(signature = (*, duration, seed = 0, step = 0.002))]
    fn new(duration: f64, seed: u64, step: f64) -> Self {
        let [duration, step] = [duration, step].map(tj::Duration::from_secs);
        sim::Scenario { duration, seed, step, ..Default::default() }.into()
    }

    #[staticmethod]
    fn load(path: PathBuf) -> PyResult<Self> { sim::Scenario::load(path).map(Self::from).map_err(raise) }
    #[staticmethod]
    fn from_toml(text: &str) -> PyResult<Self> { sim::Scenario::from_toml(text).map(Self::from).map_err(raise) }
    fn save(&self, path: PathBuf) -> PyResult<()> { lock(&self.0).save(path).map_err(raise) }
    fn to_toml(&self) -> PyResult<String> { lock(&self.0).to_toml().map_err(raise) }

    #[getter]
    fn seed(&self) -> u64 { lock(&self.0).seed }
    #[setter]
    fn set_seed(&self, seed: u64) { lock(&self.0).seed = seed; }

    /// Which program drives the robots and how, as a dict: `{"fleet": {"radius": 0.3}}`. `demos.play`
    /// goes by it, and a `Run` does not mind it.
    #[getter]
    fn program<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyAny>> {
        let text = toml::to_string(&lock(&self.0).program).map_err(|error| PyValueError::new_err(error.to_string()))?;
        py.import("tomllib")?.call_method1("loads", (text,))
    }
    #[setter]
    fn set_program(&self, program: &Bound<'_, PyAny>) -> PyResult<()> {
        let toml::Value::Table(program) = crate::gym::value(program)? else { return Err(PyTypeError::new_err("a program is a dict")) };
        lock(&self.0).program = program;
        Ok(())
    }

    /// A world from a seed. Gives back where to start and finish in it.
    fn generate_office(&self, rooms: [u32; 2], size: [f64; 2], seed: u64) -> PyResult<([f64; 2], [f64; 2])> {
        self.generate(sim::WorldGen { place: sim::Place::Office { rooms, door_width: 1.0 }, size, seed, robot_radius: 0.3 })
    }

    #[pyo3(signature = (shape, at = At(Default::default())))]
    fn add(&self, shape: Shape, at: At) { lock(&self.0).world.add(shape.0, at.0); }

    /// Makes the ground uneven: heights in rows along y, `cell` apart, the first one at `corner`.
    #[pyo3(signature = (heights, cell, *, corner = [0.0, 0.0]))]
    fn set_terrain(&self, heights: ArrayLike<'_>, cell: f64, corner: [f64; 2]) -> PyResult<()> {
        lock(&self.0).world.terrain = Some(crate::sim::terrain(&heights, cell, corner)?);
        Ok(())
    }

    /// How well everything grips. `None` leaves it to the parts of each robot.
    fn set_friction(&self, friction: Option<f64>) { lock(&self.0).world.friction = friction; }

    /// A piece of ground that grips otherwise, such as ice. The last one counts where they overlap.
    #[pyo3(signature = (center, size, friction, *, yaw = 0.0))]
    fn add_patch(&self, center: [f64; 2], size: [f64; 2], friction: f64, yaw: f64) {
        lock(&self.0).world.patches.push(sim::Patch { center, size, yaw, friction });
    }

    /// Open country, with bumps up to this tall. Gives back where to start and finish in it.
    fn generate_field(&self, size: [f64; 2], height: f64, spacing: f64, seed: u64) -> PyResult<([f64; 2], [f64; 2])> {
        self.generate(sim::WorldGen { place: sim::Place::Field { height, spacing }, size, seed, robot_radius: 0.3 })
    }

    /// A yard with bumps and crates before a house of two rooms. The goal is in the further one.
    #[pyo3(signature = (size, seed, *, height = 0.04, spacing = 0.8, crates = 10))]
    fn generate_yard(&self, size: [f64; 2], seed: u64, height: f64, spacing: f64, crates: u32) -> PyResult<([f64; 2], [f64; 2])> {
        self.generate(sim::WorldGen { place: sim::Place::Yard { height, spacing, crates, door_width: 1.0 }, size, seed, robot_radius: 0.3 })
    }

    #[pyo3(signature = (size, at = At(Default::default())))]
    fn add_box(&self, size: ArrayLike<'_>, at: At) -> PyResult<()> {
        lock(&self.0).world.add(sim::Shape::Box { size: convert::vector3(&size)? }, at.0);
        Ok(())
    }

    #[pyo3(signature = (name, model, start = At(Default::default()), *, joints = vec![]))]
    fn add_robot(slf: &Bound<'_, Self>, name: &str, model: &Bound<'_, PyAny>, start: At, joints: Vec<f64>) -> PyResult<RobotSpec> {
        let model: sim::RobotModel = if let Ok(m) = model.cast::<DiffDrive>() {
            m.get().0.into()
        } else if let Ok(m) = model.cast::<Omni>() {
            m.get().0.into()
        } else if let Ok(m) = model.cast::<Ackermann>() {
            m.get().0.into()
        } else if let Ok(m) = model.cast::<Pendulum>() {
            m.get().0.into()
        } else if let Ok(m) = model.cast::<CartPole>() {
            m.get().0.into()
        } else if let Ok(m) = model.cast::<Dynamic>() {
            m.get().0.clone().into()
        } else if model.cast::<Quadrotor>().is_ok() {
            sim::Quadrotor::default().into()
        } else {
            return Err(PyTypeError::new_err("a scenario holds Thunderjaw's own robots: add yours to a Run"));
        };
        let mut inner = lock(&slf.get().0);
        inner.add_robot(name, model, start.0).joints = joints;
        Ok(RobotSpec { scenario: slf.clone().unbind(), index: inner.robots.len() - 1 })
    }

    /// At this time, tell this robot that: a `VelocityCommand`, a goal as an `At`, or `"stop"`.
    fn cue(&self, time: f64, robot: &str, order: &Bound<'_, PyAny>) -> PyResult<()> {
        let order = if let Ok(velocity) = order.cast::<VelocityCommand>() {
            sim::Order::Velocity(velocity.get().0)
        } else if let Ok(goal) = order.cast::<At>() {
            sim::Order::Goal(goal.get().0)
        } else {
            match order.extract::<&str>()? {
                "stop" => sim::Order::Stop,
                "explore" => sim::Order::Explore,
                other => return Err(PyValueError::new_err(format!("no order is called {other:?}"))),
            }
        };
        lock(&self.0).cue(tj::Duration::from_secs(time), robot, order);
        Ok(())
    }

    /// At this time, something outside pushes this robot for so many seconds.
    #[pyo3(signature = (time, robot, force, seconds, *, on = None))]
    fn shove(&self, time: f64, robot: &str, force: ArrayLike<'_>, seconds: f64, on: Option<String>) -> PyResult<()> {
        let shove = sim::Shove { force: convert::vector3(&force)?, time: tj::Duration::from_secs(seconds), on };
        lock(&self.0).cue(tj::Duration::from_secs(time), robot, sim::Order::Push(shove));
        Ok(())
    }

    #[pyo3(signature = (name, measure, *, at_most = None, at_least = None, when = "at_end", because = None))]
    fn expect(&self, name: String, measure: &Measure, at_most: Option<f64>, at_least: Option<f64>, when: &str, because: Option<String>) -> PyResult<()> {
        let when = match when {
            "at_end" => sim::When::AtEnd,
            "always" => sim::When::Always,
            "once" => sim::When::Once,
            other => return Err(PyValueError::new_err(format!("when is at_end, always or once, not {other:?}"))),
        };
        let measure = measure.0.clone();
        lock(&self.0).pass.push(sim::Check { name, measure, at_most, at_least, when, because });
        Ok(())
    }

    fn __eq__(slf: &Bound<'_, Self>, other: &Bound<'_, Self>) -> bool {
        slf.is(other) || *lock(&slf.get().0) == *lock(&other.get().0)
    }

    /// Pickles as TOML, so a scenario can be sent to other processes.
    fn __reduce__<'py>(&self, py: Python<'py>) -> PyResult<(Bound<'py, PyAny>, (String,))> {
        Ok((py.get_type::<Self>().getattr("from_toml")?, (self.to_toml()?,)))
    }
}

/// One robot of a scenario, to mount sensors on.
#[pyclass(frozen, module = "thunderjaw.sim")]
pub struct RobotSpec {
    scenario: Py<Scenario>,
    index: usize,
}

#[pymethods]
impl RobotSpec {
    #[pyo3(signature = (name, sensor, *, hz, at = At(Default::default()), faults = None))]
    fn mount(&self, name: &str, sensor: &Bound<'_, PyAny>, hz: f64, at: At, faults: Option<&sensors::Faults>) -> PyResult<()> {
        let sensor = sensors::model(sensor)?;
        let mut scenario = lock(&self.scenario.get().0);
        let mounted = scenario.robots[self.index].mount(name, sensor, hz, at.0);
        mounted.faults = faults.map_or(Default::default(), |faults| faults.0);
        Ok(())
    }
}

#[pyclass(frozen, module = "thunderjaw.sim")]
pub struct Measure(sim::Measure<f64>);

#[pyfunction]
fn distance(robot: String, to: ArrayLike<'_>) -> PyResult<Measure> {
    Ok(Measure(sim::Measure::Distance { robot, to: convert::vector3(&to)?.into() }))
}
#[pyfunction]
fn collisions(robot: String) -> Measure { Measure(sim::Measure::Collisions { robot }) }
/// How far the speed over a stride is from the one asked for, in m/s.
#[pyfunction]
fn speed_error(robot: String) -> Measure { Measure(sim::Measure::SpeedError { robot }) }
/// 1 once the robot has fallen, and 0 before.
#[pyfunction]
fn fallen(robot: String) -> Measure { Measure(sim::Measure::Fallen { robot }) }
/// The share of the time that the busiest motor is at one of its limits.
#[pyfunction]
fn at_limit(robot: String) -> Measure { Measure(sim::Measure::AtLimit { robot }) }
#[pyfunction]
fn note(name: String) -> Measure { Measure(sim::Measure::Note(name)) }

#[pyclass(frozen, get_all, module = "thunderjaw.sim")]
#[derive(Clone)]
pub struct CheckResult {
    name: String,
    passed: bool,
    value: Option<f64>,
    margin: Option<f64>,
    time: f64,
}

#[pyclass(frozen, module = "thunderjaw.sim")]
pub struct Verdict(pub sim::Verdict<f64>);

#[pymethods]
impl Verdict {
    #[getter]
    fn passed(&self) -> bool { self.0.passed() }
    #[getter]
    fn results(&self) -> Vec<CheckResult> {
        let one = |r: &sim::CheckResult| CheckResult { name: r.name.clone(), passed: r.passed, value: r.value, margin: r.margin, time: seconds(r.time) };
        self.0.results.iter().map(one).collect()
    }
    fn __bool__(&self) -> bool { self.0.passed() }
    fn __str__(&self) -> String { self.0.to_string() }
}

/// A scenario being run. The simulation inside is the ordinary one, for robots and sensors of
/// your own.
#[pyclass(frozen, module = "thunderjaw.sim")]
pub struct Run {
    #[pyo3(get)]
    simulation: Py<Simulation>,
}

impl Run {
    pub fn around(simulation: Py<Simulation>) -> Self { Self { simulation } }
    pub fn held(&self) -> &Simulation { self.simulation.get() }

    fn with<O>(&self, f: impl FnOnce(&mut sim::Run<f64>) -> sim::Result<O>) -> PyResult<O> { self.inside(f).map_err(raise) }

    pub fn inside<O>(&self, f: impl FnOnce(&mut sim::Run<f64>) -> O) -> O {
        match &mut *lock(&self.simulation.get().0) {
            Held::Run(run) => f(run),
            Held::Lockstep(robot) => f(robot.run_mut()),
            Held::Alone(_) => unreachable!("made with a run"),
        }
    }
}

#[pymethods]
impl Run {
    #[new]
    fn new(py: Python<'_>, scenario: &Scenario) -> PyResult<Self> {
        let run = sim::Run::new(lock(&scenario.0).clone()).map_err(raise)?;
        Ok(Self { simulation: Py::new(py, Simulation(Mutex::new(Held::Run(Box::new(run)))))? })
    }

    #[pyo3(signature = (path, *, truth_every = 0.02, readings = true))]
    fn record(&self, path: PathBuf, truth_every: f64, readings: bool) -> PyResult<()> {
        let keep = sim::Keep { truth_every: tj::Duration::from_secs(truth_every), readings };
        let file = BufWriter::new(File::create(path)?);
        self.with(|run| run.record(file, keep))
    }

    fn robot(&self, py: Python<'_>, name: &str) -> PyResult<Robot> { Simulation::robot(self.simulation.bind(py), name) }
    fn sensor(&self, name: &str) -> PyResult<Mounted> { self.simulation.get().sensor(name) }
    #[getter]
    fn time(&self) -> f64 { self.simulation.get().time() }
    #[getter]
    fn done(&self) -> PyResult<bool> { self.with(|run| Ok(run.done())) }
    fn step(&self) -> PyResult<Report> { self.simulation.get().step() }

    fn advance(&self, py: Python<'_>, seconds: f64) -> PyResult<Report> {
        py.detach(|| self.with(|run| run.advance(tj::Duration::from_secs(seconds)))).map(Report)
    }

    /// Puts something into the world from now on, such as a wall that falls. The log keeps it.
    #[pyo3(signature = (shape, at = At(Default::default())))]
    fn put(&self, shape: Shape, at: At) -> PyResult<()> { self.with(|run| run.put(sim::Solid::new(shape.0, at.0.transform()))) }

    fn note(&self, name: &str, value: f64) -> PyResult<()> { self.with(|run| run.note(name, value)) }
    /// The rest of the run, without holding the interpreter.
    fn finish(&self, py: Python<'_>) -> PyResult<Verdict> { py.detach(|| self.with(sim::Run::finish)).map(Verdict) }
    fn verdict(&self) -> PyResult<Verdict> { self.with(sim::Run::verdict).map(Verdict) }
}

pub type Log = sim::Replay<BufReader<File>, f64>;

/// A log. Going through it gives one `Entry` for each step.
#[pyclass(frozen, module = "thunderjaw.sim")]
pub struct Replay(Mutex<Log>);

#[pyclass(frozen, get_all, module = "thunderjaw.sim")]
pub struct Entry {
    report: Py<Report>,
    /// Where each robot truly was, by name. `None` on the steps between.
    poses: Option<Py<PyDict>>,
    notes: Vec<(String, f64)>,
}

/// The first step where two runs part.
#[pyclass(frozen, get_all, module = "thunderjaw.sim")]
pub struct Difference {
    time: f64,
    what: String,
}

fn difference(found: Option<sim::Difference>) -> Option<Difference> {
    found.map(|d| Difference { time: seconds(d.time), what: format!("{:?}", d.what).to_lowercase() })
}

#[pymethods]
impl Replay {
    #[new]
    fn new(path: PathBuf) -> PyResult<Self> {
        Ok(Self(Mutex::new(Log::open(BufReader::new(File::open(path)?)).map_err(raise)?)))
    }

    #[getter]
    fn scenario(&self) -> Option<Scenario> { lock(&self.0).header().scenario.clone().map(Scenario::from) }

    fn sensor(&self, name: &str) -> PyResult<Mounted> {
        let log = lock(&self.0);
        let place = log.header().sensors.iter().position(|known| known == name);
        place.map(|index| Mounted { index: index as u16, name: name.to_owned() }).ok_or_else(|| raise(sim::Error::NoSuchName(name.to_owned())))
    }

    fn __iter__(slf: Bound<'_, Self>) -> Bound<'_, Self> { slf }

    fn __next__(&self, py: Python<'_>) -> PyResult<Option<Entry>> {
        let mut log = lock(&self.0);
        let Some(entry) = log.step().map_err(raise)? else { return Ok(None) };
        let by_name = |truth: &sim::Truth| {
            let dict = PyDict::new(py);
            for (name, robot) in log.header().robots.iter().zip(&truth.robots) {
                dict.set_item(name, Py::new(py, Transform3(robot.pose))?)?;
            }
            PyResult::Ok(dict.unbind())
        };
        let poses = entry.truth.as_ref().map(by_name).transpose()?;
        Ok(Some(Entry { report: Py::new(py, Report(entry.report))?, poses, notes: entry.notes }))
    }

    /// The next step to come is the first one at or after this time.
    fn seek(&self, time: f64) -> PyResult<()> { lock(&self.0).seek(moment(time)).map_err(raise) }

    /// Where one robot truly was through the whole log: N times and N × 3 positions.
    fn track<'py>(&self, py: Python<'py>, robot: &str) -> PyResult<(Bound<'py, PyArray1<f64>>, Bound<'py, PyArray2<f64>>)> {
        let mut log = lock(&self.0);
        let index = log.header().robots.iter().position(|known| known == robot);
        let index = index.ok_or_else(|| raise(sim::Error::NoSuchName(robot.to_owned())))?;
        log.seek(tj::Time::ZERO).map_err(raise)?;
        let (mut times, mut places) = (vec![], vec![]);
        while let Some(entry) = log.step().map_err(raise)? {
            if let Some(truth) = entry.truth {
                times.push(seconds(entry.report.time));
                places.extend_from_slice(truth.robots[index].pose.translation.as_slice());
            }
        }
        let rows = times.len();
        Ok((times.to_pyarray(py), places.to_pyarray(py).reshape([rows, 3])?))
    }

    /// Runs it again. `None` means that this version of Thunderjaw repeats it exactly.
    fn rerun(&self, py: Python<'_>) -> PyResult<Option<Difference>> {
        py.detach(|| lock(&self.0).rerun()).map(difference).map_err(raise)
    }

    fn compare(slf: &Bound<'_, Self>, other: &Bound<'_, Self>) -> PyResult<Option<Difference>> {
        if slf.is(other) {
            return Ok(None);
        }
        lock(&slf.get().0).compare(&mut lock(&other.get().0)).map(difference).map_err(raise)
    }

    /// For Foxglove, Rerun and other viewers.
    fn export_mcap(&self, path: PathBuf) -> PyResult<()> {
        let file = BufWriter::new(File::create(path)?);
        sim::mcap::export(&mut lock(&self.0), file).map(drop).map_err(raise)
    }
}
