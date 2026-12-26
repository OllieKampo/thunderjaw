//! The part of `thunderjaw.sim` that runs a robot's own control loop, and judges how it walks.
use crate::convert::{self, ArrayLike};
use crate::dynamics::State;
use crate::gym::PolicyLoop;
use crate::scenario::{Log, Run, Scenario, Verdict, seconds};
use crate::sensors::{FootContacts, ImuSample, JointState};
use crate::sim::{Held, Simulation, VelocityCommand, lock, raise};
use numpy::{PyArray1, ToPyArray};
use pyo3::{exceptions::PyValueError, prelude::*};
use std::{fs::File, io::{BufReader, BufWriter}, path::PathBuf, sync::Mutex};
use thunderjaw_core::{self as tj, Action, JointCommand};
use thunderjaw_sim as sim;

/// What Python finds in this area.
#[pymodule(name = "lockstep")]
pub mod area {
    #[pymodule_export]
    use super::{Apart, Gait, GaitReport, Lockstep, LogWriter, RobotLog, Senses};
}

/// All that a robot's control loop is given, each time round.
#[pyclass(frozen, module = "thunderjaw.sim")]
pub struct Senses(pub sim::Senses);

#[pymethods]
impl Senses {
    #[getter]
    fn time(&self) -> f64 { seconds(self.0.time) }
    #[getter]
    fn joints(&self) -> JointState { JointState(self.0.joints.clone()) }
    #[getter]
    fn imu(&self) -> ImuSample { ImuSample(self.0.imu) }
    #[getter]
    fn feet(&self) -> Option<FootContacts> { self.0.feet.clone().map(FootContacts) }
    /// How it is asked to walk.
    #[getter]
    fn command(&self) -> VelocityCommand { VelocityCommand(self.0.command) }
}

/// How to judge a walk. Angles in rad, `drop` as a share of the height it stands at, and times in s.
#[pyclass(frozen, eq, from_py_object, module = "thunderjaw.sim")]
#[derive(Clone, PartialEq)]
struct Gait(sim::Gait);
#[pymethods]
impl Gait {
    #[new]
    #[pyo3(signature = (*, tilt = 1.0, drop = 0.5, stride = 0.5, settle = 1.0, limit = 0.98))]
    fn new(tilt: f64, drop: f64, stride: f64, settle: f64, limit: f64) -> Self {
        let [stride, settle] = [stride, settle].map(tj::Duration::from_secs);
        Self(sim::Gait { tilt, drop, stride, settle, limit })
    }
}

/// How a walk went, up to where the robot fell if it did.
#[pyclass(frozen, module = "thunderjaw.sim")]
struct GaitReport(sim::GaitReport);
#[pymethods]
impl GaitReport {
    #[getter]
    fn speed_error(&self) -> Option<f64> { self.0.speed_error }
    #[getter]
    fn turn_error(&self) -> Option<f64> { self.0.turn_error }
    /// When it fell, and whether it `tipped` or `dropped`.
    #[getter]
    fn fall(&self) -> Option<(f64, String)> { self.0.fall.map(|(time, how)| (seconds(time), format!("{how:?}").to_lowercase())) }
    #[getter]
    fn at_torque<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> { self.0.at_torque.to_pyarray(py) }
    #[getter]
    fn at_speed<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> { self.0.at_speed.to_pyarray(py) }
    fn __repr__(&self) -> String {
        let number = |v: Option<f64>| v.map_or("None".to_owned(), |v| format!("{v:.3}"));
        let fall = self.fall().map_or("None".to_owned(), |(time, how)| format!("({time:.2}, '{how}')"));
        format!("GaitReport(speed_error={}, turn_error={}, fall={fall}, busiest={:.3})", number(self.0.speed_error), number(self.0.turn_error), self.0.busiest())
    }
}

/// Targets for the joints, or `None` for torques alone.
fn order(targets: Option<ArrayLike<'_>>, torques: Option<ArrayLike<'_>>) -> PyResult<JointCommand> {
    let numbers = |v: ArrayLike<'_>| convert::vector(&v).map(|v| v.data.into());
    let torques: Option<Vec<f64>> = torques.map(numbers).transpose()?;
    match (targets.map(numbers).transpose()?, torques) {
        (Some(positions), feed_forward) => Ok(JointCommand::Targets { positions, feed_forward }),
        (None, Some(torques)) => Ok(JointCommand::Torques(torques)),
        (None, None) => Err(PyValueError::new_err("an order needs targets or torques")),
    }
}

/// A function in Python as a robot's loop. It gives targets, or targets and torques, either of them `None`.
struct PythonLoop(Py<PyAny>);
impl sim::ControlLoop for PythonLoop {
    fn step(&mut self, senses: &sim::Senses) -> sim::Result<JointCommand> {
        Python::attach(|py| {
            let given = self.0.bind(py).call1((Senses(senses.clone()),))?;
            match given.cast::<pyo3::types::PyTuple>() {
                Ok(both) => { let (targets, torques) = both.extract()?; order(targets, torques) }
                Err(_) => order(Some(given.extract()?), None),
            }
        }).map_err(|error: PyErr| sim::Error::Outside(Box::new(error)))
    }
}

/// A scenario in which the simulator and one robot's loop wait for one another.
#[pyclass(frozen, module = "thunderjaw.sim")]
pub struct Lockstep {
    /// The run inside, for its robots, its sensors and its notes.
    #[pyo3(get)]
    run: Py<Run>,
}

impl Lockstep {
    fn with<O>(&self, f: impl FnOnce(&mut sim::Lockstep) -> sim::Result<O>) -> sim::Result<O> {
        match &mut *lock(&self.run.get().held().0) { Held::Lockstep(robot) => f(robot), _ => unreachable!("made with one") }
    }
}

#[pymethods]
impl Lockstep {
    /// The loop runs as often as the robot's joints are read. `record` is a file for a log.
    #[new]
    #[pyo3(signature = (scenario, robot, *, gait = Gait(Default::default()), record = None))]
    fn new(py: Python<'_>, scenario: &Scenario, robot: &str, gait: Gait, record: Option<PathBuf>) -> PyResult<Self> {
        let mut run = sim::Run::new(lock(&scenario.0).clone()).map_err(raise)?;
        if let Some(path) = record { run.record(BufWriter::new(File::create(path)?), sim::Keep::default()).map_err(raise)? }
        let mut new = sim::Lockstep::new(run, robot).map_err(raise)?;
        new.judge_by(gait.0);
        let simulation = Py::new(py, Simulation(Mutex::new(Held::Lockstep(Box::new(new)))))?;
        Ok(Self { run: Py::new(py, Run::around(simulation))? })
    }

    #[getter]
    fn senses(&self) -> PyResult<Senses> { self.with(|robot| Ok(Senses(robot.senses().clone()))).map_err(raise) }
    #[getter]
    fn gait(&self) -> PyResult<GaitReport> { self.with(|robot| Ok(GaitReport(robot.gait()))).map_err(raise) }
    #[getter]
    fn period(&self) -> PyResult<f64> { self.with(|robot| Ok(robot.period().as_secs())).map_err(raise) }
    #[getter]
    fn done(&self) -> PyResult<bool> { self.with(|robot| Ok(robot.run().done())).map_err(raise) }

    /// Asks for another speed.
    fn walk(&self, command: &VelocityCommand) -> PyResult<()> { self.with(|robot| { robot.walk(command.0); Ok(()) }).map_err(raise) }

    /// Carries out one order for one period.
    #[pyo3(signature = (targets = None, *, torques = None))]
    fn step(&self, py: Python<'_>, targets: Option<ArrayLike<'_>>, torques: Option<ArrayLike<'_>>) -> PyResult<Senses> {
        let order = order(targets, torques)?;
        py.detach(|| self.with(|robot| robot.step(order).cloned())).map(Senses).map_err(raise)
    }

    /// The rest of the run, with this loop in control: a trained policy's, or a function from `Senses`
    /// to targets.
    fn drive(&self, py: Python<'_>, by: &Bound<'_, PyAny>) -> PyResult<Verdict> {
        if let Ok(policy) = by.cast::<PolicyLoop>() {
            let policy = policy.get();
            return py.detach(|| self.with(|robot| robot.drive(&mut *lock(&policy.0)))).map(Verdict).map_err(raise);
        }
        // One period at a time, so that nothing is locked while Python runs.
        let mut by = PythonLoop(by.clone().unbind());
        while !self.done()? {
            let senses = self.senses()?.0;
            let order = sim::ControlLoop::step(&mut by, &senses).map_err(raise)?;
            py.detach(|| self.with(|robot| robot.step(order).map(|_| ()))).map_err(raise)?;
        }
        self.with(|robot| robot.run_mut().verdict()).map(Verdict).map_err(raise)
    }
}

/// What a control loop sensed and ordered, time after time, on a real robot or in the simulator.
#[pyclass(frozen, module = "thunderjaw.sim")]
struct RobotLog(sim::RobotLog);

#[pymethods]
impl RobotLog {
    #[staticmethod]
    fn load(path: PathBuf, robot: &str) -> PyResult<Self> {
        let mut log = Log::open(BufReader::new(File::open(path)?)).map_err(raise)?;
        sim::RobotLog::from_file(&mut log, robot).map(Self).map_err(raise)
    }
    fn __len__(&self) -> usize { self.0.moments.len() }

    /// Gives the logged orders to another robot, and measures how far from the log its joints go.
    fn again(&self, py: Python<'_>, robot: &Lockstep) -> PyResult<Apart> { py.detach(|| robot.with(|robot| self.0.again(robot))).map(Apart).map_err(raise) }
}

/// How far apart the joints of two robots were that were told the same.
#[pyclass(frozen, module = "thunderjaw.sim")]
struct Apart(sim::Apart);

#[pymethods]
impl Apart {
    /// Of each joint, root mean square, in rad and in rad/s.
    #[getter]
    fn positions<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> { self.0.positions.to_pyarray(py) }
    #[getter]
    fn velocities<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> { self.0.velocities.to_pyarray(py) }
    /// When a joint was furthest off, which one, and how far.
    #[getter]
    fn worst(&self) -> (f64, usize, f64) { (seconds(self.0.worst.0), self.0.worst.1, self.0.worst.2) }
    #[getter]
    fn count(&self) -> usize { self.0.count }
}

/// Writes the log of one robot that moved elsewhere, such as in MuJoCo or on a real floor, so that
/// `Replay`, `RobotLog` and the app read it like any other.
#[pyclass(frozen, module = "thunderjaw.sim")]
struct LogWriter { log: Mutex<Option<sim::LogWriter>>, robot: String }

#[pymethods]
impl LogWriter {
    /// The scenario tells what the robot and its world look like.
    #[new]
    fn new(path: PathBuf, scenario: &Scenario, robot: String) -> PyResult<Self> {
        let scenario = lock(&scenario.0).clone();
        let names = ["joints", "imu", "feet"].map(|name| format!("{robot}/{name}"));
        let world = scenario.world.build().map_err(raise)?;
        let log = sim::LogWriter::new(BufWriter::new(File::create(path)?), &world, &[&robot], &names.each_ref().map(String::as_str), Some(scenario)).map_err(raise)?;
        Ok(Self { log: Mutex::new(Some(log)), robot })
    }

    /// What is known of a moment: where the robot is, what it read, and what it was told since the
    /// moment before.
    #[pyo3(signature = (time, state = None, *, imu = None, feet = None, command = None, targets = None, torques = None))]
    #[expect(clippy::too_many_arguments)]
    fn step(&self, time: f64, state: Option<&State>, imu: Option<&ImuSample>, feet: Option<Vec<bool>>, command: Option<&VelocityCommand>, targets: Option<ArrayLike<'_>>, torques: Option<ArrayLike<'_>>) -> PyResult<()> {
        let (time, id) = (tj::Time::ZERO + tj::Duration::from_secs(time), tj::RobotId(0));
        let mut report = sim::Report { time, ..Default::default() };
        if targets.is_some() || torques.is_some() { report.orders.push((id, Action::Joints(order(targets, torques)?))) }
        if let Some(command) = command { report.asked.push((id, Action::Velocity(command.0))) }
        let frame = tj::FrameId::named(&self.robot);
        let mut read = |from: u16, value: tj::Reading| report.readings.push((from, tj::Stamped { time, frame, value }));
        if let Some(State(state)) = state { read(0, tj::Reading::Joints(tj::JointState { positions: state.positions.clone(), velocities: state.velocities.clone(), efforts: vec![] })) }
        if let Some(imu) = imu { read(1, tj::Reading::Imu(imu.0)) }
        if let Some(touching) = feet { read(2, tj::Reading::Feet(tj::FootContacts { touching, forces: vec![] })) }
        let truth = state.map(|State(state)| {
            let body = sim::BodyState { twist: state.twist, ..sim::BodyState::at_rest(state.pose) };
            let joints = tj::JointState { positions: state.positions.clone(), velocities: state.velocities.clone(), efforts: vec![] };
            sim::Truth { robots: vec![body], movers: vec![], targets: vec![], joints: vec![(id, joints)] }
        });
        let mut log = lock(&self.log);
        log.as_mut().ok_or_else(|| PyValueError::new_err("this log is closed"))?.step(report, truth).map_err(raise)
    }

    fn note(&self, name: &str, value: f64) -> PyResult<()> {
        lock(&self.log).as_mut().ok_or_else(|| PyValueError::new_err("this log is closed"))?.note(name, value).map_err(raise)
    }
    fn close(&self) -> PyResult<()> { lock(&self.log).take().map_or(Ok(()), |log| log.finish().map_err(raise)) }
    fn __enter__(slf: Bound<'_, Self>) -> Bound<'_, Self> { slf }
    #[pyo3(signature = (*_error))]
    fn __exit__(&self, _error: &Bound<'_, PyAny>) -> PyResult<()> { self.close() }
}
