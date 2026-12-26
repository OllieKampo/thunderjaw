//! `thunderjaw.link`. A `Session` has robots, sensors and reports like those of a `Simulation`, so a
//! control loop can move from one to the other.
use crate::convert::Placed;
use crate::core::Transform3;
use crate::pilot::{Activity, Post, seconds};
use crate::scenario::Run;
use crate::sensors::{self, Stamped};
use crate::sim::{self, Mounted, Order, Report, VelocityCommand, lock};
use numpy::{IntoPyArray, PyArray2, ndarray::Array2};
use pyo3::{exceptions::{PyConnectionError, PyException, PyKeyError, PyValueError}, prelude::*, sync::MutexExt, types::PyTuple};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use thunderjaw_core::{self as tj, Action, ClockCommand, Duration, JointCommand, RobotId};
use thunderjaw_link::{self as tl, Error, Readings, Rules, Tell, Wants};

/// What Python finds in this area.
#[pymodule(name = "link")]
pub mod area {
    #[pymodule_export]
    use super::{MavlinkBridge, News, Over, Robot, Server, Session, Telemetry, Truth};
    #[pymodule_export]
    const ADDRESS: &str = super::tl::ADDRESS;
    #[pymodule_export]
    const SCHEMA: u16 = super::tl::SCHEMA;
}

crate::convert::exception! {
    /// The run at the other end has come to its end.
    Over, PyException, "thunderjaw.link"
}

fn raise(error: Error) -> PyErr {
    match error {
        Error::Over => PyErr::new::<Over, _>(error.to_string()),
        Error::Lost(_) => PyConnectionError::new_err(error.to_string()),
        Error::NoSuchName(name) => PyKeyError::new_err(name),
        Error::Sim(error) => sim::raise(error),
        other => PyValueError::new_err(other.to_string()),
    }
}

/// A connection to the program that has the robots.
#[pyclass(frozen, module = "thunderjaw.link")]
struct Session { inner: Mutex<Option<tl::Session>>, names: Arc<Vec<String>>, sensors: Vec<tj::SensorInfo> }

impl Session {
    /// While `advance` waits, another thread of Python may ask too. It must not hold up the interpreter then.
    fn open(&self, py: Python<'_>) -> PyResult<Open<'_>> {
        let open = Open(self.inner.lock_py_attached(py).unwrap_or_else(PoisonError::into_inner));
        if open.0.is_some() { Ok(open) } else { Err(PyValueError::new_err("this session is closed")) }
    }
    fn number(&self, name: &str) -> PyResult<RobotId> {
        self.names.iter().position(|known| known == name).map(|i| RobotId(i as u16)).ok_or_else(|| PyKeyError::new_err(name.to_owned()))
    }
    fn send(&self, py: Python<'_>, robot: RobotId, order: Action) -> PyResult<()> { self.open(py)?.send(robot, order).map_err(raise) }
}

struct Open<'a>(MutexGuard<'a, Option<tl::Session>>);
impl Open<'_> {
    fn next(&mut self, py: Python<'_>, wait: Duration) -> PyResult<Option<Tell>> {
        let session: &mut tl::Session = self;
        py.detach(|| session.next(wait)).map_err(raise)
    }
}
impl std::ops::Deref for Open<'_> {
    type Target = tl::Session;
    fn deref(&self) -> &tl::Session { self.0.as_ref().expect("looked at when it was opened") }
}
impl std::ops::DerefMut for Open<'_> {
    fn deref_mut(&mut self) -> &mut tl::Session { self.0.as_mut().expect("looked at when it was opened") }
}

/// So long at most does Python wait for Ctrl-C.
const PATIENCE: Duration = Duration::from_millis(100);

#[pymethods]
impl Session {
    /// `readings` is `True` for all, or names as in `["rover/lidar", "drone"]`. `truth` is how often
    /// to be told where everything really is, in seconds. With `clock` the simulation waits for this
    /// session, and only runs in `advance`.
    #[new]
    #[pyo3(signature = (name, to = tl::ADDRESS, *, readings = Which::All(false), truth = None, clock = false))]
    fn new(py: Python<'_>, name: &str, to: &str, readings: Which, truth: Option<f64>, clock: bool) -> PyResult<Self> {
        let readings = match readings { Which::All(false) => Readings::None, Which::All(true) => Readings::All, Which::Of(names) => Readings::Of(names) };
        let wants = Wants { readings, truth: truth.map(Duration::from_secs), clock };
        let session = py.detach(|| tl::Session::connect(to, name, wants)).map_err(raise)?;
        let welcome = session.welcome();
        Ok(Self { names: Arc::new(welcome.robots.clone()), sensors: welcome.sensors.clone(), inner: Mutex::new(Some(session)) })
    }

    #[getter]
    fn time(&self, py: Python<'_>) -> PyResult<f64> { Ok(seconds(self.open(py)?.time())) }
    /// The names of all robots, in the order of their numbers.
    #[getter]
    fn robots(&self) -> Vec<String> { self.names.to_vec() }
    #[getter]
    fn sensors(&self) -> Vec<String> { self.sensors.iter().map(|sensor| sensor.name.clone()).collect() }

    fn robot(slf: &Bound<'_, Self>, name: &str) -> PyResult<Robot> { Ok(Robot { id: slf.get().number(name)?, session: slf.clone().unbind() }) }
    /// By its full name, as in `rover/lidar`.
    fn sensor(&self, name: &str) -> PyResult<Mounted> {
        let place = self.sensors.iter().position(|known| known.name == name).ok_or_else(|| PyKeyError::new_err(name.to_owned()))?;
        Ok(Mounted { index: place as u16, name: name.to_owned() })
    }
    /// Where a sensor sits on its robot.
    fn mounted_at(&self, sensor: &Mounted) -> PyResult<Transform3> {
        self.sensors.get(usize::from(sensor.index)).map(|known| Transform3(known.body_to_sensor)).ok_or_else(|| PyKeyError::new_err(sensor.name.clone()))
    }

    /// Lets the simulation run for so many seconds, and gives all that was told meanwhile. Only for
    /// a session with `clock=True`.
    fn advance(&self, py: Python<'_>, seconds: f64) -> PyResult<News> {
        let mut open = self.open(py)?;
        let until = open.allow(Duration::from_secs(seconds)).map_err(raise)?;
        let mut told = vec![];
        loop {
            match open.next(py, PATIENCE)? {
                Some(Tell::Reached(at)) if at >= until => return Ok(News::of(&open, told, &self.names)),
                Some(tell) => told.push(tell),
                None => py.check_signals()?,
            }
        }
    }

    /// All that was told since the last call. It waits up to `wait` seconds for the first of it.
    #[pyo3(signature = (wait = 0.0))]
    fn news(&self, py: Python<'_>, wait: f64) -> PyResult<News> {
        let (mut open, mut left) = (self.open(py)?, Duration::from_secs(wait));
        let mut told = vec![];
        while told.is_empty() && left > Duration::ZERO {
            told.extend(open.next(py, left.min(PATIENCE))?);
            py.check_signals()?;
            left = left - PATIENCE;
        }
        // If it is over, that is said by the next call.
        match open.news() { Ok(more) => told.extend(more), Err(error) if told.is_empty() => return Err(raise(error)), Err(_) => {} }
        Ok(News::of(&open, told, &self.names))
    }

    /// What a robot that is driven from here tells the others.
    fn post(&self, py: Python<'_>, post: &Post) -> PyResult<()> { self.open(py)?.post(post.0.clone()).map_err(raise) }

    fn pause(&self, py: Python<'_>) -> PyResult<()> { self.open(py)?.clock(ClockCommand::Pause).map_err(raise) }
    fn resume(&self, py: Python<'_>) -> PyResult<()> { self.open(py)?.clock(ClockCommand::Resume).map_err(raise) }
    /// Times real time, for everyone.
    fn set_speed(&self, py: Python<'_>, speed: f32) -> PyResult<()> { self.open(py)?.clock(ClockCommand::Speed(speed)).map_err(raise) }

    fn close(&self) { lock(&self.inner).take(); }
    fn __enter__(slf: Py<Self>) -> Py<Self> { slf }
    fn __exit__(&self, _type: &Bound<'_, PyAny>, _value: &Bound<'_, PyAny>, _trace: &Bound<'_, PyAny>) { self.close(); }
}

#[derive(FromPyObject)]
enum Which { All(bool), Of(Vec<String>) }

/// One robot at the other end. It takes the orders that one of a simulation takes, and those that
/// need a pilot over there.
#[pyclass(frozen, module = "thunderjaw.link")]
struct Robot { session: Py<Session>, id: RobotId }

impl Robot {
    fn send(&self, py: Python<'_>, order: Action) -> PyResult<()> { self.session.get().send(py, self.id, order) }
}

#[pymethods]
impl Robot {
    /// Reports and boards know it by this.
    #[getter]
    fn number(&self) -> u16 { self.id.0 }
    #[getter]
    fn name(&self) -> String { self.session.get().names[usize::from(self.id.0)].clone() }
    /// Without `clock=True` it has to be said again within half a second.
    fn drive(&self, py: Python<'_>, command: &VelocityCommand) -> PyResult<()> { self.send(py, Action::Velocity(command.0)) }
    /// A place of two or three numbers, or a `Transform3` for a heading as well.
    fn go(&self, py: Python<'_>, to: Order) -> PyResult<()> {
        match to.0 { Action::Waypoint(_) | Action::Goal(_) => self.send(py, to.0), _ => Err(PyValueError::new_err("it goes to a place or a Transform3")) }
    }
    fn explore(&self, py: Python<'_>) -> PyResult<()> { self.send(py, Action::Explore) }
    fn stop(&self, py: Python<'_>) -> PyResult<()> { self.send(py, Action::Stop) }
    fn push(&self, py: Python<'_>, torques: Vec<f64>) -> PyResult<()> { self.send(py, Action::Joints(JointCommand::Torques(torques))) }
    #[pyo3(signature = (positions, feed_forward = None))]
    fn hold(&self, py: Python<'_>, positions: Vec<f64>, feed_forward: Option<Vec<f64>>) -> PyResult<()> { self.send(py, Action::Joints(JointCommand::Targets { positions, feed_forward })) }
}

/// All that was told in one go, in the shape of a simulation's `Report`.
#[pyclass(frozen, module = "thunderjaw.link")]
struct News { told: Vec<Tell>, time: f64, names: Arc<Vec<String>> }

impl News {
    fn of(session: &tl::Session, told: Vec<Tell>, names: &Arc<Vec<String>>) -> Self { Self { told, time: seconds(session.time()), names: names.clone() } }
    fn all<'a, O: 'a>(&'a self, pick: impl Fn(&'a Tell) -> Option<O> + 'a) -> Vec<O> { self.told.iter().filter_map(pick).collect() }
}

#[pymethods]
impl News {
    #[getter]
    fn time(&self) -> f64 { self.time }
    /// Of one sensor or of several, in the order they came.
    #[pyo3(signature = (*sensors))]
    fn readings_of(&self, py: Python<'_>, sensors: Vec<PyRef<'_, Mounted>>) -> PyResult<Vec<Stamped>> {
        let of = self.all(|tell| if let Tell::Reading(from, reading) = tell { sensors.iter().any(|sensor| sensor.index == *from).then_some(reading) } else { None });
        of.into_iter().map(|reading| sensors::stamped(py, reading)).collect()
    }
    /// The last that each robot has said of itself, by name.
    #[getter]
    fn telemetry(&self) -> std::collections::BTreeMap<String, Telemetry> {
        self.all(|tell| if let Tell::Telemetry(t) = tell { Some((self.names[usize::from(t.robot.0)].clone(), Telemetry(t.clone()))) } else { None }).into_iter().collect()
    }
    /// The last of it, if the session asked for the truth.
    #[getter]
    fn truth(&self) -> Option<Truth> { self.all(|tell| if let Tell::Truth(truth) = tell { Some(truth) } else { None }).last().map(|truth| Truth { truth: (*truth).clone(), names: self.names.clone() }) }
    /// Robots that have run into something, for a session that asked for the truth.
    #[getter]
    fn collisions(&self) -> Vec<(f64, String)> { self.all(|tell| if let Tell::Bump(time, robot, _) = tell { Some((seconds(*time), self.names[usize::from(robot.0)].clone())) } else { None }) }
    /// From robots in other programs, for a `FrontierBoard`.
    #[getter]
    fn posts(&self) -> Vec<Post> { self.all(|tell| if let Tell::Post(post) = tell { Some(Post(post.clone())) } else { None }) }
    /// Orders that were not taken, and why.
    #[getter]
    fn refused(&self) -> Vec<String> { self.all(|tell| if let Tell::Refused(why) = tell { Some(why.clone()) } else { None }) }
    /// How many readings and the like did not come, because this program reads too slowly.
    #[getter]
    fn left_out(&self) -> u32 { self.all(|tell| if let Tell::LeftOut(count) = tell { Some(*count) } else { None }).into_iter().sum() }
}

#[pyclass(frozen, module = "thunderjaw.link")]
struct Telemetry(tj::Telemetry);
#[pymethods]
impl Telemetry {
    #[getter]
    fn time(&self) -> f64 { seconds(self.0.time) }
    /// Where the robot thinks it is.
    #[getter]
    fn pose(&self) -> Transform3 { Transform3(self.0.pose) }
    #[getter]
    fn velocity(&self) -> VelocityCommand { VelocityCommand(self.0.velocity) }
    #[getter]
    fn activity(&self) -> Activity { Activity(self.0.activity.clone()) }
}

/// Where everything really is. Only a simulator can say this.
#[pyclass(frozen, module = "thunderjaw.link")]
struct Truth { truth: tj::GroundTruth, names: Arc<Vec<String>> }
#[pymethods]
impl Truth {
    #[getter]
    fn time(&self) -> f64 { seconds(self.truth.time) }
    fn pose(&self, robot: &str) -> PyResult<Transform3> {
        let place = self.names.iter().position(|name| name == robot).ok_or_else(|| PyKeyError::new_err(robot.to_owned()))?;
        Ok(Transform3(self.truth.robots[place].0))
    }
    /// Of every robot, a row each: the linear part first, along the robot's own axes.
    #[getter]
    fn velocities<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray2<f64>> {
        let rows: Vec<[f64; 6]> = self.truth.robots.iter().map(|(_, twist)| twist.to_vector().into()).collect();
        Array2::from_shape_fn((rows.len(), 6), |(k, i)| rows[k][i]).into_pyarray(py)
    }
    /// One number for the whole state, the same on every machine.
    #[getter]
    fn fingerprint(&self) -> u64 { self.truth.fingerprint }
}

/// Lets other programs drive a run. This program steps the server and no longer the run.
#[pyclass(frozen, module = "thunderjaw.link")]
struct Server { server: Mutex<tl::Server>, run: Py<Run> }

fn wait(seconds: f64) -> std::time::Duration { std::time::Duration::try_from_secs_f64(seconds).unwrap_or(std::time::Duration::ZERO) }

#[pymethods]
impl Server {
    /// Listens on this machine only, unless `at` says otherwise. Nobody is asked for a password.
    #[new]
    #[pyo3(signature = (run, at = tl::ADDRESS, *, truth = true, clock = true, most = 16, silence = 0.5))]
    fn new(run: Py<Run>, at: &str, truth: bool, clock: bool, most: usize, silence: f64) -> PyResult<Self> {
        let rules = Rules { truth, clock, most, ..Rules::default() };
        let mut server = run.get().inside(|run| tl::Server::listen(at, rules, run)).map_err(raise)?;
        server.silence = wait(silence);
        Ok(Self { server: Mutex::new(server), run })
    }

    /// Where it listens, for `Session(to=...)`. With port 0 in `at` it is one that was free.
    #[getter]
    fn address(&self) -> Option<String> { lock(&self.server).address().map(|at| at.to_string()) }
    #[getter]
    fn run(&self, py: Python<'_>) -> Py<Run> { self.run.clone_ref(py) }
    #[getter]
    fn sessions(&self) -> Vec<String> { lock(&self.server).host().sessions().map(|(_, name)| name.to_owned()).collect() }

    /// This program drives the robot with a pilot or a loop of its own. All orders for it then come in the report's `asked`.
    fn drives(&self, robot: &sim::Robot) { lock(&self.server).drives(robot.id); }

    /// Waits for so many sessions, and says if they came. The clock stands still meanwhile.
    #[pyo3(signature = (sessions = 1, seconds = 10.0))]
    fn wait_for(&self, py: Python<'_>, sessions: usize, seconds: f64) -> PyResult<bool> {
        let mut left = seconds;
        while left > 0.0 {
            if py.detach(|| self.run.get().inside(|run| lock(&self.server).wait_for(sessions, run, wait(left.min(0.1))))) { return Ok(true) }
            py.check_signals()?;
            left -= 0.1;
        }
        Ok(false)
    }

    /// One step of the run, once the clock may go on. `None` if it did not have to within `wait` seconds.
    #[pyo3(signature = (wait = 0.1))]
    fn step(&self, py: Python<'_>, wait: f64) -> PyResult<Option<Report>> {
        let step = || self.run.get().inside(|run| lock(&self.server).step(run, self::wait(wait)).map(|report| report.cloned()));
        Ok(py.detach(step).map_err(raise)?.map(Report))
    }

    /// Tells every session what a robot of this program is doing.
    fn tell(&self, robot: &sim::Robot, pose: Placed, velocity: &VelocityCommand, activity: Activity) {
        let time = self.run.get().inside(|run| run.simulation().clock().now());
        lock(&self.server).tell(tj::Telemetry { robot: robot.id, time, pose: pose.0, velocity: velocity.0, activity: activity.0 });
    }
    fn post(&self, post: &Post) { lock(&self.server).post(&post.0); }
    /// What robots in other programs have told since the last call.
    fn posted(&self) -> Vec<Post> { lock(&self.server).posted().into_iter().map(Post).collect() }
}

/// Lets a ground station or `pymavlink` command the robots, as systems 1, 2 and so on.
#[pyclass(frozen, module = "thunderjaw.link")]
struct MavlinkBridge(Mutex<tl::Bridge>);
#[pymethods]
impl MavlinkBridge {
    /// Takes the session over. `station` is where the ground station listens.
    #[new]
    #[pyo3(signature = (session, station = "127.0.0.1:14550"))]
    fn new(session: &Session, station: &str) -> PyResult<Self> {
        let inner = lock(&session.inner).take().ok_or_else(|| PyValueError::new_err("this session is closed"))?;
        tl::Bridge::new(inner, station).map(|bridge| Self(Mutex::new(bridge))).map_err(raise)
    }
    /// Carries over whatever there is, and waits up to `wait` seconds for the robots.
    #[pyo3(signature = (wait = 0.02))]
    fn step(&self, py: Python<'_>, wait: f64) -> PyResult<()> { py.detach(|| lock(&self.0).step(Duration::from_secs(wait))).map_err(raise) }
}
