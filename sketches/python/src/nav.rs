//! `thunderjaw.nav`. The bounds decide between 2D and 3D: two rows of two numbers or of three.
use crate::control::{PurePursuit, Stanley};
use crate::convert::{ArrayLike, Placed, array2, vector3};
use crate::core::{Path, Transform3};
use crate::filters::{self, DeadReckoning, inertial::{ImuNoise, Inertial}};
use crate::planning::{self, DynamicWindow, Method, Of, Seen, Smooth, SpeedLimits};
use crate::sensors::{ImuSample, Odometry, PositionFix, Stamped};
use crate::sim::{VelocityCommand, lock};
use crate::tracking::TrackedObject;
use numpy::{PyArray1, PyArray2, PyUntypedArrayMethods, ToPyArray};
use pyo3::{exceptions::{PyTypeError, PyValueError}, prelude::*};
use std::sync::{Arc, Mutex};
use thunderjaw_control::Tracker;
use thunderjaw_core::{self as tj, Bounds, Duration, ImuNoise as Noise, Occupancy, Time, Transform3 as Pose, Vector3};
use thunderjaw_nav::{self as tn, Around, Failure, Heard, Motion, State};
use thunderjaw_planning::{Smooth as Smoothing, SpeedLimits as Limits};

/// What Python finds in this area.
#[pymodule(name = "nav")]
pub mod area {
    #[pymodule_export]
    use super::{Drift, Estimate, Found, Goal, Navigator, PoseFusion, Search, Trip, Whereabouts};
}

pub fn raise(error: tn::Error) -> PyErr {
    match error {
        tn::Error::Filter(error) => filters::raise(error),
        other => PyValueError::new_err(other.to_string()),
    }
}

/// Anything here that is one thing on the ground and another in the air.
pub enum Either<A, B> { Flat(A), Space(B) }
use Either::{Flat, Space};

/// The same words for both.
macro_rules! both {
    ($what:expr, $name:pat => $then:expr) => { match $what { Flat($name) => $then, Space($name) => $then } };
}

pub fn other_axes() -> PyErr { PyValueError::new_err("one of these is in 2D and the other in 3D") }

// --- the navigator

/// A place of two or three numbers, and the heading there if it matters.
#[pyclass(frozen, get_all, module = "thunderjaw.nav")]
struct Goal { place: Vec<f64>, heading: Option<f64>, within: f64, turned: f64 }

#[pymethods]
impl Goal {
    #[new]
    #[pyo3(signature = (place, *, heading = None, within = 0.1, turned = 0.05))]
    fn new(place: Vec<f64>, heading: Option<f64>, within: f64, turned: f64) -> Self { Self { place, heading, within, turned } }
}

impl Goal {
    fn of<const D: usize>(&self) -> PyResult<tn::Goal<D>> {
        let place: [f64; D] = self.place.clone().try_into().map_err(|_| other_axes())?;
        Ok(tn::Goal { heading: self.heading, within: self.within, turned: self.turned, ..tn::Goal::at(place) })
    }
}

/// Settings only, so one navigator can take many robots at once.
#[pyclass(frozen, module = "thunderjaw.nav")]
pub struct Navigator(pub Either<Arc<tn::Navigator<2>>, tn::Navigator<3>>);

/// Either tracker.
struct Keeps(Box<dyn Tracker>);
impl<'a, 'py> FromPyObject<'a, 'py> for Keeps {
    type Error = PyErr;
    fn extract(given: Borrowed<'a, 'py, PyAny>) -> PyResult<Self> {
        if let Ok(t) = given.cast::<PurePursuit>() { return Ok(Self(Box::new(t.get().0))) }
        if let Ok(t) = given.cast::<Stanley>() { return Ok(Self(Box::new(t.get().0))) }
        Err(PyTypeError::new_err("the tracker is one of thunderjaw.control"))
    }
}

#[pymethods]
impl Navigator {
    #[new]
    #[pyo3(signature = (
        planner, tracker, *, radius, bounds, window = None, smooth = Some(Smooth(Smoothing::default())), limits = SpeedLimits(Limits::default()),
        room = 0.05, pivots = true, off = 0.3, patience = 10.0, refresh = 1.0, lead = 0.0, nodes = 1_000_000,
    ))]
    #[expect(clippy::too_many_arguments)]
    fn new(
        planner: Method, tracker: Keeps, radius: f64, bounds: ArrayLike<'_>, window: Option<DynamicWindow>, smooth: Option<Smooth>,
        limits: SpeedLimits, room: f64, pivots: bool, off: f64, patience: f64, refresh: f64, lead: f64, nodes: u64,
    ) -> PyResult<Self> {
        macro_rules! made {
            () => {
                tn::Navigator {
                    planner: planner.boxed(), tracker: tracker.0, window: window.map(|w| w.0), smooth: smooth.map(|s| s.0), limits: limits.0,
                    bounds: planning::bounds(&bounds)?, radius, room, pivots, off, patience: Duration::from_secs(patience),
                    refresh: Duration::from_secs(refresh), lead: Duration::from_secs(lead), nodes,
                }
            };
        }
        Ok(Self(if bounds.shape().last() == Some(&3) { Space(made!()) } else { Flat(Arc::new(made!())) }))
    }

    fn start(&self, goal: &Goal) -> PyResult<Trip> {
        Ok(Trip(match &self.0 {
            Flat(navigator) => Flat(Mutex::new(navigator.start(goal.of()?).map_err(raise)?)),
            Space(navigator) => Space(Mutex::new(navigator.start(goal.of()?).map_err(raise)?)),
        }))
    }

    /// One step that does everything, searches included.
    #[pyo3(signature = (trip, pose, world, dt, *, changed = vec![], points = None, tracks = vec![]))]
    #[expect(clippy::too_many_arguments)]
    fn step(
        &self, py: Python<'_>, trip: &Trip, pose: Placed, world: &Bound<'_, PyAny>, dt: f64, changed: Vec<ArrayLike<'_>>,
        points: Option<ArrayLike<'_>>, tracks: Vec<PyRef<'_, TrackedObject>>,
    ) -> PyResult<VelocityCommand> {
        let told = Told { pose: pose.0, world, dt, changed, points, tracks };
        match (&self.0, &trip.0) {
            (Flat(navigator), Flat(trip)) => told.step(py, navigator, trip, tn::Navigator::step),
            (Space(navigator), Space(trip)) => told.step(py, navigator, trip, tn::Navigator::step),
            _ => Err(other_axes()),
        }
    }

    /// The same without searching, so it is always quick. Ask `search` after every step.
    #[pyo3(signature = (trip, pose, world, dt, *, changed = vec![], points = None, tracks = vec![]))]
    #[expect(clippy::too_many_arguments)]
    fn drive(
        &self, py: Python<'_>, trip: &Trip, pose: Placed, world: &Bound<'_, PyAny>, dt: f64, changed: Vec<ArrayLike<'_>>,
        points: Option<ArrayLike<'_>>, tracks: Vec<PyRef<'_, TrackedObject>>,
    ) -> PyResult<VelocityCommand> {
        let told = Told { pose: pose.0, world, dt, changed, points, tracks };
        match (&self.0, &trip.0) {
            (Flat(navigator), Flat(trip)) => told.step(py, navigator, trip, tn::Navigator::drive),
            (Space(navigator), Space(trip)) => told.step(py, navigator, trip, tn::Navigator::drive),
            _ => Err(other_axes()),
        }
    }

    /// The search that the trip needs now, or `None`.
    fn search(slf: &Bound<'_, Self>, trip: &Trip) -> PyResult<Option<Search>> {
        let search = match (&slf.get().0, &trip.0) {
            (Flat(navigator), Flat(trip)) => navigator.search(&mut lock(trip)).map(|search| Flat(Mutex::new(Some(search)))),
            (Space(navigator), Space(trip)) => navigator.search(&mut lock(trip)).map(|search| Space(Mutex::new(Some(search)))),
            _ => return Err(other_axes()),
        };
        Ok(search.map(|search| Search { navigator: slf.clone().unbind(), search }))
    }

    fn take(&self, trip: &Trip, found: &Found) -> PyResult<()> {
        let once = || PyValueError::new_err("what this search found has been taken already");
        match (&self.0, &trip.0, &found.0) {
            (Flat(navigator), Flat(trip), Flat(found)) => navigator.take(&mut lock(trip), lock(found).take().ok_or_else(once)?),
            (Space(navigator), Space(trip), Space(found)) => navigator.take(&mut lock(trip), lock(found).take().ok_or_else(once)?),
            _ => return Err(other_axes()),
        }
        Ok(())
    }
}

/// What the caller says about one step.
struct Told<'a, 'py> {
    pose: Pose, world: &'a Bound<'py, PyAny>, dt: f64, changed: Vec<ArrayLike<'py>>,
    points: Option<ArrayLike<'py>>, tracks: Vec<PyRef<'py, TrackedObject>>,
}

type Step<const D: usize> = fn(&tn::Navigator<D>, &mut tn::Trip<D>, &Pose, &Around<D>, Duration) -> tn::Result<tj::VelocityCommand>;

impl Told<'_, '_> {
    fn step<const D: usize>(self, py: Python<'_>, navigator: &tn::Navigator<D>, trip: &Mutex<tn::Trip<D>>, step: Step<D>) -> PyResult<VelocityCommand>
    where Of: planning::Dimension<D>, thunderjaw_sim::World: Occupancy<D> {
        let (world, points) = (Seen::new(self.world)?, planning::rows::<D>(self.points.as_ref())?);
        let changed: Vec<Bounds<D>> = self.changed.iter().map(planning::bounds).collect::<PyResult<_>>()?;
        let tracks: Vec<_> = self.tracks.iter().map(|track| track.0).collect();
        let (world, pose, dt) = (world.occupancy::<D>()?, self.pose, Duration::from_secs(self.dt));
        let step = || step(navigator, &mut lock(trip), &pose, &Around::new(&*world).changed(&changed).points(&points).tracks(&tracks), dt);
        py.detach(step).map(VelocityCommand).map_err(raise)
    }
}

/// One robot on its way to one goal.
#[pyclass(frozen, module = "thunderjaw.nav")]
struct Trip(Either<Mutex<tn::Trip<2>>, Mutex<tn::Trip<3>>>);

impl Trip {
    fn status(&self) -> tn::Status { both!(&self.0, trip => lock(trip).status()) }
}

#[pymethods]
impl Trip {
    #[getter]
    fn state(&self) -> &'static str {
        match self.status().state {
            State::Searching => "searching",
            State::Driving => "driving",
            State::Blocked => "blocked",
            State::Turning => "turning",
            State::Arrived => "arrived",
            State::Failed(_) => "failed",
        }
    }
    /// Why it failed: `"stuck"`, or what the planner said.
    #[getter]
    fn why(&self) -> Option<&'static str> {
        match self.status().state {
            State::Failed(Failure::Stuck) => Some("stuck"),
            State::Failed(Failure::NoWay(why)) => Some(planning::name(why)),
            _ => None,
        }
    }
    #[getter]
    fn is_over(&self) -> bool { self.status().state.is_over() }
    #[getter]
    fn left(&self) -> f64 { self.status().left }
    /// In seconds, or `None` if it is not on its way.
    #[getter]
    fn time_left(&self) -> Option<f64> { self.status().time.map(|time| time.as_secs()) }
    #[getter]
    fn off(&self) -> f64 { self.status().off }
    #[getter]
    fn searches(&self) -> u32 { self.status().searches }
    #[getter]
    fn path(&self) -> Option<Path> { both!(&self.0, trip => lock(trip).path().cloned()).map(Path) }
    fn __repr__(&self) -> String { format!("Trip({}, {:.1} m left)", self.state(), self.status().left) }
}

/// A search to run on another thread. It does not hold up Python while it runs.
#[pyclass(frozen, module = "thunderjaw.nav")]
struct Search { navigator: Py<Navigator>, search: Either<Once<tn::Search<2>>, Once<tn::Search<3>>> }
#[pyclass(frozen, module = "thunderjaw.nav")]
struct Found(Either<Once<tn::Found<2>>, Once<tn::Found<3>>>);

type Once<T> = Mutex<Option<T>>;

#[pymethods]
impl Search {
    fn run(&self, py: Python<'_>, world: &Bound<'_, PyAny>) -> PyResult<Found> {
        let (world, once) = (Seen::new(world)?, || PyValueError::new_err("this search has been run already"));
        Ok(Found(match (&self.navigator.get().0, &self.search) {
            (Flat(navigator), Flat(search)) => {
                let (search, world) = (lock(search).take().ok_or_else(once)?, world.occupancy::<2>()?);
                Flat(Mutex::new(Some(py.detach(|| search.run(navigator, &*world)))))
            }
            (Space(navigator), Space(search)) => {
                let (search, world) = (lock(search).take().ok_or_else(once)?, world.occupancy::<3>()?);
                Space(Mutex::new(Some(py.detach(|| search.run(navigator, &*world)))))
            }
            _ => return Err(other_axes()),
        }))
    }
}

// --- where the robot is

/// How far a GPS wanders, and for how long.
#[pyclass(frozen, get_all, from_py_object, module = "thunderjaw.nav")]
#[derive(Clone)]
struct Drift { size: f64, memory: f64 }
#[pymethods]
impl Drift {
    #[new]
    fn new(size: f64, memory: f64) -> Self { Self { size, memory } }
}

#[pyclass(frozen, module = "thunderjaw.nav")]
struct PoseFusion(tn::PoseFusion);

/// Everything heard so far.
#[pyclass(frozen, module = "thunderjaw.nav")]
struct Whereabouts(Mutex<tn::Whereabouts>);

#[pyclass(frozen, module = "thunderjaw.nav")]
struct Estimate(tn::Estimate);

#[pymethods]
impl PoseFusion {
    /// For wheels on a level floor. `gyro=None` is for a robot that has none.
    #[new]
    #[pyo3(signature = (*, wheels = None, gyro = Some(ImuNoise(Noise::small_gyro())), antenna = None, imu = None, drift = None, gate = 0.999, give_in = 20.0, late = 0.5))]
    #[expect(clippy::too_many_arguments)]
    fn new(
        wheels: Option<&DeadReckoning>, gyro: Option<ImuNoise>, antenna: Option<ArrayLike<'_>>, imu: Option<Placed>, drift: Option<Drift>,
        gate: f64, give_in: f64, late: f64,
    ) -> PyResult<Self> {
        let motion = Motion::Wheels { wheels: wheels.map(|w| w.0).unwrap_or_default(), gyro: gyro.map(|g| g.0) };
        Self::with(motion, antenna, imu, drift, gate, give_in, late)
    }

    /// For something that carries an IMU through space, such as a quadrotor.
    #[staticmethod]
    #[pyo3(signature = (motion = None, *, antenna = None, imu = None, drift = None, gate = 0.999, give_in = 20.0, late = 0.5))]
    fn inertial(
        motion: Option<&Inertial>, antenna: Option<ArrayLike<'_>>, imu: Option<Placed>, drift: Option<Drift>, gate: f64, give_in: f64, late: f64,
    ) -> PyResult<Self> {
        Self::with(Motion::Imu(motion.map(|m| m.0).unwrap_or_default()), antenna, imu, drift, gate, give_in, late)
    }

    /// From a first fix of the antenna, before the robot moves.
    fn start(&self, first: &Stamped, heading: f64, deviation: f64, py: Python<'_>) -> PyResult<Whereabouts> {
        let fix = first.value.bind(py).cast::<PositionFix>().map_err(|_| PyTypeError::new_err("it starts from a Stamped PositionFix"))?;
        let first = stamped(at(first.time), fix.get().0);
        Ok(Whereabouts(Mutex::new(self.0.start(&first, heading, deviation).map_err(raise)?)))
    }

    /// What became of the reading: `"used"`, `"refused"`, `"too_late"`, `"again"` or `"no_use"`.
    fn hear(&self, whereabouts: &Whereabouts, reading: &Stamped, py: Python<'_>) -> PyResult<&'static str> {
        let (value, time, mut kept) = (reading.value.bind(py), at(reading.time), lock(&whereabouts.0));
        let heard = if let Ok(v) = value.cast::<Odometry>() {
            self.0.hear(&mut kept, &stamped(time, v.get().0))
        } else if let Ok(v) = value.cast::<ImuSample>() {
            self.0.hear(&mut kept, &stamped(time, v.get().0))
        } else if let Ok(v) = value.cast::<PositionFix>() {
            self.0.hear(&mut kept, &stamped(time, v.get().0))
        } else {
            Ok(Heard::NoUse)
        };
        Ok(match heard.map_err(raise)? {
            Heard::Used => "used",
            Heard::Refused => "refused",
            Heard::TooLate => "too_late",
            Heard::Again => "again",
            Heard::NoUse => "no_use",
        })
    }

    /// `None` for a moment before everything it still knows.
    #[pyo3(signature = (whereabouts, time = None))]
    fn at(&self, whereabouts: &Whereabouts, time: Option<f64>) -> Option<Estimate> {
        let kept = lock(&whereabouts.0);
        self.0.at(&kept, time.map_or(kept.time(), at)).map(Estimate)
    }
}

impl PoseFusion {
    fn with(motion: Motion, antenna: Option<ArrayLike<'_>>, imu: Option<Placed>, drift: Option<Drift>, gate: f64, give_in: f64, late: f64) -> PyResult<Self> {
        Ok(Self(tn::PoseFusion {
            motion,
            antenna: antenna.map_or(Ok(Vector3::zeros()), |at| vector3(&at))?,
            imu: imu.map_or(Pose::identity(), |imu| imu.0),
            drift: drift.map(|d| tn::Drift { size: d.size, memory: Duration::from_secs(d.memory) }),
            gate, give_in: Duration::from_secs(give_in), late: Duration::from_secs(late),
        }))
    }
}

/// Python's readings carry no frame. They are taken to come from this robot's own sensors.
fn stamped<M>(time: Time, value: M) -> tj::Stamped<M> { tj::Stamped { time, frame: tj::FrameId::named("body"), value } }

fn at(seconds: f64) -> Time { Time::ZERO + Duration::from_secs(seconds) }

#[pymethods]
impl Whereabouts {
    #[getter]
    fn time(&self) -> f64 { (lock(&self.0).time() - Time::ZERO).as_secs() }
    fn __copy__(&self) -> Self { Self(Mutex::new(lock(&self.0).clone())) }
}

#[pymethods]
impl Estimate {
    #[getter]
    fn pose(&self) -> Transform3 { Transform3(self.0.pose) }
    #[getter]
    fn twist<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> { self.0.twist.to_vector().as_slice().to_pyarray(py) }
    #[getter]
    fn covariance<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray2<f64>> { array2(py, &self.0.covariance) }
    /// How far off each number usually is: x, y and z, and the turns about them.
    #[getter]
    fn deviations<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> { self.0.covariance.diagonal().map(f64::sqrt).as_slice().to_pyarray(py) }
}
