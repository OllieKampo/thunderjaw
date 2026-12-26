use crate::convert::{self, ArrayLike, Placed};
use crate::core::{Shape, Transform3};
use crate::dynamics::{ArticulatedBody, Impulses, Machine, Soft};
use crate::tracking::TrackedObject;
use crate::sensors;
use numpy::{IntoPyArray, PyArray1, PyArray2, ToPyArray};
use pyo3::{exceptions::PyValueError, prelude::*};
use std::ops::{Deref, DerefMut};
use std::sync::{Mutex, MutexGuard, PoisonError};
use thunderjaw_core as tj;
use thunderjaw_sim as sim;

/// What Python finds in this area.
#[pymodule(name = "sim")]
pub mod area {
    #[pymodule_export]
    use super::{Ackermann, CartPole, Collision, DiffDrive, Dynamic, KinematicRobot, Mounted, Omni, Pendulum, Quadrotor, Report, Robot, Simulation, VelocityCommand, World, generate_office};
}

pub fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

/// A Python exception goes back out as itself. Anything else becomes a ValueError.
pub fn raise(error: sim::Error) -> PyErr {
    match error {
        sim::Error::Core(error) => convert::raise(error),
        sim::Error::Outside(error) => convert::outside(error),
        other => PyValueError::new_err(other.to_string()),
    }
}

/// An order for a robot: how to move, a place of two or three numbers, a pose, `"explore"` or `"stop"`.
pub struct Order(pub tj::Action);

impl<'a, 'py> FromPyObject<'a, 'py> for Order {
    type Error = PyErr;
    fn extract(order: Borrowed<'a, 'py, PyAny>) -> PyResult<Self> {
        if let Ok(velocity) = order.cast::<VelocityCommand>() { return Ok(Self(tj::Action::Velocity(velocity.get().0))) }
        if let Ok(word) = order.extract::<&str>() {
            return match word {
                "stop" => Ok(Self(tj::Action::Stop)),
                "explore" => Ok(Self(tj::Action::Explore)),
                other => Err(PyValueError::new_err(format!("no order is called {other:?}"))),
            };
        }
        if let Ok([x, y, z]) = order.extract::<[f64; 3]>() { return Ok(Self(tj::Action::Waypoint(tj::Point3::new(x, y, z)))) }
        if let Ok([x, y]) = order.extract::<[f64; 2]>() { return Ok(Self(tj::Action::Waypoint(tj::Point3::new(x, y, 0.0)))) }
        match order.extract::<Placed>() {
            Ok(pose) => Ok(Self(tj::Action::Goal(pose.0))),
            Err(_) => Err(pyo3::exceptions::PyTypeError::new_err("an order is a VelocityCommand, a place, a Transform3, \"explore\" or \"stop\"")),
        }
    }
}

/// The same the other way.
pub fn given(py: Python<'_>, order: &tj::Action) -> PyResult<Py<PyAny>> {
    use pyo3::IntoPyObjectExt;
    match order {
        tj::Action::Velocity(velocity) => VelocityCommand(*velocity).into_py_any(py),
        tj::Action::Waypoint(place) => <[f64; 3]>::from(place.coords).into_py_any(py),
        tj::Action::Goal(pose) => Transform3(*pose).into_py_any(py),
        tj::Action::Explore => "explore".into_py_any(py),
        tj::Action::Stop => "stop".into_py_any(py),
        other => format!("{other:?}").into_py_any(py), // for joints, which a control loop takes and not a pilot
    }
}

#[pyclass(frozen, eq, module = "thunderjaw.core")]
#[derive(Clone, Copy, PartialEq)]
pub struct VelocityCommand(pub tj::VelocityCommand<f64>);

#[pymethods]
impl VelocityCommand {
    #[new]
    #[pyo3(signature = (forward = 0.0, sideways = 0.0, up = 0.0, turn = 0.0))]
    fn new(forward: f64, sideways: f64, up: f64, turn: f64) -> Self {
        Self(tj::VelocityCommand { forward, sideways, up, turn })
    }
    #[getter]
    fn forward(&self) -> f64 { self.0.forward }
    #[getter]
    fn sideways(&self) -> f64 { self.0.sideways }
    #[getter]
    fn up(&self) -> f64 { self.0.up }
    #[getter]
    fn turn(&self) -> f64 { self.0.turn }
    fn __repr__(&self) -> String {
        let tj::VelocityCommand { forward, sideways, up, turn } = self.0;
        format!("VelocityCommand(forward={forward:.3}, sideways={sideways:.3}, up={up:.3}, turn={turn:.3})")
    }
}

#[pyclass(frozen, module = "thunderjaw.sim")]
pub struct World(Mutex<sim::World>);

impl From<sim::World> for World {
    fn from(world: sim::World) -> Self { Self(Mutex::new(world)) }
}

impl World {
    /// As it is at this moment, for work that goes on while Python runs.
    pub fn copy(&self) -> sim::World { lock(&self.0).clone() }
}

#[pymethods]
impl World {
    #[new]
    fn new() -> Self { Self(Mutex::new(sim::World::new())) }

    /// Puts a solid in, and gives its number.
    fn add(&self, shape: Shape, pose: Placed) -> u32 { lock(&self.0).add(sim::Solid::new(shape.0, pose.0)).0 }

    /// Makes the ground uneven: heights in rows along y, `cell` apart, the first one at `corner`.
    #[pyo3(signature = (heights, cell, *, corner = [0.0, 0.0]))]
    fn set_terrain(&self, heights: ArrayLike<'_>, cell: f64, corner: [f64; 2]) -> PyResult<()> {
        lock(&self.0).set_terrain(terrain(&heights, cell, corner)?).map_err(raise)
    }

    /// How high the ground is there, and which way it faces.
    fn ground_at<'py>(&self, py: Python<'py>, x: f64, y: f64) -> (f64, Bound<'py, PyArray1<f64>>) {
        let (height, normal) = lock(&self.0).ground_at(&tj::Point2::new(x, y));
        (height, normal.as_slice().to_pyarray(py))
    }

    /// How well everything here grips. `None` leaves it to the parts of each robot.
    #[getter]
    fn friction(&self) -> Option<f64> { lock(&self.0).friction }
    #[setter]
    fn set_friction(&self, friction: Option<f64>) { lock(&self.0).friction = friction; }

    fn add_box(&self, size: ArrayLike<'_>, pose: Placed) -> PyResult<()> {
        let shape = sim::Shape::Box { size: convert::vector3(&size)? };
        lock(&self.0).add(sim::Solid::new(shape, pose.0));
        Ok(())
    }

    /// The distance along the pose's x axis to the first thing in the way, or infinity.
    fn cast_ray(&self, pose: Placed, max_range: f64) -> f64 {
        let direction = pose.0.direction_to_parent(tj::Vector3::x());
        let hit = lock(&self.0).cast_ray(&pose.0.translation.into(), &direction, max_range);
        hit.map_or(f64::INFINITY, |hit| hit.range)
    }

    fn __len__(&self) -> usize { lock(&self.0).solids().count() }
}

pub fn terrain(heights: &ArrayLike<'_>, cell: f64, corner: [f64; 2]) -> PyResult<sim::Terrain> {
    let heights = convert::matrix(heights)?;
    Ok(sim::Terrain { heights: heights.row_iter().map(|row| row.iter().copied().collect()).collect(), cell, corner })
}

/// `sim.generate(...)` in the package: a world, and where to start and finish in it.
#[pyfunction]
fn generate_office(rooms: [u32; 2], size: [f64; 2], seed: u64) -> PyResult<(World, [f64; 2], [f64; 2])> {
    let place = sim::Place::Office { rooms, door_width: 1.0 };
    let made = sim::WorldGen { place, size, seed, robot_radius: 0.3 }.build().map_err(raise)?;
    Ok((World(Mutex::new(made.world)), made.start.into(), made.goal.into()))
}

#[pyclass(frozen, module = "thunderjaw.sim")]
pub struct DiffDrive(pub sim::DiffDrive<f64>);

#[pymethods]
impl DiffDrive {
    #[new]
    #[pyo3(signature = (wheel_base = 0.3, wheel_radius = 0.05, max_speed = 1.0))]
    fn new(wheel_base: f64, wheel_radius: f64, max_speed: f64) -> Self {
        let limits = sim::Limits { speed: max_speed, ..Default::default() };
        Self(sim::DiffDrive { wheel_base, wheel_radius, limits })
    }
}

#[pyclass(frozen, module = "thunderjaw.sim")]
pub struct Ackermann(pub sim::Ackermann<f64>);

#[pymethods]
impl Ackermann {
    #[new]
    #[pyo3(signature = (wheel_base = 0.5, max_steer = 0.6, max_speed = 1.0))]
    fn new(wheel_base: f64, max_steer: f64, max_speed: f64) -> Self {
        let limits = sim::Limits { speed: max_speed, ..Default::default() };
        Self(sim::Ackermann { wheel_base, max_steer, limits, ..Default::default() })
    }
}

#[pyclass(frozen, module = "thunderjaw.sim")]
pub struct Omni(pub sim::Omni<f64>);

#[pymethods]
impl Omni {
    #[new]
    fn new() -> Self { Self(Default::default()) }
}

#[pyclass(frozen, module = "thunderjaw.sim")]
pub struct Quadrotor;

#[pymethods]
impl Quadrotor {
    #[new]
    fn new() -> Self { Self }
}

/// The two plants give the same three things.
macro_rules! plant {
    ($name:ident, $size:literal, $($number:ident = $usual:literal),*) => {
        #[pyclass(frozen, module = "thunderjaw.sim")]
        pub struct $name(pub sim::$name<f64>);

        #[pymethods]
        impl $name {
            #[new]
            #[pyo3(signature = (*, $($number = $usual),*))]
            fn new($($number: f64),*) -> Self { Self(sim::$name { $($number),* }) }

            /// Which numbers of the state are angles.
            #[classattr]
            #[allow(non_snake_case)]
            fn ANGLES() -> Vec<usize> { <sim::$name as sim::Plant<$size>>::ANGLES.places().collect() }

            /// The state one step later, for a push on the first joint.
            fn after<'py>(&self, py: Python<'py>, state: [f64; $size], push: f64, dt: f64) -> Bound<'py, PyArray1<f64>> {
                sim::Plant::after(&self.0, &state.into(), push, tj::Duration::from_secs(dt)).as_slice().to_pyarray(py)
            }
            fn energy(&self, state: [f64; $size]) -> f64 { sim::Plant::energy(&self.0, &state.into()) }
        }
    };
}
plant!(Pendulum, 2, mass = 1.0, length = 1.0, friction = 0.0, max_torque = 10.0);
plant!(CartPole, 4, cart = 1.0, pole = 0.1, length = 1.0, cart_friction = 0.0, pole_friction = 0.0, max_force = 10.0);

/// A robot of links and joints from an MJCF or URDF file. `load` is kg strapped to its base.
#[pyclass(frozen, eq, module = "thunderjaw.sim")]
#[derive(Clone, PartialEq)]
pub struct Dynamic(pub sim::Dynamic);

#[pymethods]
impl Dynamic {
    #[new]
    #[pyo3(signature = (file, *, leave_out = vec![], posture = None, floating = false, gains = None, feet = vec![], load = None, load_at = [0.0; 3], contact = None))]
    #[expect(clippy::too_many_arguments)]
    fn new(file: std::path::PathBuf, leave_out: Vec<String>, posture: Option<String>, floating: bool, gains: Option<(f64, f64)>, feet: Vec<String>, load: Option<f64>, load_at: [f64; 3], contact: Option<&Bound<'_, PyAny>>) -> PyResult<Self> {
        let read = sim::Dynamic::from_file(file, &[]).map_err(raise)?;
        let gains = gains.map(|(stiffness, damping)| thunderjaw_dynamics::Gains { stiffness, damping });
        let contact = match contact {
            None => sim::ContactModel::default(),
            Some(given) if given.is_instance_of::<Impulses>() => sim::ContactModel::Hard(given.cast::<Impulses>()?.get().0),
            Some(given) => sim::ContactModel::Soft(given.cast::<Soft>()?.get().0),
        };
        Ok(Self(sim::Dynamic { leave_out, posture, floating, gains, feet, contact, load: load.map(|mass| sim::Load { mass, at: load_at, ..sim::Load::default() }), ..read }))
    }
}

fn moving(machine: thunderjaw_dynamics::Machine, at: tj::Transform3, joints: Vec<f64>) -> PyResult<sim::DynamicRobot> {
    let mut state = machine.body().at_rest(at);
    if !joints.is_empty() { state.positions = joints }
    sim::DynamicRobot::new(machine, state).map_err(raise)
}

fn standing<P: sim::Plant<N>, const N: usize>(plant: P, at: tj::Transform3, joints: &[f64]) -> PyResult<sim::Standing<P, N>> {
    let mut state = tj::Vector::<f64, N>::zeros();
    match joints.len() {
        0 => {}
        given if given == N / 2 => state.as_mut_slice()[..N / 2].copy_from_slice(joints),
        given => return Err(PyValueError::new_err(format!("a {} needs {} number(s) in joints, not {given}", P::NAME, N / 2))),
    }
    Ok(sim::Standing::new(plant, at, state))
}

/// The base class for a robot written in Python. A subclass gives `twist`.
#[pyclass(subclass, module = "thunderjaw.sim")]
pub struct KinematicRobot;

#[pymethods]
impl KinematicRobot {
    #[new]
    #[pyo3(signature = (*_args, **_kwargs))]
    fn new(_args: &Bound<'_, PyAny>, _kwargs: Option<&Bound<'_, PyAny>>) -> Self { Self }
}

/// The Rust side of it: one more `Drive`, which asks Python.
struct PythonDrive(Py<PyAny>);

impl sim::Drive<f64> for PythonDrive {
    const NAME: &'static str = "robot written in Python";
    type State = (); // the Python object keeps its own

    fn twist(
        &self,
        _: &mut (),
        order: &tj::VelocityCommand<f64>,
        now: &tj::Twist3<f64>,
        dt: f64,
    ) -> sim::Result<tj::Twist3<f64>> {
        Python::attach(|py| {
            let now: [f64; 6] = now.to_vector().into();
            let twist = self.0.call_method1(py, "twist", (VelocityCommand(*order), now, dt))?;
            let twist: [f64; 6] = twist.extract(py)?;
            Ok(tj::Twist3::from_vector(&twist.into()))
        })
        .map_err(|error: PyErr| sim::Error::Outside(Box::new(error)))
    }
}

#[pyclass(frozen, get_all, module = "thunderjaw.sim")]
pub struct Collision {
    time: f64,
    robot: u16,
    point: [f64; 3],
    speed: f64,
}

/// A simulation by itself, or the one inside a run, which its script and checks go with.
pub enum Held {
    Alone(Box<sim::Simulation<f64>>),
    Run(Box<sim::Run<f64>>),
    Lockstep(Box<sim::Lockstep<f64>>),
}

impl Held {
    fn advance(&mut self, time: tj::Duration) -> sim::Result<sim::Report<f64>> {
        match self {
            Self::Alone(simulation) => simulation.run(time),
            Self::Run(run) => run.advance(time),
            Self::Lockstep(robot) => robot.run_mut().advance(time),
        }
    }
}

impl Deref for Held {
    type Target = sim::Simulation<f64>;
    fn deref(&self) -> &Self::Target {
        match self {
            Self::Alone(simulation) => simulation,
            Self::Run(run) => run.simulation(),
            Self::Lockstep(robot) => robot.run().simulation(),
        }
    }
}

impl DerefMut for Held {
    fn deref_mut(&mut self) -> &mut Self::Target {
        match self {
            Self::Alone(simulation) => simulation,
            Self::Run(run) => run.simulation_mut(),
            Self::Lockstep(robot) => robot.run_mut().simulation_mut(),
        }
    }
}

#[pyclass(frozen, module = "thunderjaw.sim")]
pub struct Simulation(pub Mutex<Held>);

#[pymethods]
impl Simulation {
    #[new]
    #[pyo3(signature = (world, *, step = 0.002, seed = 0))]
    fn new(world: &World, step: f64, seed: u64) -> Self {
        let world = lock(&world.0).clone();
        let simulation = sim::Simulation::new(world, tj::Duration::from_secs(step), seed);
        Self(Mutex::new(Held::Alone(Box::new(simulation))))
    }

    /// `joints` is where each joint begins, for a robot that has them.
    #[pyo3(signature = (name, model, start, *, joints = vec![]))]
    fn add_robot(slf: &Bound<'_, Self>, name: &str, model: &Bound<'_, PyAny>, start: Placed, joints: Vec<f64>) -> PyResult<Robot> {
        let mut inner = lock(&slf.get().0);
        let at = start.0;
        let id = if let Ok(m) = model.cast::<DiffDrive>() {
            inner.add_robot(name, sim::Kinematic::new(m.get().0, at))
        } else if let Ok(m) = model.cast::<Omni>() {
            inner.add_robot(name, sim::Kinematic::new(m.get().0, at))
        } else if let Ok(m) = model.cast::<Ackermann>() {
            inner.add_robot(name, sim::Kinematic::new(m.get().0, at))
        } else if let Ok(m) = model.cast::<Pendulum>() {
            inner.add_robot(name, standing(m.get().0, at, &joints)?)
        } else if let Ok(m) = model.cast::<CartPole>() {
            inner.add_robot(name, standing(m.get().0, at, &joints)?)
        } else if model.cast::<Quadrotor>().is_ok() {
            inner.add_robot(name, sim::Flying::new(sim::Quadrotor::default(), at))
        } else if let Ok(m) = model.cast::<Dynamic>() {
            inner.add_robot(name, m.get().0.robot(at, &joints).map_err(raise)?)
        } else if let Ok(m) = model.cast::<ArticulatedBody>() {
            inner.add_robot(name, moving(thunderjaw_dynamics::Machine::new((*m.get().now()).clone()), at, joints)?)
        } else if let Ok(m) = model.cast::<Machine>() {
            inner.add_robot(name, moving(m.get().0.clone(), at, joints)?)
        } else if model.cast::<KinematicRobot>().is_ok() {
            inner.add_robot(name, sim::Kinematic::new(PythonDrive(model.clone().unbind()), at))
        } else {
            return Err(pyo3::exceptions::PyTypeError::new_err("not a robot model"));
        };
        Ok(Robot { simulation: slf.clone().unbind(), id: id.map_err(raise)? })
    }

    /// Runs without holding the interpreter, so other Python threads carry on.
    fn run(&self, py: Python<'_>, seconds: f64) -> PyResult<Report> {
        let time = tj::Duration::from_secs(seconds);
        py.detach(|| lock(&self.0).advance(time)).map(Report).map_err(raise)
    }

    /// One step, and what happened in it.
    pub fn step(&self) -> PyResult<Report> {
        let mut inner = lock(&self.0);
        let step = inner.clock().step();
        inner.advance(step).map(Report).map_err(raise)
    }

    /// It keeps its speed and its turn rate, apart from random pushes.
    #[pyo3(signature = (position, velocity, *, turn = 0.0, push = 0.0))]
    fn add_target(&self, position: ArrayLike<'_>, velocity: ArrayLike<'_>, turn: f64, push: f64) -> PyResult<()> {
        let (position, velocity) = (convert::vector3(&position)?.into(), convert::vector3(&velocity)?);
        let motion = sim::TargetMotion::Wander { turn, push };
        lock(&self.0).add_target(position, velocity, motion);
        Ok(())
    }

    /// Somebody who walks from place to place and back to the first, over and over. With a
    /// `reactivity` of 1 they stop for a robot in their way, and with 0 they never do.
    #[pyo3(signature = (places, *, speed = 1.0, reactivity = 0.0, height = 1.75))]
    fn add_person(&self, places: Vec<[f64; 2]>, speed: f64, reactivity: f64, height: f64) -> PyResult<()> {
        let wrong = "a person needs two places or more, and a speed above zero";
        if places.len() < 2 || !(speed > 0.0) { return Err(PyValueError::new_err(wrong)) }
        let mut corners = vec![];
        let (mut time, mut last) = (0.0, tj::Point3::new(places[0][0], places[0][1], 0.0));
        for [x, y] in places.iter().chain(&places[..1]).copied() {
            let next = tj::Point3::new(x, y, 0.0);
            time += (next - last).norm() / speed;
            corners.push((tj::Duration::from_secs(time), next));
            last = next;
        }
        lock(&self.0).add_mover(sim::Figure::Person { height }, sim::Route::Corners { corners, looped: true }, reactivity);
        Ok(())
    }

    /// Where each person truly is, and how they truly move.
    #[getter]
    fn people(&self) -> Vec<TrackedObject> {
        let known = |(id, mover): (usize, &sim::Mover)| tj::TrackedObject { id: tj::TrackId(id as u32), position: mover.position, velocity: mover.velocity, covariance: tj::Matrix::zeros() };
        lock(&self.0).movers().iter().enumerate().map(known).map(TrackedObject).collect()
    }

    /// Where each target truly is, one row each.
    #[getter]
    fn targets<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray2<f64>> {
        let held = lock(&self.0);
        numpy::ndarray::Array2::from_shape_fn((held.targets().len(), 3), |(row, axis)| held.targets()[row].position[axis]).into_pyarray(py)
    }

    fn add_landmark(&self, position: ArrayLike<'_>) -> PyResult<u32> {
        Ok(lock(&self.0).add_landmark(convert::vector3(&position)?.into()))
    }

    fn switch_faults(&self, on: bool) { lock(&self.0).switch_faults(on); }

    #[getter]
    pub fn time(&self) -> f64 { (lock(&self.0).clock().now() - tj::Time::ZERO).as_secs() }

    pub fn robot(slf: &Bound<'_, Self>, name: &str) -> PyResult<Robot> {
        let id = lock(&slf.get().0).find_robot(name).map_err(raise)?;
        Ok(Robot { simulation: slf.clone().unbind(), id })
    }

    /// By its full name, as in `rover/lidar`.
    pub fn sensor(&self, name: &str) -> PyResult<Mounted> {
        let place = lock(&self.0).sensor_names().position(|known| known == name);
        let index = place.ok_or_else(|| raise(sim::Error::NoSuchName(name.to_owned())))? as u16;
        Ok(Mounted { index, name: name.to_owned() })
    }

    fn fingerprint(&self) -> u64 { lock(&self.0).fingerprint() }
}

/// What happened in one step, or in a whole run.
#[pyclass(frozen, module = "thunderjaw.sim")]
pub struct Report(pub sim::Report<f64>);

#[pymethods]
impl Report {
    #[getter]
    fn time(&self) -> f64 { (self.0.time - tj::Time::ZERO).as_secs() }

    #[getter]
    fn collisions(&self) -> Vec<Collision> {
        let one = |c: &sim::Collision| Collision {
            time: (c.time - tj::Time::ZERO).as_secs(),
            robot: c.robot.0,
            point: c.touch.point.coords.into(),
            speed: c.speed,
        };
        self.0.collisions.iter().map(one).collect()
    }

    /// Orders that this program has to carry out, such as goals from the script: the robot's number,
    /// and what `Pilot.take` takes.
    #[getter]
    fn asked(&self, py: Python<'_>) -> PyResult<Vec<(u16, Py<PyAny>)>> {
        self.0.asked.iter().map(|(robot, order)| Ok((robot.0, given(py, order)?))).collect()
    }

    /// What was put into the world since the last report: each shape, and where it is.
    #[getter]
    fn put(&self) -> Vec<(Shape, Transform3)> { self.0.put.iter().map(|solid| (Shape(solid.shape), Transform3(solid.at))).collect() }

    /// Of one sensor or of several, in the order they came.
    #[pyo3(signature = (*sensors))]
    fn readings_of(&self, py: Python<'_>, sensors: Vec<PyRef<'_, Mounted>>) -> PyResult<Vec<sensors::Stamped>> {
        let of = self.0.readings.iter().filter(|(from, _)| sensors.iter().any(|sensor| sensor.index == *from));
        of.map(|(_, reading)| sensors::stamped(py, reading)).collect()
    }
}

/// A sensor on a robot. It says whose readings to ask a report for.
#[pyclass(frozen, module = "thunderjaw.sim")]
pub struct Mounted {
    pub index: u16,
    #[pyo3(get)]
    pub name: String,
}

/// One robot of a simulation. It keeps the simulation alive for as long as it is held.
#[pyclass(frozen, module = "thunderjaw.sim")]
pub struct Robot {
    simulation: Py<Simulation>,
    pub id: tj::RobotId,
}

impl Robot {
    fn send(&self, order: tj::Action) -> PyResult<()> { lock(&self.simulation.get().0).send(self.id, order).map_err(raise) }
}

#[pymethods]
impl Robot {
    /// Its place in the simulation, counted from zero. Reports and boards know it by this.
    #[getter]
    fn number(&self) -> u16 { self.id.0 }

    fn drive(&self, command: &VelocityCommand) -> PyResult<()> { self.send(tj::Action::Velocity(command.0)) }
    /// One torque or force for each joint, held until the next order.
    fn push(&self, torques: Vec<f64>) -> PyResult<()> { self.send(tj::Action::Joints(tj::JointCommand::Torques(torques))) }
    /// One place for each joint, for its motor to hold, and a torque to add to what that takes.
    #[pyo3(signature = (positions, feed_forward = None))]
    fn hold(&self, positions: Vec<f64>, feed_forward: Option<Vec<f64>>) -> PyResult<()> { self.send(tj::Action::Joints(tj::JointCommand::Targets { positions, feed_forward })) }
    fn stop(&self) -> PyResult<()> { self.send(tj::Action::Stop) }

    /// Something outside pushes it, with this force along the world's axes and for this long.
    #[pyo3(signature = (force, seconds, *, on = None))]
    fn shove(&self, force: ArrayLike<'_>, seconds: f64, on: Option<String>) -> PyResult<()> {
        let shove = sim::Shove { force: convert::vector3(&force)?, time: tj::Duration::from_secs(seconds), on };
        lock(&self.simulation.get().0).push(self.id, shove).map_err(raise)
    }

    #[pyo3(signature = (name, sensor, *, hz, at = None, faults = None))]
    fn mount(
        &self,
        name: &str,
        sensor: &Bound<'_, PyAny>,
        hz: f64,
        at: Option<Placed>,
        faults: Option<&sensors::Faults>,
    ) -> PyResult<Mounted> {
        let at = at.map_or(tj::Transform3::identity(), |at| at.0);
        let faults = faults.map_or(Default::default(), |faults| faults.0);
        let mut inner = lock(&self.simulation.get().0);
        let index = sensors::mount(&mut inner, self.id, name, at, hz, sensor, faults)?;
        Ok(Mounted { index, name: name.to_owned() })
    }

    #[getter]
    fn pose(&self) -> Transform3 {
        Transform3(lock(&self.simulation.get().0).robot(self.id).expect("robots stay").state().pose)
    }

    /// Where the joints truly are, and how fast they truly move.
    #[getter]
    fn joints(&self) -> Option<sensors::JointState> {
        Some(sensors::JointState(lock(&self.simulation.get().0).robot(self.id).expect("robots stay").joints()?.clone()))
    }

    /// How the world truly pushes each foot.
    #[getter]
    fn feet(&self) -> Option<sensors::FootContacts> {
        Some(sensors::FootContacts(lock(&self.simulation.get().0).robot(self.id).expect("robots stay").feet()?.clone()))
    }

    #[getter]
    fn velocity<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        let inner = lock(&self.simulation.get().0);
        inner.robot(self.id).expect("robots stay").state().velocity().as_slice().to_pyarray(py)
    }
}
