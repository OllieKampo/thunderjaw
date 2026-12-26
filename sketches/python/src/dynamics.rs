//! `thunderjaw.dynamics`. Joints and places go by their names here, and six numbers are a motion or
//! a push with the straight part first.
use crate::convert::{ArrayLike, Placed, array2, matrix3, vector, vector3, view_numbers};
use crate::core::{Shape, Transform3};
use crate::sensors::{FootContacts, JointState, Odometry};
use crate::sim::{World, lock};
use nalgebra::DMatrix;
use numpy::{PyArray1, PyArray2, ToPyArray};
use pyo3::{exceptions::{PyTypeError, PyValueError}, prelude::*, types::PyDict};
use std::{path::PathBuf, sync::{Arc, Mutex}};
use thunderjaw_core::{Duration, JointCommand, Solid, SolidId, Twist3, Vector3};
use thunderjaw_dynamics::contact::{ContactSolver, Surroundings};
use thunderjaw_dynamics::{self as td, Aim, Base, Error, Floor, Joint, JointKind, Link, Part, Scratch, Site, Wrench3, load};

/// What Python finds in this area.
#[pymodule(name = "dynamics")]
pub mod area {
    #[pymodule_export]
    use super::{ArticulatedBody, Contact, Impulses, Inertia, LegOdometry, Loaded, Machine, Motion, Motor, Push, Reach, Reached, Snapshot, Soft, State, Walked, load_mjcf, load_urdf};
}

pub fn raise(error: Error) -> PyErr { PyValueError::new_err(error.to_string()) }

/// Six numbers, or none for all of them zero.
struct Six([f64; 6]);
impl<'a, 'py> FromPyObject<'a, 'py> for Six {
    type Error = PyErr;
    fn extract(given: Borrowed<'a, 'py, PyAny>) -> PyResult<Self> {
        let all = vector(&given.extract()?)?;
        let count = all.len();
        Ok(Self(all.data.as_vec().clone().try_into().map_err(|_| PyValueError::new_err(format!("expected 6 numbers, the straight part first, and not {count}")))?))
    }
}
impl Six {
    fn twist(&self) -> Twist3 { Twist3::from_vector(&self.0.into()) }
}
fn six<'py>(py: Python<'py>, a: &Vector3<f64>, b: &Vector3<f64>) -> Bound<'py, PyArray1<f64>> { [a.x, a.y, a.z, b.x, b.y, b.z].to_pyarray(py) }
fn numbers(from: Option<ArrayLike<'_>>, count: usize) -> PyResult<Vec<f64>> { from.map_or(Ok(vec![0.0; count]), |v| Ok(vector(&v)?.data.into())) }

/// How hard a body is to move and to turn. The moment is about its centre of mass.
#[pyclass(frozen, eq, from_py_object, module = "thunderjaw.dynamics")]
#[derive(Clone, Copy, PartialEq)]
struct Inertia(td::Inertia);

#[pymethods]
impl Inertia {
    #[new]
    fn new(mass: f64, center: ArrayLike<'_>, moment: ArrayLike<'_>) -> PyResult<Self> { Ok(Self(td::Inertia { mass, center: vector3(&center)?, moment: matrix3(&moment)? })) }
    #[staticmethod]
    #[pyo3(name = "box")]
    fn cuboid(mass: f64, size: ArrayLike<'_>) -> PyResult<Self> { Ok(Self(td::Inertia::cuboid(mass, vector3(&size)?))) }
    #[staticmethod]
    fn sphere(mass: f64, radius: f64) -> Self { Self(td::Inertia::sphere(mass, radius)) }
    #[staticmethod]
    fn cylinder(mass: f64, radius: f64, length: f64) -> Self { Self(td::Inertia::cylinder(mass, radius, length)) }
    #[staticmethod]
    fn capsule(mass: f64, radius: f64, length: f64) -> Self { Self(td::Inertia::capsule(mass, radius, length)) }

    /// The same body somewhere else on its link.
    fn at(&self, place: Placed) -> Self { Self(self.0.moved(&place.0)) }
    /// The same shape with this many times the mass.
    fn __mul__(&self, times: f64) -> Self { Self(td::Inertia { mass: self.0.mass * times, moment: self.0.moment * times, ..self.0 }) }
    fn __add__(&self, other: &Self) -> Self { Self(self.0.with(&other.0)) }

    #[getter]
    fn mass(&self) -> f64 { self.0.mass }
    #[getter]
    fn center<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> { self.0.center.as_slice().to_pyarray(py) }
    #[getter]
    fn moment<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray2<f64>> { array2(py, &self.0.moment) }
    fn __repr__(&self) -> String { format!("Inertia(mass={:.4}, center={:.4?})", self.0.mass, self.0.center.as_slice()) }
}

/// Where a body is and how it moves. `linear` and `angular` are the base's, in its own frame.
#[pyclass(frozen, eq, from_py_object, module = "thunderjaw.dynamics")]
#[derive(Clone, PartialEq)]
pub struct State(pub td::State);

#[pymethods]
impl State {
    #[new]
    #[pyo3(signature = (pose, positions, velocities = None, *, linear = None, angular = None))]
    fn new(pose: Placed, positions: ArrayLike<'_>, velocities: Option<ArrayLike<'_>>, linear: Option<ArrayLike<'_>>, angular: Option<ArrayLike<'_>>) -> PyResult<Self> {
        let positions: Vec<f64> = vector(&positions)?.data.into();
        let part = |v: Option<ArrayLike<'_>>| v.map_or(Ok(Vector3::zeros()), |v| vector3(&v));
        Ok(Self(td::State { pose: pose.0, twist: Twist3 { linear: part(linear)?, angular: part(angular)? }, velocities: numbers(velocities, positions.len())?, positions }))
    }
    #[getter]
    fn pose(&self) -> Transform3 { Transform3(self.0.pose) }
    #[getter]
    fn linear<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> { self.0.twist.linear.as_slice().to_pyarray(py) }
    #[getter]
    fn angular<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> { self.0.twist.angular.as_slice().to_pyarray(py) }
    #[getter]
    fn positions<'py>(slf: Bound<'py, Self>) -> Bound<'py, PyArray1<f64>> { view_numbers(slf.clone().into_any(), &slf.get().0.positions) }
    #[getter]
    fn velocities<'py>(slf: Bound<'py, Self>) -> Bound<'py, PyArray1<f64>> { view_numbers(slf.clone().into_any(), &slf.get().0.velocities) }
}

/// A force and a torque from outside, along the world's axes, at a place on the body.
#[pyclass(frozen, from_py_object, module = "thunderjaw.dynamics")]
#[derive(Clone)]
struct Push { place: String, wrench: Wrench3 }

#[pymethods]
impl Push {
    #[new]
    #[pyo3(signature = (place, force, torque = None))]
    fn new(place: String, force: ArrayLike<'_>, torque: Option<ArrayLike<'_>>) -> PyResult<Self> {
        Ok(Self { place, wrench: Wrench3 { force: vector3(&force)?, torque: torque.map_or(Ok(Vector3::zeros()), |t| vector3(&t))? } })
    }
}

fn found(body: &td::ArticulatedBody, pushes: &[Push]) -> PyResult<Vec<td::Push>> {
    pushes.iter().map(|push| Ok(td::Push { site: body.find(&push.place).map_err(raise)?, wrench: push.wrench })).collect()
}

/// A robot as data. It may be changed at any time: what was looked at before stays as it was.
#[pyclass(frozen, module = "thunderjaw.dynamics")]
pub struct ArticulatedBody(Mutex<Arc<td::ArticulatedBody>>);

impl ArticulatedBody {
    pub fn now(&self) -> Arc<td::ArticulatedBody> { lock(&self.0).clone() }
    fn change<R>(&self, f: impl FnOnce(&mut td::ArticulatedBody) -> td::Result<R>) -> PyResult<R> { f(Arc::make_mut(&mut lock(&self.0))).map_err(raise) }
}

#[pymethods]
impl ArticulatedBody {
    /// With an inertia the base is free to move, and without one it is bolted down.
    #[new]
    #[pyo3(signature = (name, base = None))]
    fn new(name: &str, base: Option<Inertia>) -> PyResult<Self> {
        let body = td::ArticulatedBody::new(name, base.map_or(Base::Fixed, |i| Base::Floating(i.0))).map_err(raise)?;
        Ok(Self(Mutex::new(Arc::new(body))))
    }

    /// Hangs a link on the base or on another link, by a joint of its own at `at`.
    #[pyo3(signature = (name, inertia, *, axis, onto = None, at = None, joint = None, slides = false, damping = 0.0, rotor_inertia = 0.0, friction = 0.0, range = None))]
    #[expect(clippy::too_many_arguments)]
    fn add(&self, name: &str, inertia: Inertia, axis: ArrayLike<'_>, onto: Option<&str>, at: Option<Placed>, joint: Option<&str>, slides: bool, damping: f64, rotor_inertia: f64, friction: f64, range: Option<[f64; 2]>) -> PyResult<()> {
        let (axis, kind) = (vector3(&axis)?.normalize(), if slides { JointKind::Prismatic } else { JointKind::Revolute });
        self.change(|body| {
            let on = body.find(onto.unwrap_or(body.name()))?;
            let place = at.map_or(on.place, |at| on.place * at.0);
            let joint = Joint { name: joint.unwrap_or(name).to_owned(), kind, axis, damping, rotor_inertia, friction, range };
            body.add(Link { name: name.to_owned(), parent: on.link, place, joint, inertia: inertia.0 }).map(|_| ())
        })
    }

    /// Fixes a part to the body for good.
    #[pyo3(signature = (name, inertia, *, onto = None, at = None))]
    fn weld(&self, name: &str, inertia: Inertia, onto: Option<&str>, at: Option<Placed>) -> PyResult<()> {
        self.change(|body| {
            let on = body.find(onto.unwrap_or(body.name()))?;
            body.weld(name, Site { place: at.map_or(on.place, |at| on.place * at.0), ..on }, &inertia.0).map(|_| ())
        })
    }

    /// Gives a place on the body a name.
    #[pyo3(signature = (name, *, onto = None, at = None))]
    fn mark(&self, name: &str, onto: Option<&str>, at: Option<Placed>) -> PyResult<()> {
        self.change(|body| {
            let on = body.find(onto.unwrap_or(body.name()))?;
            body.mark(name, Site { place: at.map_or(on.place, |at| on.place * at.0), ..on })
        })
    }

    /// Gives a link a solid part, with which it touches the world.
    #[pyo3(signature = (name, shape, *, onto = None, at = None, friction = 0.8))]
    fn cover(&self, name: &str, shape: Shape, onto: Option<&str>, at: Option<Placed>, friction: f64) -> PyResult<()> {
        self.change(|body| {
            let on = body.find(onto.unwrap_or(body.name()))?;
            let solid = Solid::new(shape.0, at.map_or(on.place, |at| on.place * at.0));
            body.cover(Part { name: name.to_owned(), link: on.link, solid, friction }).map(|_| ())
        })
    }

    /// Changes the numbers that are given, and leaves the others.
    #[pyo3(signature = (joint, *, damping = None, rotor_inertia = None, friction = None, range = None))]
    fn set_joint(&self, joint: &str, damping: Option<f64>, rotor_inertia: Option<f64>, friction: Option<f64>, range: Option<[f64; 2]>) -> PyResult<()> {
        self.change(|body| {
            let link = body.joint(joint)?;
            body.change_joint(link, |joint| {
                joint.damping = damping.unwrap_or(joint.damping);
                joint.rotor_inertia = rotor_inertia.unwrap_or(joint.rotor_inertia);
                joint.friction = friction.unwrap_or(joint.friction);
                joint.range = range.or(joint.range);
            });
            Ok(())
        })
    }

    /// How well one part grips, or every part.
    #[pyo3(signature = (friction, part = None))]
    fn set_friction(&self, friction: f64, part: Option<&str>) -> PyResult<()> {
        self.change(|body| {
            let which = match part { Some(name) => { let part = body.part(name)?; part..part + 1 }, None => 0..body.parts().len() };
            which.for_each(|part| body.set_friction(part, friction));
            Ok(())
        })
    }

    #[getter]
    fn parts(&self) -> Vec<String> { self.now().parts().iter().map(|part| part.name.clone()).collect() }
    /// The parts it stands on. Found by themselves, unless they are set.
    #[getter]
    fn feet(&self) -> Vec<String> { let body = self.now(); body.feet().iter().map(|&foot| body.parts()[foot].name.clone()).collect() }
    #[setter]
    fn set_feet(&self, names: Vec<String>) -> PyResult<()> { self.change(|body| body.set_feet(&names)) }

    /// Of a link with everything that is welded to it.
    fn inertia(&self, link: &str) -> PyResult<Inertia> {
        let body = self.now();
        Ok(Inertia(body.inertia(body.find(link).map_err(raise)?.link)))
    }
    fn set_inertia(&self, link: &str, inertia: Inertia) -> PyResult<()> { self.change(|body| body.set_inertia(body.find(link)?.link, inertia.0)) }

    #[getter]
    fn gravity<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> { self.now().gravity.as_slice().to_pyarray(py) }
    #[setter]
    fn set_gravity(&self, gravity: ArrayLike<'_>) -> PyResult<()> {
        let gravity = vector3(&gravity)?;
        self.change(|body| { body.gravity = gravity; Ok(()) })
    }

    #[getter]
    fn name(&self) -> String { self.now().name().to_owned() }
    #[getter]
    fn joints(&self) -> Vec<String> { self.now().links().iter().map(|link| link.joint.name.clone()).collect() }
    #[getter]
    fn places(&self) -> Vec<String> { self.now().sites().map(|(name, _)| name.to_owned()).collect() }
    #[getter]
    fn mass(&self) -> f64 { self.now().mass() }
    #[getter]
    fn freedoms(&self) -> usize { self.now().freedoms() }
    #[getter]
    fn is_floating(&self) -> bool { self.now().is_floating() }

    #[pyo3(signature = (pose = None))]
    fn at_rest(&self, pose: Option<Placed>) -> State { State(self.now().at_rest(pose.map_or(thunderjaw_core::Transform3::identity(), |p| p.0))) }

    fn look(&self, state: &State) -> PyResult<Snapshot> {
        let new = Snapshot { body: self.now(), state: state.0.clone(), scratch: Mutex::new(Scratch::default()) };
        new.with(|_| Ok(()))?;
        Ok(new)
    }

    /// This many steps with the torques and the pushes held, in empty space. A `Machine` meets things.
    #[pyo3(signature = (state, torques = None, *, dt, steps = 1, pushes = vec![]))]
    fn step(&self, py: Python<'_>, state: &State, torques: Option<ArrayLike<'_>>, dt: f64, steps: usize, pushes: Vec<Push>) -> PyResult<State> {
        let (body, mut state, dt) = (self.now(), state.0.clone(), Duration::from_secs(dt));
        let (torques, pushes) = (numbers(torques, body.links().len())?, found(&body, &pushes)?);
        py.detach(|| {
            let mut scratch = Scratch::default();
            (0..steps).try_for_each(|_| body.step(&mut state, &torques, &pushes, dt, &mut scratch))
        }).map_err(raise)?;
        Ok(State(state))
    }

    fn __repr__(&self) -> String {
        let body = self.now();
        format!("ArticulatedBody(\"{}\", {}, {} joints, {:.3} kg)", body.name(), if body.is_floating() { "floating" } else { "bolted down" }, body.links().len(), body.mass())
    }
}

/// A body in one state.
#[pyclass(frozen, module = "thunderjaw.dynamics")]
struct Snapshot { body: Arc<td::ArticulatedBody>, state: td::State, scratch: Mutex<Scratch> }

impl Snapshot {
    fn with<R>(&self, f: impl FnOnce(&mut td::Snapshot) -> td::Result<R>) -> PyResult<R> {
        f(&mut self.body.look(&self.state, &mut lock(&self.scratch)).map_err(raise)?).map_err(raise)
    }
    fn site(&self, place: &str) -> PyResult<Site> { self.body.find(place).map_err(raise) }
}

/// Six numbers of the base and one for each joint.
type BaseAndJoints<'py> = (Bound<'py, PyArray1<f64>>, Bound<'py, PyArray1<f64>>);

#[pymethods]
impl Snapshot {
    fn pose(&self, place: &str) -> PyResult<Transform3> {
        let site = self.site(place)?;
        self.with(|now| Ok(Transform3(now.pose(&site))))
    }

    /// How a place moves, in its own frame.
    fn twist<'py>(&self, py: Python<'py>, place: &str) -> PyResult<Bound<'py, PyArray1<f64>>> {
        let site = self.site(place)?;
        let twist = self.with(|now| Ok(now.twist(&site)))?;
        Ok(six(py, &twist.linear, &twist.angular))
    }

    /// 6 rows along the world's axes, and a column for each freedom: the base's six and the joints.
    fn jacobian<'py>(&self, py: Python<'py>, place: &str) -> PyResult<Bound<'py, PyArray2<f64>>> {
        let site = self.site(place)?;
        let mut into = DMatrix::zeros(0, 0);
        self.with(|now| { now.jacobian(&site, &mut into); Ok(()) })?;
        Ok(array2(py, &into))
    }

    #[getter]
    fn center_of_mass<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray1<f64>>> { Ok(self.with(|now| Ok(now.center_of_mass()))?.coords.as_slice().to_pyarray(py)) }
    #[getter]
    fn kinetic_energy(&self) -> PyResult<f64> { self.with(|now| Ok(now.kinetic_energy())) }
    #[getter]
    fn potential_energy(&self) -> PyResult<f64> { self.with(|now| Ok(now.potential_energy())) }
    #[getter]
    fn momentum<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray1<f64>>> {
        let m = self.with(|now| Ok(now.momentum()))?;
        Ok(six(py, &m.force, &m.torque))
    }

    fn mass_matrix<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray2<f64>>> { self.with(|now| Ok(array2(py, now.mass_matrix()))) }

    /// How the base and the joints accelerate.
    #[pyo3(signature = (torques = None, *, pushes = vec![]))]
    fn forward_dynamics<'py>(&self, py: Python<'py>, torques: Option<ArrayLike<'_>>, pushes: Vec<Push>) -> PyResult<BaseAndJoints<'py>> {
        let (torques, pushes) = (numbers(torques, self.state.positions.len())?, found(&self.body, &pushes)?);
        self.with(|now| now.forward_dynamics(&torques, &pushes).map(|a| (six(py, &a.base.linear, &a.base.angular), a.joints.to_pyarray(py))))
    }

    /// What the base and the joints need for this acceleration. Without one, what holds it still.
    #[pyo3(signature = (joints = None, *, base = Six([0.0; 6]), pushes = vec![]))]
    fn inverse_dynamics<'py>(&self, py: Python<'py>, joints: Option<ArrayLike<'_>>, base: Six, pushes: Vec<Push>) -> PyResult<BaseAndJoints<'py>> {
        let (wanted, pushes) = (td::Acceleration { base: base.twist(), joints: numbers(joints, self.state.positions.len())? }, found(&self.body, &pushes)?);
        self.with(|now| now.inverse_dynamics(&wanted, &pushes).map(|(w, torques)| (six(py, &w.force, &w.torque), torques.to_pyarray(py))))
    }
}

/// The motor on a joint: how its driver holds a target, and what it can give. Endless if left out.
#[pyclass(frozen, eq, from_py_object, module = "thunderjaw.dynamics")]
#[derive(Clone, Copy, PartialEq)]
struct Motor(td::Motor);

#[pymethods]
impl Motor {
    /// `gains` is N·m for every radian off and for every rad/s, `delay` is in seconds.
    #[new]
    #[pyo3(signature = (gains = None, *, peak = None, stall = None, no_load = None, delay = 0.0))]
    fn new(gains: Option<(f64, f64)>, peak: Option<f64>, stall: Option<f64>, no_load: Option<f64>, delay: f64) -> Self {
        let (all, gains) = (td::Motor::default(), gains.map(|(stiffness, damping)| td::Gains { stiffness, damping }));
        Self(td::Motor { gains, peak: peak.unwrap_or(all.peak), stall: stall.unwrap_or(all.stall), no_load: no_load.unwrap_or(all.no_load), delay: Duration::from_secs(delay) })
    }
    #[getter]
    fn gains(&self) -> Option<(f64, f64)> { self.0.gains.map(|gains| (gains.stiffness, gains.damping)) }
    #[getter]
    fn peak(&self) -> f64 { self.0.peak }
    /// The most that it can give along the way the joint turns, at this speed.
    fn limit(&self, speed: f64) -> f64 { self.0.limit(speed) }
}

/// Hard contact: nothing moves into anything.
#[pyclass(frozen, module = "thunderjaw.dynamics")]
pub struct Impulses(pub td::contact::Impulses);
#[pymethods]
impl Impulses {
    #[new]
    #[pyo3(signature = (*, reach = 0.01, rounds = 20, tolerance = 1e-5, recovery = 0.2, push_out = 1.0))]
    fn new(reach: f64, rounds: u32, tolerance: f64, recovery: f64, push_out: f64) -> Self { Self(td::contact::Impulses { reach, rounds, tolerance, recovery, push_out }) }
}

/// Soft contact, as MuJoCo has it.
#[pyclass(frozen, module = "thunderjaw.dynamics")]
pub struct Soft(pub td::contact::Soft);
#[pymethods]
impl Soft {
    #[new]
    #[pyo3(signature = (*, time = 0.02, damping_ratio = 1.0, least = 0.9, most = 0.95, width = 0.001, grip = 1.0, rounds = 50, tolerance = 1e-6))]
    #[expect(clippy::too_many_arguments)]
    fn new(time: f64, damping_ratio: f64, least: f64, most: f64, width: f64, grip: f64, rounds: u32, tolerance: f64) -> Self {
        Self(td::contact::Soft { time, damping_ratio, least, most, width, grip, rounds, tolerance })
    }
}

fn solver(given: Option<&Bound<'_, PyAny>>) -> PyResult<Arc<dyn ContactSolver<f64>>> {
    let Some(given) = given else { return Ok(Arc::new(td::contact::Impulses::default())) };
    if let Ok(hard) = given.cast::<Impulses>() { return Ok(Arc::new(hard.get().0)) }
    if let Ok(soft) = given.cast::<Soft>() { return Ok(Arc::new(soft.get().0)) }
    Err(PyTypeError::new_err("contact is an Impulses or a Soft"))
}

/// A body with its motors, and how it meets the world. It keeps the body as it is now.
#[pyclass(frozen, module = "thunderjaw.dynamics")]
pub struct Machine(pub td::Machine);

#[pymethods]
impl Machine {
    /// `motors` is one for every joint, or one that they all have.
    #[new]
    #[pyo3(signature = (body, motors = None, *, contact = None))]
    fn new(body: &ArticulatedBody, motors: Option<Bound<'_, PyAny>>, contact: Option<&Bound<'_, PyAny>>) -> PyResult<Self> {
        let mut machine = td::Machine::new((*body.now()).clone());
        let count = machine.motors.len();
        if let Some(given) = motors {
            machine.motors = match given.extract::<Motor>() { Ok(one) => vec![one.0; count], Err(_) => given.extract::<Vec<Motor>>()?.iter().map(|motor| motor.0).collect() };
        }
        if machine.motors.len() != count { return Err(raise(Error::WrongSize { what: "motors", given: machine.motors.len(), wanted: count })) }
        machine.contact = solver(contact)?;
        Ok(Self(machine))
    }

    /// This many steps with one order held, on a flat floor or in a world. `targets` are the joints'
    /// places, and `torques` go with them, or alone.
    #[pyo3(signature = (motion, targets = None, *, dt, torques = None, steps = 1, world = None, pushes = vec![]))]
    #[expect(clippy::too_many_arguments)]
    fn step(&self, py: Python<'_>, motion: &Motion, targets: Option<ArrayLike<'_>>, dt: f64, torques: Option<ArrayLike<'_>>, steps: usize, world: Option<&World>, pushes: Vec<Push>) -> PyResult<Motion> {
        let (count, mut motion, dt) = (self.0.motors.len(), motion.0.clone(), Duration::from_secs(dt));
        let order = match targets {
            Some(targets) => JointCommand::Targets { positions: numbers(Some(targets), 0)?, feed_forward: torques.map(|t| numbers(Some(t), 0)).transpose()? },
            None => JointCommand::Torques(numbers(torques, count)?),
        };
        let (pushes, world) = (found(self.0.body(), &pushes)?, world.map(World::copy));
        let around: &dyn Surroundings<f64> = match &world { Some(world) => world, None => &Floor { friction: None } };
        py.detach(|| {
            let mut scratch = Scratch::default();
            (0..steps).try_for_each(|_| self.0.step(&mut motion, &order, &pushes, around, dt, &mut scratch))
        }).map_err(raise)?;
        Ok(Motion(motion))
    }

    #[getter]
    fn motors(&self) -> Vec<Motor> { self.0.motors.iter().map(|motor| Motor(*motor)).collect() }
}

/// A machine on its way: its state, and what it touches.
#[pyclass(frozen, module = "thunderjaw.dynamics")]
struct Motion(td::Motion);

#[pymethods]
impl Motion {
    #[new]
    fn new(state: &State) -> Self { Self(td::Motion::new(state.0.clone())) }
    #[getter]
    fn state(&self) -> State { State(self.0.state.clone()) }
    #[getter]
    fn torques<'py>(slf: Bound<'py, Self>) -> Bound<'py, PyArray1<f64>> { view_numbers(slf.clone().into_any(), &slf.get().0.torques) }
    #[getter]
    fn contacts(&self) -> Vec<Contact> { self.0.contacts.iter().map(|contact| Contact(*contact)).collect() }
}

/// Where a part of a machine touches the world, or nearly does.
#[pyclass(frozen, module = "thunderjaw.dynamics")]
struct Contact(td::Contact);

#[pymethods]
impl Contact {
    /// The number of the part, in the order of `body.parts`.
    #[getter]
    fn part(&self) -> usize { self.0.part }
    /// The number that `World.add` gave. `None` for the ground.
    #[getter]
    fn solid(&self) -> Option<u32> { (self.0.solid != SolidId::GROUND).then_some(self.0.solid.0) }
    #[getter]
    fn point<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> { self.0.point.coords.as_slice().to_pyarray(py) }
    #[getter]
    fn normal<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> { self.0.normal.as_slice().to_pyarray(py) }
    #[getter]
    fn force<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> { self.0.force.as_slice().to_pyarray(py) }
    #[getter]
    fn gap(&self) -> f64 { self.0.gap }
}

/// Finds joints that put places of a body where they are wanted.
#[pyclass(frozen, module = "thunderjaw.dynamics")]
struct Reach(td::Reach);

#[pyclass(frozen, get_all, module = "thunderjaw.dynamics")]
struct Reached { positions: Py<PyArray1<f64>>, off: f64, done: bool, rounds: u32 }

#[pymethods]
impl Reach {
    #[new]
    #[pyo3(signature = (*, damping = 1e-3, tolerance = 1e-4, rounds = 100))]
    fn new(damping: f64, tolerance: f64, rounds: u32) -> Self { Self(td::Reach { damping, tolerance, rounds }) }

    /// `goals` has a point of three numbers, or a whole pose, for each place by its name.
    fn solve(&self, py: Python<'_>, body: &ArticulatedBody, state: &State, goals: &Bound<'_, PyDict>) -> PyResult<Reached> {
        let body = body.now();
        let goals = goals.iter().map(|(place, goal)| {
            let aim = match goal.extract::<Placed>() { Ok(pose) => Aim::Pose(pose.0), Err(_) => Aim::Point(vector3(&goal.extract()?)?.into()) };
            Ok((body.find(place.extract()?).map_err(raise)?, aim))
        }).collect::<PyResult<Vec<_>>>()?;
        let found = self.0.solve(&body, &state.0, &goals, &mut Scratch::default()).map_err(raise)?;
        Ok(Reached { positions: found.positions.to_pyarray(py).unbind(), off: found.off, done: found.done, rounds: found.rounds })
    }
}

/// How a robot moves by its own legs. The settings are one standard deviation each.
#[pyclass(frozen, module = "thunderjaw.dynamics")]
struct LegOdometry(td::LegOdometry);

/// How far one robot has walked.
#[pyclass(frozen, module = "thunderjaw.dynamics")]
struct Walked(Mutex<(td::Walked, Scratch)>);
#[pymethods]
impl Walked {
    #[getter]
    fn pose(&self) -> Transform3 { Transform3(lock(&self.0).0.pose) }
}

#[pymethods]
impl LegOdometry {
    #[new]
    #[pyo3(signature = (*, threshold = 3.0, slip = 0.03, encoder = 1e-3, gyro = 0.01, push = [5.0, 50.0]))]
    fn new(threshold: f64, slip: f64, encoder: f64, gyro: f64, push: [f64; 2]) -> Self { Self(td::LegOdometry { threshold, slip, encoder, gyro, push }) }

    fn start(&self, pose: Placed) -> Walked { Walked(Mutex::new((td::Walked::new(pose.0), Scratch::default()))) }

    /// The feet are in the order of `body.feet`. An `Odometry` comes out, ready for a `PoseFusion`.
    #[pyo3(signature = (body, walked, joints, feet, gyro = None, *, dt))]
    fn step(&self, body: &ArticulatedBody, walked: &Walked, joints: &JointState, feet: &FootContacts, gyro: Option<ArrayLike<'_>>, dt: f64) -> PyResult<Odometry> {
        let gyro = gyro.map(|v| vector3(&v)).transpose()?;
        let (walked, scratch) = &mut *lock(&walked.0);
        self.0.step(&body.now(), walked, &joints.0, &feet.0, gyro, Duration::from_secs(dt), scratch).map(Odometry).map_err(raise)
    }
}

/// A robot from a file, and the states that the file has for it.
#[pyclass(frozen, get_all, module = "thunderjaw.dynamics")]
struct Loaded { body: Py<ArticulatedBody>, motors: Vec<Motor>, start: State, postures: Py<PyDict> }

fn loaded(py: Python<'_>, from: td::Result<load::Loaded>) -> PyResult<Loaded> {
    let load::Loaded { body, motors, start, postures } = from.map_err(raise)?;
    let dict = PyDict::new(py);
    for (name, state) in postures { dict.set_item(name, State(state))? }
    Ok(Loaded { body: Py::new(py, ArticulatedBody(Mutex::new(Arc::new(body))))?, motors: motors.into_iter().map(Motor).collect(), start: State(start), postures: dict.unbind() })
}

#[pyfunction]
#[pyo3(signature = (path, *, leave_out = vec![]))]
fn load_mjcf(py: Python<'_>, path: PathBuf, leave_out: Vec<String>) -> PyResult<Loaded> {
    loaded(py, load::mjcf(path, &leave_out.iter().map(String::as_str).collect::<Vec<_>>()))
}

/// URDF does not say whether the robot is bolted down, so this has to.
#[pyfunction]
#[pyo3(signature = (path, *, floating, leave_out = vec![]))]
fn load_urdf(py: Python<'_>, path: PathBuf, floating: bool, leave_out: Vec<String>) -> PyResult<Loaded> {
    loaded(py, load::urdf(path, floating, &leave_out.iter().map(String::as_str).collect::<Vec<_>>()))
}
