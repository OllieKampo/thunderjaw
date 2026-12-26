use crate::convert::{self, ArrayLike, Placed};
use crate::core::{PointCloud, Rng, Transform3};
use crate::sim::World;
use numpy::{PyArray1, PyArray2, ToPyArray, prelude::*};
use pyo3::{IntoPyObjectExt, exceptions::{PyTypeError, PyValueError}, prelude::*};
use thunderjaw_core as tj;
use thunderjaw_sim as sim;

/// What Python finds in this area.
#[pymodule(name = "sensors")]
pub mod area {
    #[pymodule_export]
    use super::{BeaconReceiver, DepthCamera, DepthImage, Detection, Detector, Faults, FootContacts, FootSwitches, Gps, Imu, ImuSample, JointEncoders, JointState, LaserScan, Lidar2, Lidar3, Odometry, PositionFix, RangeBearing, Scene, Sensor, Stamped, WheelOdometry};
}

fn seconds(secs: f64) -> tj::Duration { tj::Duration::from_secs(secs) }

// --- settings: one frozen class per sensor, with the Rust defaults

#[pyclass(frozen, eq, module = "thunderjaw.sim")]
#[derive(Clone, PartialEq)]
pub struct WheelOdometry(sim::WheelOdometry<f64>);
#[pymethods]
impl WheelOdometry {
    #[new]
    #[pyo3(signature = (*, noise = 1.0, radius_error = 0.0, base_error = 0.0))]
    fn new(noise: f64, radius_error: f64, base_error: f64) -> Self {
        let usual = sim::WheelOdometry::<f64>::default().noise;
        let noise = sim::OdometryNoise {
            distance_per_metre: usual.distance_per_metre * noise,
            distance_per_radian: usual.distance_per_radian * noise,
            turn_per_metre: usual.turn_per_metre * noise,
            turn_per_radian: usual.turn_per_radian * noise,
        };
        Self(sim::WheelOdometry { noise, radius_error, base_error, slip: None })
    }
}

#[pyclass(frozen, eq, module = "thunderjaw.sim")]
#[derive(Clone, PartialEq)]
pub struct Imu(sim::Imu<f64>);
#[pymethods]
impl Imu {
    #[new]
    fn new() -> Self { Self(sim::Imu::default()) }
    #[staticmethod]
    fn perfect() -> Self { Self(sim::Imu::perfect()) }
}

#[pyclass(frozen, eq, module = "thunderjaw.sim")]
#[derive(Clone, PartialEq)]
pub struct Gps(sim::Gps<f64>);
#[pymethods]
impl Gps {
    #[new]
    #[pyo3(signature = (*, level_noise = 1.0, height_noise = 2.0))]
    fn new(level_noise: f64, height_noise: f64) -> Self {
        Self(sim::Gps { level_noise, height_noise, ..Default::default() })
    }
}

#[pyclass(frozen, eq, module = "thunderjaw.sim")]
#[derive(Clone, PartialEq)]
pub struct Lidar2(sim::Lidar2<f64>);
#[pymethods]
impl Lidar2 {
    #[new]
    #[pyo3(signature = (*, beams = 360, width = std::f64::consts::TAU, min_range = 0.1, max_range = 12.0, noise = 0.01, sweep = 0.0))]
    fn new(beams: u32, width: f64, min_range: f64, max_range: f64, noise: f64, sweep: f64) -> Self {
        let beam = sim::Beam { min_range, max_range, noise };
        Self(sim::Lidar2 { beams, width, beam, sweep: seconds(sweep) })
    }
}

#[pyclass(frozen, eq, module = "thunderjaw.sim")]
#[derive(Clone, PartialEq)]
pub struct Lidar3(sim::Lidar3<f64>);
#[pymethods]
impl Lidar3 {
    /// `rings` are angles above the level, in rad: 16 from -15° to 15° if none are given.
    #[new]
    #[pyo3(signature = (rings = None, *, beams = 360, width = std::f64::consts::TAU, min_range = 0.3, max_range = 40.0, noise = 0.02, sweep = 0.0))]
    fn new(rings: Option<Vec<f64>>, beams: u32, width: f64, min_range: f64, max_range: f64, noise: f64, sweep: f64) -> Self {
        let (beam, sweep) = (sim::Beam { min_range, max_range, noise }, tj::Duration::from_secs(sweep));
        Self(sim::Lidar3 { rings: rings.unwrap_or(sim::Lidar3::default().rings), beams, width, beam, sweep })
    }
}

#[pyclass(frozen, eq, module = "thunderjaw.sim")]
#[derive(Clone, PartialEq)]
pub struct DepthCamera(sim::DepthCamera<f64>);
#[pymethods]
impl DepthCamera {
    #[new]
    #[pyo3(signature = (*, width = 80, height = 60, angle = std::f64::consts::FRAC_PI_3))]
    fn new(width: u32, height: u32, angle: f64) -> Self {
        let camera = tj::CameraIntrinsics::from_width(width, height, angle);
        Self(sim::DepthCamera { camera, ..Default::default() })
    }
}

#[pyclass(frozen, eq, module = "thunderjaw.sim")]
#[derive(Clone, PartialEq)]
pub struct Detector(sim::Detector<f64>);
#[pymethods]
impl Detector {
    #[new]
    #[pyo3(signature = (*, range = 20.0, width = std::f64::consts::TAU, detects = 0.9, false_alarms = 2.0, noise = 0.1))]
    fn new(range: f64, width: f64, detects: f64, false_alarms: f64, noise: f64) -> Self {
        Self(sim::Detector { view: sim::View { range, width }, detects, false_alarms, noise })
    }
    /// False alarms per square metre, which a tracker asks for.
    #[getter]
    fn clutter(&self) -> f64 { self.0.clutter() }
}

#[pyclass(frozen, eq, module = "thunderjaw.sim")]
#[derive(Clone, PartialEq)]
pub struct BeaconReceiver(sim::BeaconReceiver<f64>);
#[pymethods]
impl BeaconReceiver {
    #[new]
    fn new() -> Self { Self(sim::BeaconReceiver::default()) }
}

#[pyclass(frozen, module = "thunderjaw.sim")]
pub struct Faults(pub sim::Faults<f64>);
#[pymethods]
impl Faults {
    #[new]
    #[pyo3(signature = (*, delay = 0.0, jitter = 0.0, loss = 0.0))]
    fn new(delay: f64, jitter: f64, loss: f64) -> Self {
        Self(sim::Faults { delay: seconds(delay), jitter: seconds(jitter), loss })
    }
}

// --- a sensor written in Python

/// The base class for a sensor written in Python. A subclass gives `sense`.
#[pyclass(subclass, module = "thunderjaw.sim")]
pub struct Sensor;
#[pymethods]
impl Sensor {
    #[new]
    #[pyo3(signature = (*_args, **_kwargs))]
    fn new(_args: &Bound<'_, PyAny>, _kwargs: Option<&Bound<'_, PyAny>>) -> Self { Self }
}

/// What such a sensor may look at. It holds copies, so Python may keep it.
#[pyclass(frozen, module = "thunderjaw.sim")]
pub struct Scene {
    world: sim::World, // shares its solids with the simulation
    #[pyo3(get)]
    pose: Transform3, // of the sensor
    #[pyo3(get)]
    time: f64,
    #[pyo3(get)]
    interval: f64,
}
#[pymethods]
impl Scene {
    /// How far it is to the first thing in the way. The direction is in the sensor's own frame.
    fn cast_ray(&self, direction: ArrayLike<'_>, max_range: f64) -> PyResult<f64> {
        let direction = self.pose.0.direction_to_parent(convert::vector3(&direction)?.normalize());
        let hit = self.world.cast_ray(&self.pose.0.translation.into(), &direction, max_range);
        Ok(hit.map_or(f64::INFINITY, |hit| hit.range))
    }

    #[getter]
    fn world(&self) -> World { World::from(self.world.clone()) }
}

/// The Rust side of it: one more `Sensor`, which asks Python. Its state is its own generator.
struct PythonSensor(Py<PyAny>);

impl sim::Sensor for PythonSensor {
    type Output = tj::Reading;
    type State = Option<Py<Rng>>;

    fn start(&self, _: &sim::Scene<'_>, noise: &mut tj::Rng) -> sim::Result<Self::State> {
        Python::attach(|py| Py::new(py, Rng::from(noise.child(0)))).map(Some).map_err(outside)
    }

    fn sense(
        &self,
        rng: &mut Self::State,
        scene: &sim::Scene<'_>,
        _: &mut tj::Rng,
        _: Option<&mut tj::Rng>,
    ) -> sim::Result<Option<tj::Reading>> {
        let scene = Scene {
            world: scene.world.clone(),
            pose: Transform3(scene.pose()),
            time: (scene.time - tj::Time::ZERO).as_secs(),
            interval: scene.interval.as_secs(),
        };
        Python::attach(|py| {
            let given = self.0.bind(py).call_method1("sense", (scene, &*rng))?;
            if given.is_none() { Ok(None) } else { from_python(&given).map(Some) }
        })
        .map_err(outside)
    }
}

fn outside(error: PyErr) -> sim::Error { sim::Error::Outside(Box::new(error)) }

/// One of Thunderjaw's own readings, or plain numbers.
fn from_python(given: &Bound<'_, PyAny>) -> PyResult<tj::Reading> {
    if let Ok(scan) = given.cast::<LaserScan>() {
        return Ok(scan.get().0.clone().into());
    }
    if let Ok(cloud) = given.cast::<PointCloud>() {
        return Ok(cloud.get().0.clone().into());
    }
    if let Ok(number) = given.extract::<f64>() {
        return Ok(tj::Reading::Numbers(vec![number]));
    }
    // ... and the rest of Thunderjaw's types
    Ok(tj::Reading::Numbers(given.extract::<ArrayLike<'_>>()?.as_array().iter().copied().collect()))
}

/// Mounts whichever sensor this is. Only its number comes back, because Python has no use for
/// the type.
pub fn mount(
    s: &mut sim::Simulation,
    robot: tj::RobotId,
    name: &str,
    at: tj::Transform3,
    hz: f64,
    sensor: &Bound<'_, PyAny>,
    faults: sim::Faults,
) -> PyResult<u16> {
    macro_rules! try_each {
        ($($kind:ident)*) => { $(
            if let Ok(found) = sensor.cast::<$kind>() {
                let id = s.mount(robot, name, at, hz, found.get().0.clone()).map_err(crate::sim::raise)?;
                s.set_faults(id, faults);
                return Ok(id.index);
            }
        )* };
    }
    try_each!(WheelOdometry Imu Gps Lidar2 Lidar3 DepthCamera Detector BeaconReceiver JointEncoders FootSwitches);
    if sensor.cast::<Sensor>().is_ok() {
        let id = s.mount(robot, name, at, hz, PythonSensor(sensor.clone().unbind()));
        let id = id.map_err(crate::sim::raise)?;
        s.set_faults(id, faults);
        return Ok(id.index);
    }
    Err(PyTypeError::new_err("not a sensor: derive from thunderjaw.sim.Sensor to write your own"))
}

/// The same sensor as data, for a scenario.
pub fn model(sensor: &Bound<'_, PyAny>) -> PyResult<sim::SensorModel> {
    macro_rules! try_each {
        ($($kind:ident)*) => { $(
            if let Ok(found) = sensor.cast::<$kind>() {
                return Ok(found.get().0.clone().into());
            }
        )* };
    }
    try_each!(WheelOdometry Imu Gps Lidar2 Lidar3 DepthCamera Detector BeaconReceiver JointEncoders FootSwitches);
    Err(PyTypeError::new_err("a scenario holds Thunderjaw's own sensors: mount yours on a Run's robot"))
}

#[pyclass(frozen, module = "thunderjaw.sim")]
pub struct JointEncoders(sim::JointEncoders<f64>);

#[pymethods]
impl JointEncoders {
    #[new]
    #[pyo3(signature = (resolution = 0.0, velocity_noise = 0.0))]
    fn new(resolution: f64, velocity_noise: f64) -> Self { Self(sim::JointEncoders { resolution, velocity_noise }) }
}

/// Says of each foot whether it is down.
#[pyclass(frozen, module = "thunderjaw.sim")]
pub struct FootSwitches(sim::FootSwitches<f64>);

#[pymethods]
impl FootSwitches {
    #[new]
    #[pyo3(signature = (threshold = 1.0))]
    fn new(threshold: f64) -> Self { Self(sim::FootSwitches { threshold }) }
}

/// One entry for each foot. A switch does not tell how hard, so its `forces` is `None`.
#[pyclass(frozen, module = "thunderjaw.core")]
pub struct FootContacts(pub tj::FootContacts<f64>);

#[pymethods]
impl FootContacts {
    #[getter]
    fn touching(&self) -> Vec<bool> { self.0.touching.clone() }
    /// One row for each foot, along the world's axes.
    #[getter]
    fn forces<'py>(&self, py: Python<'py>) -> Option<Array2<'py>> {
        let forces = &self.0.forces;
        (!forces.is_empty()).then(|| numpy::ndarray::Array2::from_shape_fn((forces.len(), 3), |(foot, axis)| forces[foot][axis]).to_pyarray(py))
    }
}

/// One number for each joint in every list.
#[pyclass(frozen, module = "thunderjaw.core")]
pub struct JointState(pub tj::JointState<f64>);

#[pymethods]
impl JointState {
    #[getter]
    fn positions<'py>(&self, py: Python<'py>) -> Array1<'py> { self.0.positions.to_pyarray(py) }
    #[getter]
    fn velocities<'py>(&self, py: Python<'py>) -> Array1<'py> { self.0.velocities.to_pyarray(py) }
    #[getter]
    fn efforts<'py>(&self, py: Python<'py>) -> Array1<'py> { self.0.efforts.to_pyarray(py) }
}

// --- readings

/// A reading and the moment it was measured.
#[pyclass(frozen, get_all, module = "thunderjaw.core")]
pub struct Stamped {
    pub time: f64,
    pub value: Py<PyAny>,
}
#[pymethods]
impl Stamped {
    #[new]
    fn new(time: f64, value: Py<PyAny>) -> Self { Self { time, value } }
}

pub fn stamped(py: Python<'_>, reading: &tj::Stamped<tj::Reading>) -> PyResult<Stamped> {
    use tj::Reading as R;
    let value = match &reading.value {
        R::Odometry(v) => Odometry(*v).into_py_any(py)?,
        R::Imu(v) => ImuSample(*v).into_py_any(py)?,
        R::Position(v) => PositionFix(*v).into_py_any(py)?,
        R::Scan(v) => LaserScan(v.clone()).into_py_any(py)?,
        R::Cloud(v) => PointCloud(v.clone()).into_py_any(py)?,
        R::Depth(v) => DepthImage(v.clone()).into_py_any(py)?,
        R::Detections(v) => v.iter().map(|d| Detection(*d)).collect::<Vec<_>>().into_py_any(py)?,
        R::Beacons(v) => v.iter().map(|b| RangeBearing(*b)).collect::<Vec<_>>().into_py_any(py)?,
        R::Numbers(v) => v.to_pyarray(py).into_py_any(py)?,
        R::Joints(v) => JointState(v.clone()).into_py_any(py)?,
        R::Feet(v) => FootContacts(v.clone()).into_py_any(py)?,
        _ => return Err(PyTypeError::new_err("a reading of a newer kind")),
    };
    Ok(Stamped { time: (reading.time - tj::Time::ZERO).as_secs(), value })
}

type Array1<'py> = Bound<'py, PyArray1<f64>>;
type Array2<'py> = Bound<'py, PyArray2<f64>>;

#[pyclass(frozen, module = "thunderjaw.core")]
pub struct LaserScan(pub tj::LaserScan<f64>);
#[pymethods]
impl LaserScan {
    /// Of a real lidar. `sweep` is how long the scan took, in seconds.
    #[new]
    #[pyo3(signature = (ranges, start_angle, angle_step, *, min_range = 0.0, max_range = f64::INFINITY, sweep = 0.0))]
    fn new(ranges: ArrayLike<'_>, start_angle: f64, angle_step: f64, min_range: f64, max_range: f64, sweep: f64) -> PyResult<Self> {
        let ranges = convert::vector(&ranges)?.as_slice().to_vec();
        Ok(Self(tj::LaserScan { start_angle, angle_step, min_range, max_range, ranges, sweep: tj::Duration::from_secs(sweep) }))
    }
    /// A view of the ranges, not a copy. Infinity is nothing hit, minus infinity too near.
    #[getter]
    fn ranges<'py>(slf: &Bound<'py, Self>) -> Array1<'py> {
        convert::view_numbers(slf.clone().into_any(), &slf.get().0.ranges)
    }
    #[getter]
    fn angles<'py>(&self, py: Python<'py>) -> Array1<'py> {
        convert::array1(py, (0..self.0.ranges.len()).map(|i| self.0.angle(i)).collect())
    }
    #[getter]
    fn min_range(&self) -> f64 { self.0.min_range }
    #[getter]
    fn max_range(&self) -> f64 { self.0.max_range }
    #[getter]
    fn sweep(&self) -> f64 { self.0.sweep.as_secs() }
}

#[pyclass(frozen, module = "thunderjaw.core")]
pub struct Odometry(pub tj::Odometry<f64>);
#[pymethods]
impl Odometry {
    #[getter]
    fn pose(&self) -> Transform3 { Transform3(self.0.pose) }
    #[getter]
    fn twist<'py>(&self, py: Python<'py>) -> Array1<'py> {
        self.0.twist.to_vector().as_slice().to_pyarray(py)
    }
    #[getter]
    fn twist_covariance<'py>(&self, py: Python<'py>) -> Array2<'py> { convert::array2(py, &self.0.twist_covariance) }
}

#[pyclass(frozen, module = "thunderjaw.core")]
pub struct ImuSample(pub tj::ImuSample<f64>);
#[pymethods]
impl ImuSample {
    #[new]
    fn new(angular_velocity: convert::ArrayLike<'_>, acceleration: convert::ArrayLike<'_>) -> PyResult<Self> {
        let (angular_velocity, acceleration) = (convert::vector3(&angular_velocity)?, convert::vector3(&acceleration)?);
        Ok(Self(tj::ImuSample { angular_velocity, acceleration }))
    }
    #[getter]
    fn angular_velocity<'py>(&self, py: Python<'py>) -> Array1<'py> {
        self.0.angular_velocity.as_slice().to_pyarray(py)
    }
    #[getter]
    fn acceleration<'py>(&self, py: Python<'py>) -> Array1<'py> {
        self.0.acceleration.as_slice().to_pyarray(py)
    }
}

#[pyclass(frozen, module = "thunderjaw.core")]
pub struct PositionFix(pub tj::PositionFix<f64>);
#[pymethods]
impl PositionFix {
    #[new]
    fn new(position: ArrayLike<'_>, covariance: ArrayLike<'_>) -> PyResult<Self> {
        Ok(Self(tj::PositionFix { position: convert::vector3(&position)?.into(), covariance: convert::matrix3(&covariance)? }))
    }
    #[getter]
    fn covariance<'py>(&self, py: Python<'py>) -> Array2<'py> { convert::array2(py, &self.0.covariance) }
    #[getter]
    fn position<'py>(&self, py: Python<'py>) -> Array1<'py> {
        self.0.position.coords.as_slice().to_pyarray(py)
    }
}

#[pyclass(frozen, module = "thunderjaw.core")]
pub struct Detection(pub tj::Detection<f64>);
#[pymethods]
impl Detection {
    #[new]
    fn new(position: ArrayLike<'_>, covariance: ArrayLike<'_>) -> PyResult<Self> {
        let covariance = convert::matrix3(&covariance)?;
        Ok(Self(tj::Detection { position: convert::vector3(&position)?.into(), covariance }))
    }
    #[getter]
    fn covariance<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray2<f64>> { convert::array2(py, &self.0.covariance) }
    fn to_parent(&self, parent_to_child: Placed) -> Self { Self(self.0.to_parent(&parent_to_child.0)) }
    #[getter]
    fn position<'py>(&self, py: Python<'py>) -> Array1<'py> {
        self.0.position.coords.as_slice().to_pyarray(py)
    }
}

#[pyclass(frozen, module = "thunderjaw.core")]
pub struct RangeBearing(pub tj::RangeBearing<f64>);
#[pymethods]
impl RangeBearing {
    #[getter]
    fn landmark(&self) -> u32 { self.0.landmark }
    #[getter]
    fn range(&self) -> f64 { self.0.range }
    #[getter]
    fn bearing(&self) -> f64 { self.0.bearing }
    #[getter]
    fn range_deviation(&self) -> f64 { self.0.range_deviation }
    #[getter]
    fn bearing_deviation(&self) -> f64 { self.0.bearing_deviation }
}

#[pyclass(frozen, module = "thunderjaw.core")]
pub struct DepthImage(pub tj::DepthImage<f64>);
#[pymethods]
impl DepthImage {
    /// Of a real camera: a row for each row of pixels, in metres, and two numbers in pixels as its
    /// calibration gives them.
    #[new]
    fn new(depths: ArrayLike<'_>, focal: [f64; 2], centre: [f64; 2]) -> PyResult<Self> {
        let [height, width] = *depths.shape() else { return Err(PyValueError::new_err(format!("expected rows of depths, got shape {:?}", depths.shape()))) };
        let camera = tj::CameraIntrinsics { width: width as u32, height: height as u32, focal, centre };
        Ok(Self(tj::DepthImage { camera, depths: depths.as_array().iter().copied().collect() }))
    }
    /// Height by width, in metres along the camera's axis.
    #[getter]
    fn depths<'py>(slf: &Bound<'py, Self>) -> PyResult<Bound<'py, PyArray2<f64>>> {
        let image = &slf.get().0;
        let flat = convert::view_numbers(slf.clone().into_any(), &image.depths);
        flat.reshape([image.camera.height as usize, image.camera.width as usize])
    }
}
