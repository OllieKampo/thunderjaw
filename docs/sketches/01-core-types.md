# Sketch 1: Core types

_One of the [API sketches](README.md): indicative code for the planned API, not the crates themselves._

`thunderjaw-core` holds the types every other crate passes around, so its shapes decide what the other nineteen chunks look like. Everything here lands in 0.1.0 unless a comment says otherwise.

## Numbers (`math.rs`)

Every type is generic over one sealed trait, `Float`, which only `f32` and `f64` implement. `f64` is the default, so most code never names it.

```rust
pub use nalgebra::{
    Point, Point2, Point3, SMatrix as Matrix, SVector as Vector, UnitQuaternion as Rotation,
    Vector2, Vector3,
};

/// The number every Thunderjaw type is generic over: `f32` or `f64`, and nothing else.
pub trait Float: nalgebra::RealField + Copy + Default + private::Sealed {
    /// A constant written in the source, such as `T::lit(0.5)`.
    fn lit(value: f64) -> Self;
    fn to_f64(self) -> f64;
    /// What a sensor reports when nothing was hit.
    const INFINITY: Self;
    /// How many binary digits it holds: 24 or 53.
    const BITS: u32;
}
impl Float for f32 { /* ... */ }
impl Float for f64 { /* ... */ }

/// One constant, so the simulator, the filters and the dynamics cannot disagree about it.
pub const GRAVITY: f64 = 9.81; // m/s²

/// Wraps an angle into (-π, π].
pub fn wrap_angle<T: Float>(angle: T) -> T {
    let turn = T::two_pi();
    let wrapped = angle - turn * (angle / turn).round();
    if wrapped <= -T::pi() { wrapped + turn } else { wrapped }
}

/// The shortest turn that takes `from` to `to`.
pub fn angle_between<T: Float>(from: T, to: T) -> T {
    wrap_angle(to - from)
}
```

Two settings in `Cargo.toml` do much of the work for the promise that a run repeats on every platform:

```toml
[dependencies]
# libm-force: sin, exp and the rest come from one software library on every target.
# No "std": that feature is what brings in nalgebra's CPU-specific matrix kernels.
nalgebra = { version = "0.35", default-features = false, features = ["libm-force"] }
```

- **Algorithm code stays generic.** `x.sin()` on a `T: Float` goes through that one library. The same call on a plain `f64` goes to the platform's own.
- **The default type has one catch.** `Transform3::from_translation(2.0, 1.0, 0.5)` is `f64` with nothing said. A bare `Transform3::identity()` does not compile until something else fixes the type, so examples write `Transform3::<f64>::identity()`.

## Transforms (`transform.rs`)

Names and meanings follow aloy: `world_to_body` is the step from the parent frame to the child frame, chains read left to right, and points move with `to_parent` and `to_child`. What aloy leaves out on purpose is added here: `exp`, `log`, `plus` and `minus`, which every estimator needs.

```rust
/// A rigid transform in the plane: the step from a parent frame to a child frame.
pub struct Transform2<T: Float = f64> {
    pub angle: T,
    pub translation: Vector2<T>,
}

/// A rigid transform in space. Also a pose: the pose of a robot is `world_to_body`.
pub struct Transform3<T: Float = f64> {
    pub rotation: Rotation<T>,
    pub translation: Vector3<T>,
}

/// A small motion, or a velocity: linear part first, then angular.
pub struct Twist3<T: Float = f64> {
    pub linear: Vector3<T>,
    pub angular: Vector3<T>,
}
// Twist2 is the same with a Vector2 and one number.

impl<T: Float> Transform3<T> {
    pub fn new(rotation: Rotation<T>, translation: Vector3<T>) -> Self { /* ... */ }
    pub fn identity() -> Self { /* ... */ }
    pub fn from_translation(x: T, y: T, z: T) -> Self { /* ... */ }

    pub fn inverse(&self) -> Self {
        let rotation = self.rotation.inverse();
        Self::new(rotation, -(rotation * self.translation))
    }

    /// A point given in the child frame, in parent coordinates.
    pub fn to_parent(&self, point: Point3<T>) -> Point3<T> {
        self.rotation * point + self.translation
    }
    /// A point given in the parent frame, in child coordinates.
    pub fn to_child(&self, point: Point3<T>) -> Point3<T> {
        self.rotation.inverse() * (point - self.translation)
    }
    /// A direction is rotated and never moved.
    pub fn direction_to_parent(&self, direction: Vector3<T>) -> Vector3<T> {
        self.rotation * direction
    }
    pub fn direction_to_child(&self, direction: Vector3<T>) -> Vector3<T> { /* ... */ }

    /// Slerp for the rotation, a straight line for the translation.
    pub fn interpolate(&self, to: &Self, fraction: T) -> Self { /* ... */ }

    /// Turns a small motion into a transform. Solà and others (2018).
    pub fn exp(motion: &Twist3<T>) -> Self {
        let rotation = Rotation::from_scaled_axis(motion.angular);
        Self::new(rotation, left_jacobian(&motion.angular) * motion.linear)
    }
    /// The small motion that `exp` turns into this transform.
    pub fn log(&self) -> Twist3<T> {
        let angular = self.rotation.scaled_axis();
        Twist3 { linear: left_jacobian_inverse(&angular) * self.translation, angular }
    }

    /// This pose moved by a small motion given in its own frame. ICP, scan matching,
    /// the pose graph and the filters all add their corrections with this.
    pub fn plus(&self, motion: &Twist3<T>) -> Self {
        *self * Self::exp(motion)
    }
    /// The motion that takes `from` to this pose.
    pub fn minus(&self, from: &Self) -> Twist3<T> {
        (from.inverse() * *self).log()
    }

    /// Moves a twist, or its covariance, from the child frame to the parent frame.
    pub fn adjoint(&self) -> Matrix<T, 6, 6> { /* ... */ }

    /// The pose seen from above, for planners, trackers and 2D SLAM.
    pub fn to_planar(&self) -> Transform2<T> {
        let (_, _, yaw) = self.rotation.euler_angles();
        Transform2 { angle: yaw, translation: self.translation.xy() }
    }

    /// The one place `f64` and `f32` meet. Every shared type has a `cast`.
    pub fn cast<U: Float>(&self) -> Transform3<U> { /* ... */ }
}

/// `a * b` applies `b` first and then `a`:
/// `world_to_lidar = world_to_body * body_to_lidar`.
impl<T: Float> Mul for Transform3<T> {
    type Output = Self;
    fn mul(self, next: Self) -> Self {
        // Renormalised, so a million small steps still give a valid rotation.
        let rotation = Rotation::new_normalize((self.rotation * next.rotation).into_inner());
        Self::new(rotation, self.rotation * next.translation + self.translation)
    }
}

/// How a rotation bends the straight line a body would have moved along.
fn left_jacobian<T: Float>(angular: &Vector3<T>) -> Matrix3<T> {
    let t = angular.norm_squared();
    let w = angular.cross_matrix();
    let (a, b) = if t < T::lit(1e-2) {
        // The exact form loses all its digits here, in f32 long before f64.
        (
            T::lit(1.0 / 2.0) - t * (T::lit(1.0 / 24.0) - t * T::lit(1.0 / 720.0)),
            T::lit(1.0 / 6.0) - t * (T::lit(1.0 / 120.0) - t * T::lit(1.0 / 5040.0)),
        )
    } else {
        let angle = t.sqrt();
        ((T::one() - angle.cos()) / t, (angle - angle.sin()) / (t * angle))
    };
    Matrix3::identity() + w * a + w * w * b
}
// left_jacobian_inverse has the same shape. Transform2 has the same methods as Transform3,
// with shorter maths, and to_spatial(z) to go back to 3D.
```

**What** `f32` **costs.** At a turn of 0.0002 rad, the plain formula for `a` gives 0 in `f32` where the answer is 0.5. The branch above fixes that, and the same trap waits in most of the later chunks. As proposed, every crate's tests run in both number types.

## Time (`time.rs`)

Time is a whole number of nanoseconds, so a million steps of 2 ms land on exactly 2,000 s.

```rust
/// An instant in simulation time: nanoseconds since the start.
pub struct Time(i64);

/// A signed length of time. Not `std::time::Duration`, which cannot be negative.
pub struct Duration(i64);

impl Duration {
    pub const fn from_nanos(nanos: i64) -> Self { Self(nanos) }
    pub const fn from_millis(millis: i64) -> Self { Self(millis * 1_000_000) }
    /// The step of a loop, rounded to a whole nanosecond: 500 Hz gives exactly 2 ms.
    pub const fn from_hz(hz: u32) -> Self { Self(1_000_000_000 / hz as i64) }

    pub const fn as_nanos(self) -> i64 { self.0 }
    /// Seconds, for use inside an equation. Never add these up: add `Duration`s instead.
    pub fn as_secs<T: Float>(self) -> T { T::lit(self.0 as f64 * 1e-9) }
    /// How many whole steps fit, which is how a sensor's rate divides the clock.
    pub const fn div_steps(self, step: Self) -> i64 { self.0 / step.0 }
}
// Time + Duration, Time - Time, Duration ± Duration, Duration * i64. All saturate.
```

## Frames (`frame.rs`)

Plain transforms compose with no check, which suits the inside of an algorithm. `Framed` carries the two frame names and refuses a pair that does not meet, and `FrameTree` answers for any two frames of a robot.

```rust
/// A frame's name as a small number. The number is a hash of the name, so `"world"` is the
/// same frame in every tree, log and process, with no registry and nothing to allocate.
pub struct FrameId(u32);

impl FrameId {
    pub const WORLD: Self = Self::named("world");
    /// FNV-1a, which can run at compile time.
    pub const fn named(name: &str) -> Self { /* ... */ }
}

/// A value with the instant it was measured and the frame it is given in.
pub struct Stamped<V> {
    pub time: Time,
    pub frame: FrameId,
    pub value: V,
}

/// A transform that knows which two frames it joins.
pub struct Framed<X> {
    pub parent: FrameId,
    pub child: FrameId,
    pub transform: X,
}

impl<X: Mul<Output = X>> Framed<X> {
    /// Chains two transforms, and refuses a pair that does not meet at one frame.
    pub fn then(self, next: Self) -> Result<Self> {
        if self.child != next.parent {
            return Err(Error::FramesDoNotChain { expected: self.child, found: next.parent });
        }
        Ok(Self {
            parent: self.parent,
            child: next.child,
            transform: self.transform * next.transform,
        })
    }
}

/// Every frame of a robot and its world, each hung from one parent.
pub struct FrameTree<T: Float = f64> {
    nodes: BTreeMap<FrameId, Node<T>>, // ordered, so a walk repeats exactly
}

impl<T: Float> FrameTree<T> {
    /// Hangs a new frame from `parent`: a lidar from its robot's body, say.
    pub fn add(&mut self, parent: FrameId, name: &str, at: Transform3<T>) -> Result<FrameId>;
    /// Moves a frame, such as the body after each step.
    pub fn set(&mut self, frame: FrameId, parent_to_child: Transform3<T>) -> Result<()>;

    /// Every frame: its name, its parent's, and the step from the parent to it.
    pub fn iter(&self) -> impl Iterator<Item = (&str, &str, &Transform3<T>)>;

    /// The step between any two frames: up to the world from one, and down to the other.
    pub fn between(&self, parent: FrameId, child: FrameId) -> Result<Transform3<T>> {
        Ok(self.world_to(parent)?.inverse() * self.world_to(child)?)
    }

    fn world_to(&self, frame: FrameId) -> Result<Transform3<T>> {
        let (mut frame, mut found) = (frame, Transform3::identity());
        while frame != FrameId::WORLD {
            let node = self.nodes.get(&frame).ok_or(Error::UnknownFrame(frame))?;
            found = node.parent_to_child * found;
            frame = node.parent;
        }
        Ok(found)
    }
}
```

`add` refuses an unknown parent, a frame that is already placed, and two names that hash to the same number.

## Seeded noise (`noise.rs`)

Every random draw comes from an `Rng` the caller hands in. A child generator depends only on its parent's seed and an index, so adding a sensor never shifts another sensor's noise.

```rust
/// ChaCha8 inside, and no `rand` type in its signatures.
pub struct Rng {
    seed: [u8; 32],
    source: ChaCha8Rng,
}

impl Rng {
    pub fn new(seed: u64) -> Self { /* ... */ }

    /// The generator for one sensor, robot or environment. It never depends on how many
    /// numbers have been drawn, and children have children of their own.
    pub fn child(&self, index: u64) -> Self {
        let mut source = ChaCha8Rng::from_seed(self.seed);
        source.set_stream(index.wrapping_add(1)); // stream 0 is this generator's own
        let mut seed = [0; 32];
        source.fill_bytes(&mut seed);
        Self::from_bytes(seed)
    }

    /// Evenly spread over [0, 1).
    pub fn uniform<T: Float>(&mut self) -> T {
        // Only as many bits as the type holds, so an f32 never rounds up to 1.
        let bits = self.source.next_u64() >> (64 - T::BITS);
        T::lit(bits as f64 / (1u64 << T::BITS) as f64)
    }

    /// A whole number below `limit`, with no bias toward small ones. Lemire (2019).
    pub fn below(&mut self, limit: u64) -> u64 { /* ... */ }

    /// True with probability `chance`; a count that averages `mean`; a list in random order.
    pub fn happens<T: Float>(&mut self, chance: T) -> bool { /* ... */ }
    pub fn poisson<T: Float>(&mut self, mean: T) -> u32 { /* ... */ }
    pub fn shuffle<V>(&mut self, list: &mut [V]) { /* ... */ }

    /// One draw from a normal distribution. Box and Muller (1958).
    pub fn gaussian<T: Float>(&mut self, mean: T, deviation: T) -> T {
        let radius = (T::lit(-2.0) * (T::one() - self.uniform::<T>()).ln()).sqrt();
        let angle = T::two_pi() * self.uniform::<T>();
        mean + deviation * radius * angle.cos()
    }
}

/// A belief about N numbers: what they probably are, and how sure we are.
/// The filters keep their state in this same type.
pub struct Gaussian<const N: usize, T: Float = f64> {
    pub mean: Vector<T, N>,
    pub covariance: Matrix<T, N, N>,
}

impl<const N: usize, T: Float> Gaussian<N, T> {
    /// One draw. A number whose covariance is zero always comes out as its mean.
    pub fn sample(&self, rng: &mut Rng) -> Result<Vector<T, N>> {
        let root = /* a matrix whose square is the covariance: Cholesky, largest number first */;
        let unit = Vector::<T, N>::from_fn(|_, _| rng.gaussian(T::zero(), T::one()));
        Ok(self.mean + root * unit)
    }
}
```

Sizes come before the number type, as in `Gaussian<3>`, because Rust only lets the last parameters have defaults.

## Shared data types (`data/`)

Plain data with public fields. Poses and positions are always 3D, even for a robot on a flat floor, so one `Odometry` serves wheels and legs. Planar algorithms call `to_planar` as they take the value in. Scans, bearings and velocity commands are flat by nature and stay flat.

```rust
// data/motion.rs

/// Where a robot thinks it is by dead reckoning, and how it is moving now.
pub struct Odometry<T: Float = f64> {
    pub pose: Transform3<T>, // drifts without bound
    pub twist: Twist3<T>,    // in the body frame
    pub twist_covariance: Matrix<T, 6, 6>,
}

/// What a robot's body is asked to do. Trackers, the local planner and the gym share it.
pub struct VelocityCommand<T: Float = f64> {
    pub forward: T,  // m/s
    pub sideways: T, // m/s, positive to the left
    pub up: T,       // m/s, zero for ground robots
    pub turn: T,     // rad/s, positive anticlockwise
}

pub struct Path<T: Float = f64> {
    pub poses: Vec<Transform3<T>>,
    /// One speed per pose, once a speed profile has been worked out.
    pub speeds: Option<Vec<T>>,
}
// data/sensing.rs

pub struct ImuSample<T: Float = f64> {
    pub angular_velocity: Vector3<T>, // rad/s
    pub acceleration: Vector3<T>,     // m/s², what an accelerometer reads: +9.81 up at rest
}

pub struct PositionFix<T: Float = f64> { pub position: Point3<T>, pub covariance: Matrix<T, 3, 3> }
pub struct Detection<T: Float = f64> { pub position: Point3<T>, pub covariance: Matrix<T, 3, 3> }

pub struct RangeBearing<T: Float = f64> { // 0.3.0
    pub landmark: u32,
    pub range: T,
    pub bearing: T,
    pub range_deviation: T,
    pub bearing_deviation: T,
}

pub struct LaserScan<T: Float = f64> {
    pub start_angle: T,
    pub angle_step: T,
    pub min_range: T,
    pub max_range: T,
    pub ranges: Vec<T>, // infinity: nothing hit; minus infinity: too near; NaN: lost
    pub sweep: Duration, // from the first beam to the last, zero for a scan taken all at once
}

pub struct CameraIntrinsics<T: Float = f64> {
    pub width: u32,
    pub height: u32,
    pub focal: [T; 2],  // pixels
    pub centre: [T; 2], // pixels
}

pub struct DepthImage<T: Float = f64> {
    pub camera: CameraIntrinsics<T>,
    pub depths: Vec<T>, // row by row, with the same three special values
}

pub struct PointCloud<T: Float = f64> {
    pub points: Vec<Point3<T>>,
    pub normals: Option<Vec<Vector3<T>>>,
    pub intensity: Option<Vec<T>>,
    pub ages: Option<Vec<T>>, // s before the cloud's own time, for a lidar that sweeps
    pub seen_from: Point3<T>, // where the sensor was, in the cloud's frame (added)
}

impl<T: Float> PointCloud<T> {
    /// The fields are public, so a function that needs matching lengths checks first.
    pub fn validate(&self) -> Result<()> { /* ... */ }
}
// data/joints.rs: one entry per joint, in the order the robot's model lists them

pub struct JointState<T: Float = f64> {
    pub positions: Vec<T>,
    pub velocities: Vec<T>,
    pub efforts: Vec<T>,
}

pub enum JointCommand<T: Float = f64> {
    Torques(Vec<T>),
    /// Position targets. The gains belong to the actuator, as they do on the real motor.
    Targets { positions: Vec<T>, feed_forward: Option<Vec<T>> },
}

pub struct FootContacts<T: Float = f64> { // 0.6.0, one entry per foot
    pub touching: Vec<bool>,
    pub forces: Vec<Vector3<T>>, // on the foot, in the world frame
}
// data/command.rs, from 0.2.0: everything the app's controls, scenario scripts and link can say

// `RobotId(u16)`, a robot's place in its scenario, is in data/motion.rs.

#[non_exhaustive]
pub enum Command<T: Float = f64> {
    Robot { robot: RobotId, action: Action<T> },
    Clock(ClockCommand),
}

#[non_exhaustive]
pub enum Action<T: Float = f64> {
    Velocity(VelocityCommand<T>),
    Joints(JointCommand<T>), // 0.6.0
    Thrusts([T; 4]),         // newtons, one per rotor of a quadrotor; 0.5.0, added with chunk 2
    Waypoint(Point3<T>),     // go straight there
    Goal(Transform3<T>),     // plan a way there
    Explore,                 // 0.11.0
    Stop,
}

pub enum ClockCommand {
    Pause,
    Resume,
    Advance(Duration),
    Speed(f32), // times real time
}
// Telemetry and GroundTruth join this file in 0.11.0. Chunk 19 sketches them.
```

## Occupancy (`occupancy.rs`)

A map writer supplies two answers and gets the other four for free. The number of dimensions is a parameter, so the simulator's world can answer flat searches for ground robots and 3D searches for the quadrotor.

```rust
pub enum CellState { Free, Occupied, Unknown }

/// Free space in D dimensions, as the simulator knows it or as a map believes it.
pub trait Occupancy<const D: usize, T: Float = f64> {
    fn is_free(&self, point: &Point<T, D>) -> bool;
    fn is_segment_free(&self, from: &Point<T, D>, to: &Point<T, D>) -> bool;

    fn state(&self, point: &Point<T, D>) -> CellState {
        if self.is_free(point) { CellState::Free } else { CellState::Occupied }
    }

    /// Distance to the nearest obstacle, where the map knows it.
    fn clearance(&self, _point: &Point<T, D>) -> Option<T> {
        None
    }

    /// Where a segment is first blocked. The default halves the segment until the free part
    /// and the blocked part meet. A map that can cast a ray answers directly.
    fn first_hit(&self, from: &Point<T, D>, to: &Point<T, D>) -> Option<Point<T, D>> {
        if self.is_segment_free(from, to) {
            return None;
        }
        let (mut free, mut blocked) = (T::zero(), T::one());
        for _ in 0..24 {
            let middle = (free + blocked) * T::lit(0.5);
            if self.is_segment_free(from, &from.lerp(to, middle)) {
                free = middle;
            } else {
                blocked = middle;
            }
        }
        Some(from.lerp(to, blocked))
    }

    /// Extra cost of passing here, per metre. Zero in open space.
    fn cost(&self, _point: &Point<T, D>) -> T {
        T::zero()
    }
}
```

## Errors (`error.rs`)

```rust
pub type Result<T, E = Error> = core::result::Result<T, E>;

#[non_exhaustive]
pub enum Error {
    /// Two transforms were chained that do not meet at a shared frame.
    FramesDoNotChain { expected: FrameId, found: FrameId },
    UnknownFrame(FrameId),
    /// The frame already has a parent, or adding it would close a loop.
    FrameAlreadyPlaced(FrameId),
    /// Two different names hash to the same id.
    FrameNameClash(FrameId),
    NotPositiveDefinite,
    /// Arrays that must match in length do not, such as points and normals.
    LengthMismatch { expected: usize, found: usize },
}
```

## From Python: using it

`thunderjaw.core` arrives with step 1 of the Python track, in 0.5.0. Vectors are NumPy arrays or plain tuples, and frames go by name.

```python
import numpy as np
from math import radians
from thunderjaw.core import FrameError, FrameTree, PointCloud, Rng, Transform3

# a_to_b is the step from frame A to frame B, and chains read left to right.
world_to_body = Transform3.from_yaw_pitch_roll(radians(90), 0.0, 0.0, translation=(2.0, 1.0, 0.0))
body_to_lidar = Transform3.from_translation(0.1, 0.0, 0.4)
world_to_lidar = world_to_body * body_to_lidar

world_to_lidar.to_parent((4.0, 0.0, 0.0))         # one lidar point, in world coordinates
hits = np.random.default_rng(0).normal(size=(1000, 3))
world_to_lidar.to_parent(hits)                    # or a thousand, in one call

# Frames by name.
frames = FrameTree()
frames.add("world", "rover", world_to_body)
frames.add("rover", "rover/lidar", body_to_lidar)
frames.between("world", "rover/lidar")            # the same as world_to_lidar
try:
    frames.between("world", "rover/camera")
except FrameError as error:                       # a ValueError
    print(error)

# A seed gives the same numbers in Rust and in Python.
rng = Rng(seed=7)
rng.gaussian(0.0, 0.02)
rng.child(0).gaussian_array(0.0, 0.02, count=1000)    # its own stream, and the bulk form

# A cloud's points are a view of Rust's memory, not a copy, and read-only.
cloud = PointCloud(hits)
cloud.points[:, 2].mean()
```

## From Python: how a class is bound

Every later chunk reuses one of three patterns, so later pages show a binding only where it differs.

| Kind of type | Pattern | Example |
| --- | --- | --- |
| A value | Frozen, compared by value | `Transform3` |
| Data in bulk | Frozen, with read-only NumPy views of its memory | `PointCloud` |
| Something with state | `&self` and a lock inside Rust, so it is safe without the GIL | `Rng`, `FrameTree` |

```rust
// python/src/core.rs
use thunderjaw_core as tj;

/// A value.
#[pyclass(frozen, eq, module = "thunderjaw.core")]
#[derive(Clone, Copy, PartialEq)]
pub struct Transform3(pub tj::Transform3<f64>);

#[pymethods]
impl Transform3 {
    #[staticmethod]
    fn from_translation(x: f64, y: f64, z: f64) -> Self {
        Self(tj::Transform3::from_translation(x, y, z))
    }

    fn __mul__(&self, next: &Self) -> Self {
        Self(self.0 * next.0)
    }

    /// One point, or an N×3 array of them.
    fn to_parent<'py>(
        &self,
        py: Python<'py>,
        points: ArrayLike<'py>,
    ) -> PyResult<Bound<'py, PyArrayDyn<f64>>> {
        convert::map_points(py, &points, |p| self.0.to_parent(p))
    }
    // and so on, one line per Rust method
}

/// Data in bulk.
#[pyclass(frozen, module = "thunderjaw.core")]
pub struct PointCloud(pub tj::PointCloud<f64>);

#[pymethods]
impl PointCloud {
    #[getter]
    fn points<'py>(slf: &Bound<'py, Self>) -> Bound<'py, PyArray2<f64>> {
        convert::view_rows(slf.clone().into_any(), &slf.get().0.points)
    }
}

/// Something with state.
#[pyclass(frozen, module = "thunderjaw.core")]
pub struct Rng(Mutex<tj::Rng>);

#[pymethods]
impl Rng {
    fn gaussian(&self, mean: f64, deviation: f64) -> f64 {
        self.lock().gaussian(mean, deviation)
    }
    /// The bulk form: the same numbers as `count` single calls, in one call.
    fn gaussian_array<'py>(
        &self,
        py: Python<'py>,
        mean: f64,
        deviation: f64,
        count: usize,
    ) -> Bound<'py, PyArray1<f64>> {
        let mut rng = self.lock();
        convert::array1(py, (0..count).map(|_| rng.gaussian(mean, deviation)).collect())
    }
}
// python/src/convert.rs: the helpers every area shares

exception! { FrameError, PyValueError, "thunderjaw.core" } // our own macro: a class like any other

/// Rust errors become built-in exceptions, or a subclass of one.
pub fn raise(error: tj::Error) -> PyErr { /* ... */ }

/// Anything NumPy can read as f64: a list, a tuple, an f32 array.
pub type ArrayLike<'py> = PyArrayLikeDyn<'py, f64, AllowTypeChange>;

/// A read-only NumPy view of memory that a frozen Python object owns. No copy.
pub fn view_rows<'py>(owner: Bound<'py, PyAny>, data: &[Point3<f64>]) -> Bound<'py, PyArray2<f64>> {
    let rows = ArrayView2::from_shape((data.len(), 3), bytemuck::cast_slice(data))
        .expect("three numbers per point");
    // SAFETY: the owner is frozen, so its memory never moves or changes, and the array
    // holds a reference to the owner, so the memory outlives every view.
    let array = unsafe { PyArray2::borrow_from_array(&rows, owner) };
    array.readwrite().make_nonwriteable();
    array
}
```

## Questions the code raised

Writing the types out turned up ten choices. C1 was settled on 22 December 2026, and the other nine were agreed with the chunk the same day. All ten are in the design.

| \# | Question | In the sketch | The other way |
| --- | --- | --- | --- |
| C1 | How does the quadrotor climb? `VelocityCommand` held forward, sideways and turn rate, and it is what the path trackers hand the quadrotor | Decided (22 December 2026): it gains an upward speed, zero for ground robots | A command of its own for the quadrotor, or waiting until 0.5.0 |
| C2 | Which way does a transform's name read? | As in aloy: `world_to_body` is the step from world to body | The design's simulator page says "body-to-world" for the same transform, so that sentence would change |
| C3 | Are shared poses 2D or 3D? | Always 3D, flattened by planar algorithms | A 2D and a 3D version of each type, which catches mix-ups when compiling but doubles the types |
| C4 | How does `Occupancy` say 2D or 3D? | A size parameter, `Occupancy<2>` or `Occupancy<3>`, so one world can answer both | A point type fixed by each map, as on Crate structures, which reads shorter but lets a world answer only one |
| C5 | Where do speeds along a path live? | An optional list on `Path`, because `planning` writes them, `control` reads them, and both see only `core` | A separate type in `core` |
| C6 | Crate structures lists a `Gaussian` in both `core` and `filters`. Are they one type? | One, in `core`, which filters use for their state | Two types, one of them renamed |
| C7 | Where are frames checked? | Only in `Framed` and `FrameTree`. A frame's id is a hash of its name, so a Rust error prints a number and not the name | Every transform carries its two frames, which is safer and slower |
| C8 | Can a script send joint targets? | Yes, `Action::Joints` from 0.6.0, which poses from inverse kinematics need. The design's command list does not have it | A separate path for joint commands |
| C9 | Which number type does Python see? | `f64` everywhere, except the gym's `f32` arrays | Both, which binds every class twice |
| C10 | How are the maths functions fixed across platforms? | nalgebra's own switch for one software library, with its `std` feature off. The cost in speed is not measured yet | Thunderjaw wraps each function itself |

## What was checked

The Rust compiles, passes nine small tests with the transform maths run in both number types, and builds for the Cortex-M4F without `std` and for `wasm32`. The Python package builds, the example above runs, and one seed gives the same draws from Rust and from Python. The excerpts on this page are trimmed: `serde` derives, `alloc` gates and routine bodies are left out.

**Added on 22 December.** With the `serde` feature, a `Time` or `Duration` is written as seconds in a text format such as TOML, and as whole nanoseconds in a log. `FrameTree` can list its frames.

**Added on 23 December.** `Gaussian::sample` also takes a covariance that is zero in some direction, as the noise of wheels that cannot slide sideways is. `ImuNoise` moved here from the simulator, because the filters weigh IMU readings by the same three numbers. [Chunk 3](03-simulator-sensors.md) shows it.

**Added on 23 December.** `Detection::to_parent` brings a detection from the sensor's frame into its parent's, covariance included. `TrackedObject` is what a tracker says about one moving thing: a `TrackId`, a place, a velocity and how sure both are. [Chunk 7](07-tracking.md) shows them.

**Added on 25 December.** `RobotId` moved to `data/motion.rs`, because core did not build without `alloc` any more. In Python, every area is a module that Rust declares, and errors are ordinary classes. The type stubs can then be written from the Rust code. [Chunk 20](20-everything-together.md) shows it.
