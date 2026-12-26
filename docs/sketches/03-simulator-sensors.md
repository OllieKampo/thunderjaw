# Sketch 3: Simulator: sensors

_One of the [API sketches](README.md): indicative code for the planned API, not the crates themselves._

Ten sensors read the true state of the simulation and give measurements with realistic errors. This page covers what they share, each sensor, the faults that can be switched on, and how readings come out of a step. Scenario files and recording are [chunk 4](04-simulator-scenarios.md).

| Part | Lands in |
| --- | --- |
| `Sensor` trait, mounting, wheel odometry, IMU, GPS, 2D lidar | 0.2.0 |
| Delay, jitter and lost readings | 0.2.0 |
| Detector, beacon receiver | 0.3.0 |
| Joint encoders, foot switches | 0.6.0 |
| 3D lidar, depth camera | 0.9.0 |
| Wheel slip, GPS drift, lidar sweep | One at a time after 0.2.0 |

## What every sensor shares (`sensor/mod.rs`)

A sensor type holds its settings and nothing else. What it remembers between readings is a second type, `State`. The simulation decides when a reading is due and stamps it with its time and frame, so a sensor only has to measure.

```rust
pub trait Sensor<T: Float = f64>: Send {
    /// What it gives, as a type, so a reading comes back as one.
    type Output: Measurement<T>;
    /// What it remembers from one reading to the next: a bias, a running pose, or nothing.
    type State: Default + Send;

    fn frame(&self) -> SensorFrame { SensorFrame::Mount }

    /// Called once, as the sensor is mounted. It may note where things begin, or refuse.
    fn start(&self, scene: &Scene<'_, T>, noise: &mut Rng) -> Result<Self::State> {
        Ok(Self::State::default())
    }

    /// One reading, or `None` when there is nothing to report. Called only when one is due.
    /// `faults` is missing when faults are switched off, and is a stream of its own, so
    /// switching them never changes the ordinary noise.
    fn sense(
        &self,
        state: &mut Self::State,
        scene: &Scene<'_, T>,
        noise: &mut Rng,
        faults: Option<&mut Rng>,
    ) -> Result<Option<Self::Output>>;
}

/// The frame a sensor's readings are given in.
pub enum SensorFrame {
    /// The sensor itself, which moves with the robot: a lidar, an IMU.
    Mount,
    /// Where the robot's body was when the sensor was mounted: odometry.
    Start,
    World, // GPS
}

/// What a sensor may look at: the truth, and its own place in it.
pub struct Scene<'a, T: Float = f64> {
    pub world: &'a World,
    pub robot: &'a dyn Robot<T>,
    pub targets: &'a [Target<T>],
    pub movers: &'a [Mover<T>], // people and the like, since chunk 12
    pub landmarks: &'a [Point3<T>],
    pub body_to_sensor: Transform3<T>,
    pub time: Time,
    pub interval: Duration, // since this sensor's last reading
}

impl<T: Float> Scene<'_, T> {
    pub fn body(&self) -> &BodyState<T> { self.robot.state() }
    pub fn pose(&self) -> Transform3<T> { self.body().pose * self.body_to_sensor }
    /// Where it was a moment ago, for a sensor that takes time over one reading.
    pub fn pose_before(&self, ago: T) -> Transform3<T> { /* back along the body's twist */ }
    /// How fast the sensor itself moves. Off the middle of a turning robot this is not how fast
    /// the robot moves.
    pub fn velocity(&self) -> Vector3<T> { /* ... */ }

    /// A point of the world in the sensor's own frame, if it is in view and nothing solid
    /// stands in between.
    pub fn look(&self, view: &View<T>, point: &Point3<T>) -> Option<Point3<T>> { /* one ray */ }
}

/// How far a sensor sees and how wide, measured in its own level plane.
pub struct View<T: Float = f64> { pub range: T, pub width: T }
```

Mounting gives back a typed handle, and a report answers it with that type. The recorder, `link` and Python need one type for everything, which is `Reading` in `core`.

```rust
// core, data/reading.rs, from 0.2.0. A macro writes the conversions both ways.
#[non_exhaustive]
pub enum Reading<T: Float = f64> {
    Odometry(Odometry<T>),
    Imu(ImuSample<T>),
    Position(PositionFix<T>),
    Scan(LaserScan<T>),
    Detections(Vec<Detection<T>>),  // 0.3.0
    Beacons(Vec<RangeBearing<T>>),  // 0.3.0
    Joints(JointState<T>),          // 0.6.0
    Feet(FootContacts<T>),          // 0.6.0
    Cloud(PointCloud<T>),           // 0.9.0
    Depth(DepthImage<T>),           // 0.9.0
    Numbers(Vec<T>), // from a sensor that Thunderjaw does not know, such as one in Python
}

pub trait Measurement<T: Float = f64>: Into<Reading<T>> + 'static {
    fn from_reading(reading: &Reading<T>) -> Option<&Self>;
}

// sim, simulation.rs
pub struct SensorId<O> { pub index: u16, /* and O, which is only a type */ }

impl<T: Float> Simulation<T> {
    /// Puts a sensor on a robot, `at` a place on its body, to read `hz` times a second. Its
    /// frame is named after both, as in `rover/lidar`.
    pub fn mount<S: Sensor<T> + 'static>(
        &mut self,
        robot: RobotId,
        name: &str,
        at: Transform3<T>,
        hz: f64,
        sensor: S,
    ) -> Result<SensorId<S::Output>> {
        // The noise belongs to the name, so adding a sensor never changes what another one says.
        let draws = self.seed.child(SENSORS).child(FrameId::named(&name).as_u32().into());
        let (mut noise, fault_draws) = (draws.child(0), draws.child(1));
        /* start it, hang its frame in the tree, and keep it */
    }
}

impl<T: Float> Report<T> {
    pub fn readings_of<O: Measurement<T>>(
        &self,
        sensor: SensorId<O>,
    ) -> impl Iterator<Item = Stamped<&O>> { /* ... */ }
}

// Using it. `scan.value` is a `LaserScan`, and the compiler knows it.
let lidar = simulation.mount(rover, "lidar", place, 10.0, Lidar2::default())?;
for scan in simulation.step()?.readings_of(lidar) {
    println!("{:?}: {:?}", scan.time, scan.value.ranges);
}
```

## Wheel odometry (`sensor/odometry.rs`)

It takes the true motion since its last reading, adds errors, and adds the result to its own running pose. The errors are set as a standard deviation after one metre or one radian, and grow with the square root of the distance.

```rust
pub struct WheelOdometry<T: Float = f64> {
    pub noise: OdometryNoise<T>,
    pub radius_error: T,       // 0.01 if the wheels are 1% larger than the robot thinks
    pub base_error: T,         // the same for the wheel base, which bends the path
    pub slip: Option<Slip<T>>, // a fault
}

pub struct OdometryNoise<T: Float = f64> {
    pub distance_per_metre: T,  // m
    pub distance_per_radian: T, // m
    pub turn_per_metre: T,      // rad
    pub turn_per_radian: T,     // rad
}

/// Now and then the wheels spin faster than the robot moves.
pub struct Slip<T: Float = f64> {
    pub every: T,  // m between slips, on average
    pub length: T, // m of driving that one slip lasts
    pub extra: T,  // 0.3 counts 30% too much while it lasts
}

pub struct OdometryState<T: Float = f64> {
    believed: Transform3<T>, // since the start, so it begins at the identity
    truth: Transform3<T>,    // at the last reading
    slipping: T,             // m still to go
}

// The heart of `sense`:
let moved = scene.body().pose.minus(&state.truth); // in the body's own frame
let (forward, sideways, turn) = (moved.linear.x, moved.linear.y, moved.angular.z);
let scale = /* 1 / (1 + radius_error), and more while slipping */;

// Variances add up along the way, so each is in proportion to the distance and not to its square.
let n = &self.noise;
let variance = |per_metre: T, metres: T, per_radian: T| {
    per_metre * per_metre * metres.abs() + per_radian * per_radian * turn.abs()
};
let variances = [
    variance(n.distance_per_metre, forward, n.distance_per_radian),
    variance(n.distance_per_metre, sideways, T::zero()),
    variance(n.turn_per_metre, moved.linear.norm(), n.turn_per_radian),
];
let [a, b, c] = variances.map(|v| noise.gaussian(T::zero(), v.sqrt()));
let counted = Twist3::planar(
    forward * scale + a,
    sideways * scale + b,
    turn * scale * (T::one() + self.base_error) + c,
);
state.believed = state.believed.plus(&counted);
// The twist is `counted` over the interval, with these variances as its covariance.
```

## IMU (`sensor/imu.rs`)

Each reading is the average since the one before, which is what a real IMU gives. Adding the readings up then gives the true change, however slowly it reads.

```rust
pub struct Imu<T: Float = f64> {
    pub gyro: ImuNoise<T>,          // of rad/s
    pub accelerometer: ImuNoise<T>, // of m/s²
}

/// In `core` since chunk 6, because the filters weigh readings by the same three numbers.
pub struct ImuNoise<T: Float = f64> {
    pub density: T,    // per √Hz, so the noise of one reading grows with the rate
    pub bias_walk: T,  // per √s
    pub start_bias: T, // the spread of the bias at switch-on
}

pub struct ImuState<T: Float = f64> {
    gyro_bias: Vector3<T>,
    accelerometer_bias: Vector3<T>,
    pose: Transform3<T>,  // of the sensor, at the last reading
    velocity: Vector3<T>, // likewise, in the world frame
}

// The heart of `sense`:
let dt = scene.interval.as_secs::<T>();
let (pose, velocity) = (scene.pose(), scene.velocity());
let turned = (last.pose.rotation.inverse() * pose.rotation).scaled_axis() / dt;
// An accelerometer feels every push but gravity's. At rest that is the floor, pushing up.
let push = (velocity - last.velocity) / dt + Vector3::z() * T::lit(GRAVITY);
let push = last.pose.interpolate(&pose, T::lit(0.5)).direction_to_child(push);
(last.pose, last.velocity) = (pose, velocity);
Ok(Some(ImuSample {
    angular_velocity: self.gyro.apply(turned, &mut last.gyro_bias, dt, noise),
    acceleration: self.accelerometer.apply(push, &mut last.accelerometer_bias, dt, noise),
}))

// And ImuNoise::apply, once for each of the two:
*bias += random(self.bias_walk * dt.sqrt(), rng);
truth + *bias + random(self.density / dt.sqrt(), rng)
```

## GPS (`sensor/gps.rs`)

```rust
pub struct Gps<T: Float = f64> {
    pub level_noise: T,  // m, on x and on y
    pub height_noise: T, // m
    pub outages: Vec<Outage<T>>,
    pub drift: Option<GpsDrift<T>>, // a fault
}

/// Where or when there is no fix.
pub enum Outage<T: Float = f64> {
    During { from: Time, to: Time },
    Inside { low: Point3<T>, high: Point3<T> }, // a box
}

/// An error that moves slowly and sometimes jumps. The receiver does not know about it, so the
/// covariance it reports is too small, which is what makes this a fault and not noise.
pub struct GpsDrift<T: Float = f64> {
    pub size: T,              // m, its usual size
    pub memory: Duration,     // how long an error lasts
    pub jump: T,              // m
    pub jump_every: Duration, // on average
}

// The drift, which fades with time and is topped up, so its usual size is the same at any rate:
let keep = (-dt / memory).exp();
let fresh = drift.size * (T::one() - keep * keep).sqrt();
offset[axis] = offset[axis] * keep + faults.gaussian(T::zero(), fresh);
```

## Lidars (`sensor/lidar.rs`)

Both lidars share the rule for what one beam reads. A noise value is drawn for every beam, hit or not, so a change in front of one beam does not change the noise of the others.

```rust
/// What one beam can measure.
pub struct Beam<T: Float = f64> { pub min_range: T, pub max_range: T, pub noise: T }

impl<T: Float> Beam<T> {
    /// Infinity for nothing hit, and minus infinity for something too near to measure.
    fn read(&self, range: Option<T>, error: T) -> T {
        match range {
            None => T::INFINITY,
            Some(range) if range < self.min_range => -T::INFINITY,
            Some(range) if range + error > self.max_range => T::INFINITY,
            Some(range) => (range + error).max(self.min_range),
        }
    }
}

/// Sweeps one plane.
pub struct Lidar2<T: Float = f64> {
    pub beams: u32,
    pub width: T, // rad, centred on the sensor's x axis
    pub beam: Beam<T>,
    /// A fault: how long one turn takes. The robot moves meanwhile, which bends the scan.
    pub sweep: Duration,
}

/// Several rings, one above the other. It gives the points it hit and nothing else.
pub struct Lidar3<T: Float = f64> {
    pub rings: Vec<T>, // rad above the level, one for each ring
    pub beams: u32,    // in each ring
    pub width: T,
    pub beam: Beam<T>,
    pub sweep: Duration,
}

// The heart of Lidar2::sense:
let (start_angle, angle_step) = fan(self.beams, self.width); // a full circle has no double beam
let sweep = if faults.is_some() { self.sweep } else { Duration::ZERO };
let still = scene.pose();
let ranges = (0..self.beams).map(|i| {
    let from = match sweep {
        Duration::ZERO => still,
        _ => scene.pose_before(age(i, self.beams, sweep)),
    };
    let (sin, cos) = (start_angle + angle_step * T::lit(f64::from(i))).sin_cos();
    let hit = self.beam.cast(scene, &from, Vector3::new(cos, sin, T::zero()));
    let error = noise.gaussian(T::zero(), self.beam.noise);
    self.beam.read(hit.map(|hit| hit.range), error)
});
```

A swept scan says how long the sweep took, so a reader can straighten it again. In the 3D lidar, a beam that hits nothing leaves no point, so a map built from clouds cannot tell empty space from space it never saw. [Chunk 17](17-mapping.md) comes back to that.

## Depth camera (`sensor/depth.rs`)

```rust
/// One ray for each pixel. A depth is the distance along the camera's axis, not along the ray.
pub struct DepthCamera<T: Float = f64> {
    pub camera: CameraIntrinsics<T>, // 80 by 60 pixels unless set
    pub min_depth: T,
    pub max_depth: T,
    pub noise: T, // m at a depth of 1 m. Grows with the square: Khoshelham and Elberink (2012)
}

// core, data/sensing.rs
impl<T: Float> CameraIntrinsics<T> {
    /// A camera that sees `angle` radians from its left edge to its right one.
    pub fn from_width(width: u32, height: u32, angle: T) -> Self { /* ... */ }

    /// The way a pixel looks, for one metre of depth. The camera looks along x, with y to the
    /// left and z up, like every other frame in Thunderjaw.
    pub fn ray(&self, column: T, row: T) -> Vector3<T> {
        let left = (self.centre[0] - column) / self.focal[0];
        let up = (self.centre[1] - row) / self.focal[1];
        Vector3::new(T::one(), left, up)
    }
}
```

## Detector (`sensor/detector.rs`)

It sees targets and people, misses some, and sees some that are not there. Walls block it, and the list comes out in random order.

```rust
pub struct Detector<T: Float = f64> {
    pub view: View<T>,
    pub detects: T,      // the chance of seeing a target that is in view
    pub false_alarms: T, // in one reading, on average
    pub noise: T,        // m, on each axis
}

impl<T: Float> Detector<T> {
    /// False alarms per square metre, which the trackers ask for.
    pub fn clutter(&self) -> T { self.false_alarms / self.view.area() }
}

// The heart of `sense`:
let mut seen = Vec::new();
for target in scene.targets {
    let found = noise.happens(self.detects);
    seen.extend(scene.look(&self.view, &target.position).filter(|_| found));
}
for _ in 0..noise.poisson(self.false_alarms) {
    // The root spreads them evenly over the area. Without it they crowd the middle.
    let range = self.view.range * noise.uniform::<T>().sqrt();
    let bearing = self.view.width * (noise.uniform::<T>() - T::lit(0.5));
    let (sin, cos) = bearing.sin_cos();
    seen.push(Point3::new(range * cos, range * sin, T::zero()));
}
// Shuffled, because a fixed order would tell a tracker which detection is which.
noise.shuffle(&mut seen);
// Then Gaussian noise on each position, and the covariance that goes with it.
```

## Beacons, joints and feet (`sensor/beacon.rs`, `sensor/joints.rs`)

```rust
/// Hears landmarks at known places, each by its number. Walls block it too.
pub struct BeaconReceiver<T: Float = f64> {
    pub view: View<T>,
    pub range_noise: T,   // m, along the floor
    pub bearing_noise: T, // rad
}
// Landmarks belong to the simulation, so every robot hears the same ones:
let number = simulation.add_landmark(place);

/// Joint angles in whole counts of the encoder, and noisy velocities.
pub struct JointEncoders<T: Float = f64> { pub resolution: T, pub velocity_noise: T }

/// Whether each foot is down. It cannot tell how hard, so the forces stay empty.
pub struct FootSwitches<T: Float = f64> { pub threshold: T } // N

// The robot answers for its joints and feet, and a robot on wheels has none:
pub trait Robot<T: Float = f64>: Send {
    // ... as in chunk 2, and
    fn joints(&self) -> Option<&JointState<T>> { None }
    fn feet(&self) -> Option<&FootContacts<T>> { None }
}
```

Mounting joint encoders on a wheeled robot is refused with `Error::NothingToSense`. The jointed robot itself is [chunk 14](14-contact-and-actuators.md).

## Faults (`sensor/fault.rs`)

Faults come in two kinds. A reading can be late or lost on its way, whatever the sensor, and those three settings sit beside the sensor. A sensor can also be wrong in a way of its own, such as a drifting GPS, and that is a setting of that sensor. Nothing is set by default, and one switch turns all of it off, so a demo can be run both ways.

```rust
/// What can go wrong between any sensor and whoever listens to it. All zero unless it is set.
pub struct Faults<T: Float = f64> {
    pub delay: Duration,
    pub jitter: Duration, // added to the delay, evenly spread from nothing to this
    pub loss: T,          // the chance that a reading never arrives
}

impl<T: Float> Simulation<T> {
    pub fn set_faults<O>(&mut self, sensor: SensorId<O>, faults: Faults<T>) { /* ... */ }
    pub fn switch_faults(&mut self, on: bool) { /* every fault, of both kinds */ }
}

/// Readings on their way. The order is the arrival time, then the sensor, then a count, so two
/// that arrive together are always handed over in the same order.
type Post<T> = BTreeMap<(Time, u16, u64), Stamped<Reading<T>>>;

// Sending one off:
let mut arrival = scene.time;
if faults_on {
    // Both drawn every time, so one setting does not change what the other does.
    let late = self.fault_draws.uniform::<f64>() * self.faults.jitter.as_secs::<f64>();
    if self.fault_draws.happens(self.faults.loss) {
        return Ok(());
    }
    arrival = arrival + self.faults.delay + Duration::from_secs(late);
}
// One sensor's readings never overtake each other, as on a cable.
self.last_arrival = self.last_arrival.max(arrival);
post.insert((self.last_arrival, index, self.taken), stamped);
```

## Where sensors come in a step (`simulation.rs`)

Steps 1 to 5 are in [chunk 2](02-simulator-world-and-robots.md): orders, movers, robots, targets and the clock.

```rust
// 6. Every sensor that is due.
for (i, mounted) in self.sensors.iter_mut().enumerate() {
    if self.clock.is_due(mounted.since, mounted.steps_between) {
        let scene = Scene { /* the world, its robot, the targets, the time */ };
        mounted.read(i as u16, &scene, self.faults_on, &mut self.post)?;
    }
}
// 7. Hand over what has arrived. Without faults that is what was just read.
while let Some(reading) = arrived(&mut self.post, time) {
    self.report.readings.push(reading);
}
// 8. The recorder (chunk 4).
```

A late reading keeps the time it was measured at. The receiver compares that with the report's own time to see how old it is.

## From Python: using it

This example runs as it stands. Sensors written in Python arrive with step 3 of the Python track, in 0.7.0.

```python
import numpy as np

from thunderjaw import sim
from thunderjaw.core import Transform3, VelocityCommand

world = sim.World()
world.add_box(size=(0.2, 6.0, 1.0), pose=Transform3.from_translation(5.0, 0.0, 0.5))
simulation = sim.Simulation(world, step=0.002, seed=7)
rover = simulation.add_robot("rover", sim.DiffDrive(), start=Transform3.identity())

# A sensor is a few settings. Mounting it says where it sits and how often it reads.
wheels = rover.mount("wheels", sim.WheelOdometry(), hz=50)
imu = rover.mount("imu", sim.Imu(), hz=250)
lidar = rover.mount(
    "lidar",
    sim.Lidar2(beams=181, width=np.pi, max_range=8.0),
    hz=10,
    at=Transform3.from_translation(0.1, 0.0, 0.3),
    faults=sim.Faults(delay=0.03, jitter=0.02, loss=0.05),
)

# A control loop at 50 Hz: run a little, read what arrived, decide.
speed = 1.0
while simulation.time < 6.0:
    report = simulation.run(seconds=0.02)
    for scan in report.readings_of(lidar):
        ahead = scan.value.ranges[np.abs(scan.value.angles) < 0.2].min()
        speed = 1.0 if ahead > 1.5 else 0.0
    rover.drive(VelocityCommand(forward=speed))

# Or run for a while and take everything at once.
report = simulation.run(seconds=1.0)
gyro = np.array([sample.value.angular_velocity for sample in report.readings_of(imu)])  # 250 × 3
report.readings_of(wheels)[-1].value.pose.translation  # where the wheels think it is

# A sensor of your own: look at the scene, and give numbers or one of Thunderjaw's readings.
class Sonar(sim.Sensor):
    """Three beams in a narrow cone. It hears whatever is nearest."""

    def sense(self, scene, noise):
        cone = [(1.0, side, 0.0) for side in (-0.2, 0.0, 0.2)]
        nearest = min(scene.cast_ray(beam, max_range=4.0) for beam in cone)
        return nearest + noise.gaussian(0.0, 0.02) if nearest < 4.0 else None

sonar = rover.mount("sonar", Sonar(), hz=20, at=Transform3.from_translation(0.2, 0.0, 0.2))
report = simulation.run(seconds=1.0)
distances = [echo.value[0] for echo in report.readings_of(sonar)]
```

## From Python: how a sensor written in Python is bound

This is the fourth pattern from [chunk 2](02-simulator-world-and-robots.md) again. One thing is new. Python may keep the scene it is given, so the scene must hold copies, and copying a whole world on every reading would be slow. A `World` therefore shares its solids with its copies until one of them changes. That also lets many simulations share one world.

```rust
struct PythonSensor(Py<PyAny>);

impl sim::Sensor for PythonSensor {
    type Output = tj::Reading;     // whatever Python gives
    type State = Option<Py<Rng>>;  // its own generator, handed to Python each time

    fn sense(
        &self,
        rng: &mut Self::State,
        scene: &sim::Scene<'_>,
        _: &mut tj::Rng,
        _: Option<&mut tj::Rng>,
    ) -> sim::Result<Option<tj::Reading>> {
        let scene = Scene { world: scene.world.clone(), pose: Transform3(scene.pose()), /* time */ };
        Python::attach(|py| {
            let given = self.0.bind(py).call_method1("sense", (scene, &*rng))?;
            if given.is_none() { Ok(None) } else { from_python(&given).map(Some) }
        })
        .map_err(|error: PyErr| sim::Error::Outside(Box::new(error)))
    }
}
```

## Questions the code raised

All ten were proposals. They were agreed on 22 December 2026 and are in the design.

| \# | Question | In the sketch | The other way |
| --- | --- | --- | --- |
| N1 | Where does a sensor keep what it remembers? | In a `State` type beside its settings. Settings are then plain data that a scenario file can hold. Filters, trackers and controllers could follow the same rule | In the same struct, which is shorter to write but mixes settings with running values |
| N2 | What does one IMU reading mean? | The average since the last reading, as in a real IMU | The value at one instant. In a test where a robot hit a wall at 1 m/s, a 200 Hz IMU read that way left the estimate still moving at 1 m/s |
| N3 | How does the odometry error grow? | With the square root of the distance, the same at any rate. The noise is on forward, sideways and turn, so reversing and driving sideways work | As the design says now: in proportion to each small move, split into turn, move, turn. Read 50 times as often, the same robot would drift about 7 times less |
| N4 | What if a rate does not fit the step? | It moves to the nearest that fits, and is refused if that is more than 5% away. On a 2 ms step, 200 Hz is refused and the error names 166.7 and 250 Hz | Always round, as the design says now. An IMU set to 200 Hz would quietly run at 166.7 |
| N5 | Where do faults live? | Delay, jitter and loss beside any sensor. Drift, slip and sweep in the sensor they belong to. One switch for all | One faults block for every sensor, where most entries mean nothing for most sensors |
| N6 | Can a late reading overtake an earlier one? | Not from the same sensor, as on a cable | Yes, as on a wireless link. Every filter then has to cope with readings out of order |
| N7 | What does a beam read when something is too near to measure? | Minus infinity. Infinity means nothing was hit, and NaN means the reading was lost. ROS uses the same three | Infinity for both, and a map would then clear the space where the obstacle stands |
| N8 | Where does an odometry pose start? | At zero, in a frame of its own that starts where the robot started | In the world frame, which is simpler to plot but tells the robot its true starting place |
| N9 | Which way does a camera look? | Along x, like every other sensor | Along z with y down, as in OpenCV and ROS. Familiar to camera users, and a second convention to remember |
| N10 | What can the detector see? | Only targets with nothing solid in between, in random order | Through walls, which keeps the chance of detection constant, as the trackers' theory assumes. An open world gives that anyway |

## What was checked

The crate compiles, and its 30 tests pass, 17 of them for the sensors. Each noise setting was compared with the spread of the readings it gives. The Python example runs, and an exception raised in a Python sensor comes back as itself. The joint and foot sensors were tried on a stand-in robot, because the real one comes in [chunk 14](14-contact-and-actuators.md).

**Odometry at two rates.** Three hundred odometers read at 500 Hz and three hundred at 10 Hz on one drive of 9.75 m. Their errors spread by 6.3 cm and 6.4 cm, and the setting asks for 6.2 cm.

**A bent scan.** On a robot turning at 1 rad/s, a sweep of 0.1 s moved points by up to 33 cm. Using the sweep time in the scan puts them back on the walls.

**The same run on three platforms.** Eight sensors with every fault switched on, over 5,000 steps, gave the same readings to the last bit on x86-64, aarch64 and `wasm32`, in both number types. The aarch64 build ran in an emulator, not on real hardware.

**Speed.** In a hall with 60 crates, a 2D scan of 360 beams takes 56 µs, a 3D scan of 5,760 beams 0.9 ms and an 80 by 60 depth image 1.2 ms. The others take under 3 µs. The sonar in Python takes about 4 µs.

**Changed in earlier chunks while writing this.** In `core`: `Reading`, one `GRAVITY` constant, `Rng::happens`, `poisson` and `shuffle`, the sweep time in `LaserScan` and the age of each point in `PointCloud`. In `sim`: `run` now gives back a report of everything that happened, so `StepReport` became `Report`, and copies of a world share their solids. The pages for chunks 1 and 2 show these. `BodyState::acceleration` is no longer read by any sensor, and stays for plots.

**Added on 23 December.** `ImuNoise` moved to `core`. The simulator still offers it under its old name, so nothing written against this page changes, and the readings are the same to the last bit.

**Changed on 23 December.** A sensor mounted exactly at ground height was blind to everything above it, because its rays met the ground where they began. It now sees what is there. Sensors mounted higher read the same as before, to the last bit. In Python, `Detector` gives its `clutter`.

**Added on 25 December.** Seen from above, bumps in the ground that are lower than the band a 2D planner looks at are not in the way any more. Before, uneven ground could count as an obstacle even where it was only a few centimetres high.
