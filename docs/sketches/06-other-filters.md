# Sketch 6: Other filters

_One of the [API sketches](README.md): indicative code for the planned API, not the crates themselves._

This is the second half of `thunderjaw-filters`: a Kalman filter for a robot that turns in space, a particle filter for beliefs that no single best guess can hold, and three small filters that smooth a signal or find which way is up.

| Part | Lands in |
| --- | --- |
| `ErrorStateEkf`, `Navigation` and its models | 0.3.0 |
| `ParticleFilter` | 0.3.0 |
| `LowPass`, `Complementary`, `ComplementaryAttitude` | 0.3.0 |
| Particles for a state sized at run time, and all of it from Python | 0.6.0 |

## In use

This follows a body through space. The IMU says how it moves, a hundred times a second. The GPS pulls its place back, and the compass its heading.

```rust
let filter = ErrorStateEkf;
let model = Inertial::default();
// The heading is about 0.1 rad, give or take 0.2. The rest of the rotation comes from gravity.
let mut belief = model.at_rest(&still, &first, 0.1, 0.2);

for (i, sample) in imu.iter().enumerate() {
    filter.predict(&mut belief, &model, sample, Duration::from_millis(10))?;
    if let Some(fix) = gps(i) {
        let (sensor, place) = Antenna::of(&fix, mast);
        filter.update(&mut belief, &sensor, &place)?;
    }
    if let Some(heading) = compass(i) {
        filter.update(&mut belief, &Heading { deviation: 0.05 }, &[heading].into())?;
    }
}
let (pose, velocity) = (belief.state.pose, belief.state.velocity);
```

## The error-state filter (`error_state.rs`)

[Chunk 5](05-kalman-filters.md)'s filters keep the state as a plain list of numbers. A rotation in space does not fit in one: three numbers always leave a seam somewhere, and four are one too many. So this filter keeps the state whole and holds a belief about the small error that is left. All it asks of a state is how to add a small change and how to tell two states apart.

```rust
/// N numbers are enough to say how one such state differs from another nearby.
pub trait State<const N: usize, T: Float = f64>: Clone {
    /// This state after a small change.
    fn plus(&self, change: &Vector<T, N>) -> Self;
    /// The change that takes `from` to this state, so `from.plus(&to.minus(&from))` is `to`.
    fn minus(&self, from: &Self) -> Vector<T, N>;
}

/// The state itself, and how far off it may be.
pub struct Belief<S, const N: usize, T: Float = f64> {
    pub state: S,
    pub covariance: Matrix<T, N, N>, // of the change that would take `state` to the truth
}

/// As in chunk 5, for a state of type S. MeasurementModel changes in the same way.
pub trait MotionModel<S: State<N, T>, const N: usize, T: Float = f64> {
    type Control;
    fn predict(&self, state: &S, control: &Self::Control, dt: Duration) -> S;
    fn process_noise(&self, state: &S, control: &Self::Control, dt: Duration) -> Matrix<T, N, N>;

    /// How a small error in the state comes out as an error in the prediction. Found by small
    /// steps unless a model writes it out.
    fn jacobian(&self, state: &S, control: &Self::Control, dt: Duration) -> Matrix<T, N, N> {
        let next = self.predict(state, control, dt);
        slope(state, |x| self.predict(x, control, dt).minus(&next))
    }
}

pub struct ErrorStateEkf; // no settings

impl ErrorStateEkf {
    pub fn update<S: State<N, T>, const N: usize, const M: usize, T: Float, Z: MeasurementModel<S, N, M, T>>(
        &self,
        belief: &mut Belief<S, N, T>,
        sensor: &Z,
        reading: &Vector<T, M>,
    ) -> Result<Innovation<M, T>> {
        let mut difference = reading - sensor.predict(&belief.state);
        sensor.angles().wrap(difference.as_mut_slice());
        let h = sensor.jacobian(&belief.state);
        let correction = equations::correct(&belief.covariance, &h, &sensor.noise(), &difference)?;
        // The error found goes into the state, and what is left is again an error around zero.
        *belief = Belief { state: belief.state.plus(&correction.change), covariance: correction.covariance };
        Ok(Innovation::from_parts(difference, correction.compared))
    }
    // predict and expect mirror those of Ekf
}
```

`equations::correct` is the same private function that [chunk 5](05-kalman-filters.md)'s filters call. The traits live in a module of their own, `error_state`, because their names are the same as those for flat states.

**This is the general form.** Given `plus` and `minus` for x, y and heading, it gives what `Ekf` gives, to eleven digits over 5,000 steps. That bears on F1 below.

## Following a body through space (`models/inertial.rs`)

The ready-made state for this filter holds where a body is, how it moves, and what its IMU is off by. The two offsets are estimated along with the rest, which answers K10 of [chunk 5](05-kalman-filters.md).

```rust
pub struct Navigation<T: Float = f64> {
    pub pose: Transform3<T>, // world to IMU
    pub velocity: Vector3<T>,
    pub gyro_bias: Vector3<T>,
    pub accelerometer_bias: Vector3<T>,
}

impl<T: Float> State<15, T> for Navigation<T> {
    /// Three numbers for each field in turn.
    fn plus(&self, change: &Vector<T, 15>) -> Self {
        let part = |at: usize| change.fixed_rows::<3>(at).into_owned();
        let turn = Rotation::from_scaled_axis(part(TURN));
        let rotation = Rotation::new_normalize((turn * self.pose.rotation).into_inner());
        Self {
            pose: Transform3::new(rotation, self.pose.translation + part(PLACE)),
            velocity: turn * self.velocity + part(VELOCITY), // turns along with the body
            gyro_bias: self.gyro_bias + part(GYRO),
            accelerometer_bias: self.accelerometer_bias + part(ACCELEROMETER),
        }
    }
    fn minus(&self, from: &Self) -> Vector<T, 15> { /* the same, backwards */ }
}

/// A body that moves as its IMU says.
pub struct Inertial<T: Float = f64> {
    pub gyro: ImuNoise<T>,
    pub accelerometer: ImuNoise<T>,
}

impl<T: Float> Inertial<T> {
    /// A belief to start from, for a body that stands still. Gravity shows which way is up, and
    /// the heading has to come from somewhere else.
    pub fn at_rest(
        &self,
        reading: &ImuSample<T>,
        place: &PositionFix<T>,
        heading: T,
        deviation: T,
    ) -> Belief<Navigation<T>, 15, T> { /* ... */ }
}

impl<T: Float> MotionModel<Navigation<T>, 15, T> for Inertial<T> {
    type Control = ImuSample<T>;

    fn predict(&self, state: &Navigation<T>, reading: &ImuSample<T>, dt: Duration) -> Navigation<T> {
        let dt = dt.as_secs::<T>();
        let turn = (reading.angular_velocity - state.gyro_bias) * dt;
        // The reading is the average over the step, so the push goes with the rotation halfway.
        let halfway = state.pose.rotation * Rotation::from_scaled_axis(turn * T::lit(0.5));
        let felt = halfway * (reading.acceleration - state.accelerometer_bias) * dt;
        let gained = felt - Vector3::z() * (T::lit(GRAVITY) * dt);
        let place = state.pose.translation + (state.velocity + gained * T::lit(0.5)) * dt;
        /* the rotation turned by `turn`, the velocity with `gained` added, the same biases */
    }
    // jacobian and process_noise are written out, about 20 lines each
}

/// A GPS antenna that need not sit where the IMU does.
pub struct Antenna<T: Float = f64> { pub arm: Vector3<T>, pub covariance: Matrix<T, 3, 3> }
/// The velocity in the body's own axes, as wheels give it. They also say that the robot does not
/// slide sideways or take off.
pub struct BodyVelocity<T: Float = f64> { pub covariance: Matrix<T, 3, 3> }
/// The heading, from a compass or a map.
pub struct Heading<T: Float = f64> { pub deviation: T }
```

`ImuNoise` moved from `sim` to `core`, so the simulator makes its readings from the same three numbers the filter weighs them by.

### How an error is measured decides how honest the filter is

The design first followed Solà (2017), where the error in the heading and the error in the velocity are measured apart. For a robot on wheels they belong together. It knows its speed over the ground, so if its heading is wrong, the direction of its velocity is wrong by the same angle. A filter that measures them apart slowly talks itself into a heading it was never told. In the sketch a turn takes the velocity along, after Barrau and Bonnabel (2017).

For this we simulated 40 drives and 40 flights of a minute each. The heading was unsure by 0.3 rad at the start, and errors were taken after 12 seconds. Surprise counts nine numbers here, so an honest filter scores 9.

| Robot and sensors | Place | Rotation | Surprise | Surprise, Solà's form |
| --- | --- | --- | --- | --- |
| Rover with IMU, GPS and wheels | 0.24 m | 3.0° | 8.6 | 87.8 |
| Rover with IMU and GPS | 0.65 m | 9.9° | 16.0 | 13.1 |
| Quadrotor with IMU, GPS and compass | 0.63 m | 0.5° | 10.0 | 8.6 |
| Quadrotor with IMU and GPS | 0.69 m | 2.7° | 17.2 | 15.9 |

On the rover with wheels, Solà's form was also less accurate: 0.54 m and 9.8°. Elsewhere the two are about equal.

**What it does not cure.** Without wheels or a compass, only the robot's own turns and pushes show which way it faces, and both forms come out too sure of it. When the heading starts out unsure by a whole radian, both fail badly. A robot should start with a rough heading, or carry a compass.

## The particle filter (`particle.rs`)

It keeps many guesses at the state, each with a weight. A reading makes the likely ones heavier, and now and then the heavy ones are copied and the light ones dropped. It needs no slope, and it can hold two answers at once.

```rust
pub struct ParticleFilter<T: Float = f64> {
    pub count: usize, // 1000
    pub seed: u64,
    /// When less than this share of the particles still carry weight, the heavy ones are copied
    /// and the light ones dropped.
    pub resample_below: T, // 0.5
    pub resampling: Resampling,
}

pub enum Resampling {
    Systematic,  // one draw, and even steps from there: the default
    Stratified,  // one draw in each of the even parts
    Multinomial, // every copy drawn on its own
}

/// The belief. S is a vector here, and `weigh` works for a state of any type.
pub struct Particles<S, T: Float = f64> {
    pub states: Vec<S>,
    pub weights: Vec<T>, // they add up to 1
    angles: Angles,
    rng: Rng,
}

impl<S: Clone, T: Float> Particles<S, T> {
    /// All equally likely, such as spread over a whole map when nothing is known.
    pub fn new(states: Vec<S>, angles: Angles, seed: u64) -> Result<Self> { /* ... */ }
    /// How many equally heavy particles would be worth as much as these.
    pub fn effective(&self) -> T { /* 1 / the sum of the squared weights */ }
    pub fn best(&self) -> &S { /* the heaviest */ }
    /// Weighs every state by how likely it makes a reading, given as a logarithm. For a sensor
    /// that no measurement model fits, such as a whole scan held against a map.
    pub fn weigh(&mut self, log_likelihood: impl FnMut(&S) -> T) -> Result<T> { /* ... */ }
    pub fn resample(&mut self, how: Resampling) { /* ... */ }
}

impl<const N: usize, T: Float> Filter<N, T> for ParticleFilter<T> {
    type Belief = Particles<Vector<T, N>, T>;

    /// Resamples first when it is due, because the noise that follows tells the copies apart.
    fn predict<P: MotionModel<N, T>>(
        &self,
        belief: &mut Self::Belief,
        model: &P,
        control: &P::Control,
        dt: Duration,
    ) -> Result<()> {
        let mut next = belief.clone();
        self.refresh(&mut next);
        for state in &mut next.states {
            let covariance = model.process_noise(state, control, dt);
            let mean = model.predict(state, control, dt);
            *state = Gaussian { mean, covariance }.sample(&mut next.rng)?;
            model.angles().wrap(state.as_mut_slice());
        }
        *belief = next;
        Ok(())
    }
    // update calls weigh with the sensor's Gaussian, and expect takes the spread of the readings
}
```

It takes [chunk 5](05-kalman-filters.md)'s models as they are, so it goes where an `Ekf` goes. For that, the `Filter` trait gained two methods that every filter answers:

```rust
/// A belief to begin with. The motion model's `angles` tells which numbers are angles.
fn start(&self, guess: &Gaussian<N, T>, angles: Angles) -> Result<Self::Belief>;
/// The belief as one best guess and how sure it is, whatever the filter keeps inside.
fn summary(&self, belief: &Self::Belief) -> Gaussian<N, T>;
```

With landmarks to look at, 1,000 particles found [chunk 5](05-kalman-filters.md)'s rover as well as `Ekf` did, 2.4 cm against 2.3 cm.

**Two answers at once.** Distances to two landmarks on a line leave two possible places, one on each side of it. The particles kept 45% of their weight on one side and 55% on the other until a third landmark settled it. `Ekf` and `Ukf` both picked a side at the start. It was the wrong one, and the third landmark could not bring them back.

### How many particles it takes

[Chunk 5](05-kalman-filters.md) left a case that fooled both Kalman filters: a rover dropped near two landmarks, with its heading unsure by 0.6 rad. An honest filter leaves the truth outside its 95% bound in 5% of the tries.

| Filter | Place | Outside its 95% bound |
| --- | --- | --- |
| `Ekf` | 0.161 m | 27% |
| `Ukf` | 0.155 m | 23% |
| 1,000 particles | 0.215 m | 79% |
| 10,000 particles | 0.139 m | 28% |
| 50,000 particles | 0.125 m | 10% |

So particles do cure it, but at a price. These sensors are sharp, to 10 cm and 1.7°, and only one particle in thousands starts out near enough to survive them. `effective` shows it: of 1,000 particles, one was left. When it falls below a few dozen, the spread in `summary` means little. The usual remedies are more particles, or treating a sharp sensor as rougher than it is. Localisation on a map ([chunk 18](18-slam.md)) will need the second.

## Low-pass and complementary filters (`signal.rs`)

Both keep part of the old value and take the rest from the new reading. How much is kept follows from the time since the last reading, so the same settings do the same at any rate, and a late reading does no harm. What a filter remembers is a value beside it that starts as `None`.

```rust
/// How much of the old value is left after a step, when it fades by 1/e in `time` seconds.
fn left<T: Float>(dt: Duration, time: T) -> Result<T> { /* exp(-dt / time) */ }

/// Lets slow changes through and damps quick ones. First order.
pub struct LowPass<T: Float = f64> {
    pub cutoff: T, // Hz. A wave this quick comes out 0.7 times as tall
}

impl<T: Float> LowPass<T> {
    /// Works on a number or a vector. The first reading goes through as it is.
    pub fn step<V: Signal<T>>(&self, smooth: &mut Option<V>, reading: V, dt: Duration) -> Result<V> {
        let left = left(dt, T::one() / (T::two_pi() * self.cutoff))?;
        let next = smooth.map_or(reading, |old| reading + (old - reading) * left);
        *smooth = Some(next);
        Ok(next)
    }
}

/// Blends a rate that is good for a moment but drifts with a reading that is rough but never
/// drifts.
pub struct Complementary<T: Float = f64> {
    /// Below this many seconds the rate decides, and above it the reading.
    pub crossover: T,
}

impl<T: Float> Complementary<T> {
    pub fn step<V: Signal<T>>(&self, value: &mut Option<V>, rate: V, reading: V, dt: Duration) -> Result<V> {
        /* as above, with the old value moved on by `rate` first */
    }
    /// The same for an angle, which takes the short way round.
    pub fn step_angle(&self, value: &mut Option<T>, rate: T, reading: T, dt: Duration) -> Result<T> { /* ... */ }
}
```

With a gyroscope that is 0.02 rad/s off and a compass that strays by up to 0.94 rad, the blended heading stayed within 0.12 rad for ten minutes. The gyroscope alone had drifted all the way round.

## Which way is up (`attitude.rs`)

This is the complementary filter for a rotation in space, after Mahony, Hamel and Pflimlin (2008). The gyroscope follows quick turns, and gravity, as the accelerometer feels it, keeps the answer from drifting. It also finds the gyroscope's offset. One step takes 0.07 µs and needs no covariance, so it suits a microcontroller.

```rust
pub struct ComplementaryAttitude<T: Float = f64> {
    /// How long gravity takes to put a wrong tilt right, in seconds. The paper's two gains are
    /// 2/settle and 1/settle².
    pub settle: T, // 5.0
    /// The accelerometer is left out while it reads this much more or less than gravity, in m/s².
    pub tolerance: T, // 1.0
}

/// What it remembers: the answer so far, and the offset it has found.
pub struct Attitude<T: Float = f64> {
    pub rotation: Rotation<T>, // world to body
    pub gyro_bias: Vector3<T>, // rad/s
}

impl<T: Float> ComplementaryAttitude<T> {
    /// Without a heading, the heading drifts with the gyroscope's offset.
    pub fn step(
        &self,
        attitude: &mut Attitude<T>,
        reading: &ImuSample<T>,
        heading: Option<T>,
        dt: Duration,
    ) -> Result<()> {
        // How the answer should turn, in the body's axes.
        let up = attitude.rotation.inverse() * Vector3::z();
        let mut error = Vector3::zeros();
        if (strength - T::lit(GRAVITY)).abs() < self.tolerance {
            error += (felt / strength).cross(&up);
        }
        if let Some(heading) = heading {
            error += up * wrap_angle(heading - yaw);
        }
        let pull = T::one() / self.settle;
        let gyro_bias = attitude.gyro_bias - error * (pull * pull * dt);
        let turn = (reading.angular_velocity - gyro_bias + error * (pull + pull)) * dt;
        /* turn the rotation by that much, and keep the offset */
    }
}

/// Which way a body faces while it stands still, from its accelerometer and a heading.
pub fn level<T: Float>(acceleration: &Vector3<T>, heading: T) -> Rotation<T> { /* ... */ }
```

### Where it works, and where it does not

The design first gave this filter the quadrotor's attitude. The simulator says otherwise. In flight a quadrotor's only push is its own thrust, which always points straight up through its own body. Its accelerometer therefore says "level" however far it leans, and the filter believes it. The tolerance does not help, because the thrust stays close to the weight.

| Typical error in tilt, at the default setting | Error |
| --- | --- |
| Quadrotor, hovering | 0.5° |
| Rover, driving and turning | 1.2° |
| Quadrotor, flying about at up to 4 m/s | 5.2° |
| The same kind of flight with `ErrorStateEkf`, GPS and a compass | 0.2° |

Those flights leaned by 19° on average. A longer `settle` of 10 s brings 5.2° down to 3.5°, and then the hover takes longer to settle. So the attitude filter is for robots that stand still, hover or drive gently, and a quadrotor in flight needs the error-state filter, which knows from the GPS how it really moves.

## From Python, using it

Both examples run as they stand, one after the other. The first follows a quadrotor in [chunk 3](03-simulator-sensors.md)'s simulator.

```python
import numpy as np

from thunderjaw import sim
from thunderjaw.core import ImuSample, Transform3, VelocityCommand
from thunderjaw.filters import (
    Antenna, DeadReckoning, ErrorStateEkf, Heading, Inertial, LowPass, ParticleFilter, Particles,
)

simulation = sim.Simulation(sim.World(), step=0.002, seed=7)
quad = simulation.add_robot("quad", sim.Quadrotor(), start=Transform3.from_translation(0, 0, 20))
imu = quad.mount("imu", sim.Imu(), hz=100)
mast = (0.0, 0.0, 0.2)
gps = quad.mount("gps", sim.Gps(), hz=5, at=Transform3.from_translation(*mast))

# Two seconds of hovering show which way is up.
report = simulation.run(seconds=2.0)
still = np.mean([sample.value.acceleration for sample in report.readings_of(imu)], axis=0)
first = [fix.value for fix in report.readings_of(gps)][-1]
model, filter = Inertial(), ErrorStateEkf()
belief = model.at_rest(ImuSample((0, 0, 0), still), first, heading=0.1, deviation=0.1)

quad.drive(VelocityCommand(forward=3.0, turn=0.5))
calm, smooth = LowPass(cutoff=2.0), None
rng = np.random.default_rng(1)
yaw = lambda pose: np.arctan2(pose.matrix[1, 0], pose.matrix[0, 0])
while simulation.time < 30.0:
    report = simulation.run(seconds=0.01)
    for sample in report.readings_of(imu):
        belief = filter.predict(belief, model, dt=0.01, control=sample.value)
        smooth = calm.step(smooth, sample.value.acceleration, dt=0.01)  # for a plot
    for fix in report.readings_of(gps):
        belief, _ = filter.update(belief, *Antenna.of(fix.value, arm=mast))
        compass = yaw(quad.pose) + rng.normal(0, 0.05)
        belief, _ = filter.update(belief, Heading(deviation=0.05), [compass])

belief.state.pose, belief.state.velocity, belief.state.gyro_bias
belief.deviations  # fifteen: place, rotation, velocity, and the two offsets
```

The second is a rover that knows its room and roughly which way it faces, but not where it is. It has a sensor no ready-made model fits, so NumPy weighs all the particles at once:

```python
width, depth = 10.0, 6.0
count = 5000
rng = np.random.default_rng(3)
truth = np.array([4.0, 1.5, 0.0])
filter = ParticleFilter(count, seed=1)
anywhere = rng.uniform([0, 0, -0.5], [width, depth, 0.5], (count, 3))
crowd = Particles(anywhere, angles=DeadReckoning.angles)

def scan(states, beams=np.linspace(-np.pi, np.pi, 16, endpoint=False)):
    """How far each beam goes before it meets a wall, for all the states at once."""
    x, y, way = states[:, :1], states[:, 1:2], states[:, 2:] + beams
    to_side = np.where(np.cos(way) > 0, width - x, x) / np.abs(np.cos(way))
    to_end = np.where(np.sin(way) > 0, depth - y, y) / np.abs(np.sin(way))
    return np.minimum(to_side, to_end)

def drive(states, noise):
    ahead, turn = 0.1 + rng.normal(0, noise, len(states)), 0.05 + rng.normal(0, noise, len(states))
    x, y, heading = states.T
    return np.column_stack([x + ahead * np.cos(heading), y + ahead * np.sin(heading), heading + turn])

for step in range(40):
    crowd = filter.resample(crowd)
    crowd = crowd.moved(drive(crowd.states, noise=0.02))  # a motion of your own, all rows at once
    truth = drive(truth[None], noise=0.0)[0]
    seen = scan(truth[None]) + rng.normal(0, 0.05, 16)  # and a sensor that no model fits
    crowd, _ = crowd.weigh(-0.5 * np.sum(((seen - scan(crowd.states)) / 0.3) ** 2, axis=1))

found = filter.summary(crowd)  # within a centimetre or so of the truth
```

The sensor is 5 cm sharp and is weighed as if it were 30 cm, for the reason given above. Seen from the other end, this room looks just the same. Without the rough heading, the particles kept only one of the two answers in most runs, and luck decides which. A crowd does not hold two equal answers for ever.

| 1,000 particles from Python | Time |
| --- | --- |
| `predict` with a ready-made model | 0.3 ms |
| `update` with a ready-made model | 0.2 ms |
| `update` with a sensor model written in Python | 2 ms |
| `weigh` with NumPy, for a simple formula | 0.1 ms |

## From Python, the bindings

Everything here is a frozen value, as in [chunk 5](05-kalman-filters.md): a belief goes in and a new one comes out. Two things are new. `Particles` gives its states as one array with a row for each, and takes a moved array back. And `ErrorStateEkf` uses the fixed sizes inside, because Python only gets the ready-made `Navigation` state:

```rust
/// The sizes are known here, so the fixed form does the work and only the answer is loosened.
fn update<const M: usize>(
    belief: &NavigationBelief,
    sensor: &impl MeasurementModel<tf::Navigation, 15, M>,
    reading: &ArrayLike<'_>,
) -> PyResult<(NavigationBelief, Innovation)> {
    let reading = /* M numbers, or an error that says how many there were */;
    let mut next = belief.0;
    let told = tf::ErrorStateEkf.update(&mut next, sensor, &reading).map_err(raise)?;
    Ok((NavigationBelief(next), Innovation(dynamic::Innovation::from(told))))
}
```

## Questions the code raised

All eleven were proposals. They were agreed on 23 December 2026 and are in the design. F2 and F3 changed what it said before, and F1 settled what [chunk 5](05-kalman-filters.md) left open in K2.

| \# | Question | In the sketch | The other way |
| --- | --- | --- | --- |
| F1 | Should every filter take a state with its own `plus` and `minus`? | No. Only the error-state filter does. The others keep a plain list of numbers with its angles marked, so a model stays short, in Python too | Yes. One set of traits would do for all, and `Ekf` would be a special case, which the test above confirms. Every model would then need a state type of its own, about eight lines for x, y and heading, and so would models written in Python |
| F2 | How is an error in the heading measured? | A turn takes the velocity along. The filter stays honest on a robot with wheels | Apart from the velocity, as in Solà (2017), which the design named first. It is the form most books show. On the same drives it was ten times too sure, and twice as far off |
| F3 | Which filter gives a quadrotor its attitude? | The error-state filter. The attitude filter is for robots that stand still, hover or drive gently | The attitude filter, as the design said before. It was 5° off in ordinary flight, which a flight controller would feel |
| F4 | Can any filter go in another's place? | Yes. The `Filter` trait gains `start` and `summary`, so the same loop runs a Kalman filter or a thousand particles | Each filter starts and reports in its own way. The trait stays smaller, and the Estimation workspace needs a case for each |
| F5 | When does the particle filter copy its heavy particles? | At the start of `predict`, just before the noise that tells the copies apart | Right after a reading, as most books have it. The best guess after a reading then has the luck of the draw in it |
| F6 | What happens when too few particles are left? | Nothing by itself. `effective` tells, and the caller decides. Only when no particle fits at all is it an error | The filter adds particles by itself, up to a limit. That saves some care, and a step then takes a different time every time |
| F7 | How does a whole lidar scan get weighed? | `weigh` takes any function that says how likely a state makes the reading | Only through a measurement model. A scan of 360 beams held against a map does not fit one well |
| F8 | How are the low-pass and complementary filters set? | By a frequency and a time, so the rate of the readings does not matter | By a blend weight, as the design had it for the complementary one. It means something else at every rate |
| F9 | How is the attitude filter set? | By one time, `settle`, and a tolerance for the accelerometer | By the two gains of the paper. That is more freedom, and most pairs overshoot or creep |
| F10 | Where do an IMU's noise numbers live? | In `core`, so that the simulator and the filter share them | In `sim`, as in [chunk 3](03-simulator-sensors.md), with a second type in `filters` and the numbers typed in twice |
| F11 | Which states does the error-state filter take in Python? | Only `Navigation`. Models and states of your own need Rust | Any class with `plus` and `minus`. Every prediction would call Python about thirty times to find the slope |

## What was checked

The crate compiles with and without the standard library, also for a Cortex-M4F microcontroller, where the particle filter is left out because it needs memory to grow into. The 21 new tests pass, and so do the tests and Python examples of the earlier chunks.

**Against known answers.** A minute of readings from a perfect IMU adds up to the true drive within 2 mm and the true flight within 5 mm. The written slopes agree with small steps, and the noise at 10 Hz matches that at 1 kHz within 2%. On a problem a Kalman filter solves exactly, 100,000 particles agree with it within 1%. All three ways of resampling give each particle its fair share. A wave at the cutoff frequency comes out 0.71 times as tall at 200, 1,000 and 5,000 Hz.

**The error's definition.** Four forms were tried on the same drives and flights. One where a turn takes the place along as well was slightly better near the origin, and broke down 10 km away from it. A correction of the covariance after each reading, which some books add, made little difference and is left out.

**The same result everywhere.** A run with all the new filters gave identical numbers on x86-64, on 64-bit ARM and in WebAssembly, in both number types. The ARM run was emulated. The runs of the earlier chunks still give the numbers they gave before.

**Speed.** The error-state filter takes 1.1 µs to predict and 2.4 µs to take in a position. A thousand particles take 0.31 ms to predict and 0.11 ms to update.

**Not checked.** Real sensor data, the time on the microcontroller itself, and an IMU that sits away from the wheels. `BodyVelocity` takes both to be in one place.

**Changed in earlier chunks while writing this.** In `core`: `ImuNoise` moved in from `sim`, and `Gaussian::sample` now takes a covariance that is zero in some direction, as the noise of wheels is. In [chunk 5](05-kalman-filters.md): the `Filter` trait has `start` and `summary`. The pages for chunks 1, 3 and 5 say so.
