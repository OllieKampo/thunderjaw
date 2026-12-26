# Sketch 5: Kalman filters

_One of the [API sketches](README.md): indicative code for the planned API, not the crates themselves._

A filter keeps a belief about something it cannot see directly, such as where a robot is, and sharpens it with every reading. This page covers the first half of the crate `thunderjaw-filters`: the Kalman filter, its two relatives for models that bend, the models they need, and the same filters for a state whose size is only known when the program runs. The other filters are [chunk 6](06-other-filters.md).

| Part | Lands in |
| --- | --- |
| Model traits, ready-made models, `KalmanFilter`, `Ekf` and `Ukf` | 0.3.0 |
| The same for a state sized at run time | 0.6.0 |
| All of it from Python | 0.6.0, step 2 of the Python track |

## In use

This finds a robot from its wheels and GPS. The wheels say how it moved, and each fix pulls the belief back into place.

```rust
let filter = Ekf;
let model = DeadReckoning::default();
let mut belief = Gaussian { mean: Vector::zeros(), covariance: Matrix::from_diagonal(&[1.0, 1.0, 0.1].into()) };

for (i, turned) in wheels.iter().enumerate() {
    filter.predict(&mut belief, &model, turned, Duration::from_millis(20))?;
    if let Some(fix) = gps(i) {
        let (sensor, place) = Position::<2>::of(&fix);
        filter.update(&mut belief, &sensor, &place)?;
    }
}
let [x, y, heading] = belief.mean.into();
```

## The filter trait (`filter.rs`)

A filter holds its settings and nothing else, as [chunk 3](03-simulator-sensors.md)'s sensors do. The belief is a value beside it, and for these three filters it is the `Gaussian` from `core`.

```rust
pub trait Filter<const N: usize, T: Float = f64> {
    type Belief: Clone;

    /// Moves the belief forward by one step, and makes it less sure.
    fn predict<P: MotionModel<N, T>>(
        &self, belief: &mut Self::Belief, model: &P, control: &P::Control, dt: Duration,
    ) -> Result<()>;

    /// What a sensor should read now, and how far off a reading could reasonably be.
    fn expect<const M: usize, S: MeasurementModel<N, M, T>>(
        &self, belief: &Self::Belief, sensor: &S,
    ) -> Result<Gaussian<M, T>>;

    /// Takes a reading in, and says how it compared.
    fn update<const M: usize, S: MeasurementModel<N, M, T>>(
        &self, belief: &mut Self::Belief, sensor: &S, reading: &Vector<T, M>,
    ) -> Result<Innovation<M, T>>;
}

/// How a reading compared with what was expected of it.
pub struct Innovation<const M: usize, T: Float = f64> {
    pub difference: Vector<T, M>,
    pub covariance: Matrix<T, M, M>,
    /// How surprising it was, in squared deviations. About M on average if the filter is honest.
    pub distance_squared: T,
    pub log_likelihood: T,
}

impl<const M: usize, T: Float> Innovation<M, T> {
    /// Without taking the reading in, which is how a tracker tries every pair.
    pub fn new(expected: &Gaussian<M, T>, reading: &Vector<T, M>, angles: Angles) -> Result<Self> { /* ... */ }
}
```

`expect` followed by `Innovation::new` looks at a reading without using it. Tracking pairs detections with tracks that way ([chunk 7](07-tracking.md)), and the pose filter turns away a wild fix ([chunk 12](12-navigation.md)). The filters themselves never throw a reading out.

Every call can fail: on a NaN, on a step back in time, or on a covariance that is no longer one. The belief is then left as it was.

## Models (`model.rs`)

A filter needs to know two things: how the state changes with time, and what a sensor should read in a given state. Each is a trait, and a model is a few settings that implement it.

```rust
/// How a state of N numbers changes with time.
pub trait MotionModel<const N: usize, T: Float = f64> {
    /// What drives it: an order, a reading of the wheels, or `()` if nothing does.
    type Control;
    /// Whether `predict` only ever scales the state's numbers and adds them up. `KalmanFilter`
    /// takes nothing else.
    const LINEAR: bool = false;

    fn predict(&self, state: &Vector<T, N>, control: &Self::Control, dt: Duration) -> Vector<T, N>;

    /// How far the truth may stray from `predict` over this step, as a covariance.
    fn process_noise(&self, state: &Vector<T, N>, control: &Self::Control, dt: Duration) -> Matrix<T, N, N>;

    fn angles(&self) -> Angles { Angles::NONE }

    /// How the prediction answers to each number of the state. Found by trying a small step each
    /// way unless a model writes it out, which is faster and exact.
    fn jacobian(&self, state: &Vector<T, N>, control: &Self::Control, dt: Duration) -> Matrix<T, N, N> { /* ... */ }
}

/// What a sensor should read in a given state, as M numbers.
pub trait MeasurementModel<const N: usize, const M: usize, T: Float = f64> {
    const LINEAR: bool = false;
    fn predict(&self, state: &Vector<T, N>) -> Vector<T, M>;
    fn noise(&self) -> Matrix<T, M, M>;
    /// Which numbers of the reading are angles, not of the state.
    fn angles(&self) -> Angles { Angles::NONE }
    fn jacobian(&self, state: &Vector<T, N>) -> Matrix<T, M, N> { /* ... */ }
}
```

`Angles` lists which numbers are angles, for example `Angles::at(&[2])` for the heading in x, y, heading. The filters then take every difference the short way round, so 179° and -179° are two degrees apart.

## The Kalman filter and the extended one (`kalman.rs`, `ekf.rs`)

The extended filter sends the state through the model itself, and the covariance through the model's slope at that state. On a linear model the slope is the model, so the Kalman filter is the same sums with one extra promise: it refuses a model that bends.

```rust
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Ekf; // no settings

impl<const N: usize, T: Float> Filter<N, T> for Ekf {
    type Belief = Gaussian<N, T>;

    fn predict<P: MotionModel<N, T>>(&self, belief: &mut Gaussian<N, T>, model: &P, control: &P::Control, dt: Duration) -> Result<()> {
        if dt < Duration::ZERO {
            return Err(Error::Backwards);
        }
        let mut mean = model.predict(&belief.mean, control, dt);
        equations::finite(mean.as_slice())?;
        model.angles().wrap(mean.as_mut_slice());
        let f = model.jacobian(&belief.mean, control, dt);
        let noise = model.process_noise(&belief.mean, control, dt);
        *belief = Gaussian { mean, covariance: equations::propagate(&belief.covariance, &f, noise) };
        Ok(())
    }
    // expect and update have the same shape.
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct KalmanFilter;

impl<const N: usize, T: Float> Filter<N, T> for KalmanFilter {
    type Belief = Gaussian<N, T>;

    fn predict<P: MotionModel<N, T>>(&self, belief: &mut Gaussian<N, T>, model: &P, control: &P::Control, dt: Duration) -> Result<()> {
        const { assert!(P::LINEAR, "a Kalman filter needs a linear motion model: use Ekf or Ukf") }
        Ekf.predict(belief, model, control, dt)
    }
    // ...
}
```

Handing it a robot that turns stops the build:

```text
error[E0080]: evaluation panicked: a Kalman filter needs a linear motion model: use Ekf or Ukf
```

### The shared sums (`equations.rs`)

The update is written once, for every filter and for both kinds of size. It is private, so nalgebra's long bounds stay out of the public signatures. It uses Joseph's form, which costs a few more multiplications and keeps the covariance symmetric and positive when numbers are rounded.

```rust
pub fn correct<T: Float, D: Dim, M: Dim>(
    covariance: &OMatrix<T, D, D>, h: &OMatrix<T, M, D>, noise: &OMatrix<T, M, M>, difference: &OVector<T, M>,
) -> Result<Correction<T, D, M>>
where
    DefaultAllocator: Room<D, M>,
{
    let shared = h * covariance; // HP
    let spread = symmetric(&shared * h.transpose() + noise);
    let root = spread.clone().cholesky().ok_or(Error::NotPositiveDefinite)?;
    let gain = root.solve(&shared).transpose(); // K = PHᵀS⁻¹, with no inverse taken
    let (rows, _) = covariance.shape_generic();
    let keep = OMatrix::<T, D, D>::identity_generic(rows, rows) - &gain * h;
    let covariance = &keep * covariance * keep.transpose() + &gain * noise * gain.transpose();
    let change = &gain * difference;
    let compared = compare(spread, difference)?;
    Ok(Correction { change, covariance: symmetric(covariance), compared })
}
```

## The unscented filter (`ukf.rs`)

It never asks for a slope. It sends the mean and two points for each number of the state through the model, and works out the new belief from where they land. That pays off when a model bends within the width of the belief. Here is a robot that drives 10 m with its heading unsure by half a radian:

|  | Ahead | To the side |
| --- | --- | --- |
| The exact answer | 8.82 ± 1.56 m | ± 4.44 m |
| `Ekf` | 10.00 ± 0.00 m | ± 5.00 m |
| `Ukf` | 8.80 ± 1.70 m | ± 4.59 m |

The papers set the points with three numbers, α, β and κ. The sketch has one, how far out the points stand, and works out the weights from it.

```rust
pub struct Ukf<T: Float = f64> {
    /// How far from the mean the points stand, in standard deviations. The papers set it with
    /// three numbers, and it is their `alpha`·√(N + `kappa`).
    pub reach: T,
}

impl<T: Float> Default for Ukf<T> {
    fn default() -> Self { Self { reach: T::lit(2.0).sqrt() } }
}

/// Where the points landed. The middle one, and how far from it the pairs did, one column each.
/// N pairs and one more need no list whose length is 2N + 1, which stable Rust cannot name.
pub(crate) struct Landed<T: Float, M: Dim, D: Dim> {
    middle: OVector<T, M>,
    ahead: OMatrix<T, M, D>,
    behind: OMatrix<T, M, D>,
}

impl<T: Float> Ukf<T> {
    /// Mean and covariance of where they landed. The mean is found as a shift from the middle
    /// point, which works for angles too and loses no digits far from the origin.
    pub(crate) fn gather<M: Dim, D: Dim>(&self, landed: &Landed<T, M, D>) -> (OVector<T, M>, OMatrix<T, M, M>) {
        let count = landed.ahead.ncols();
        let square = self.reach * self.reach;
        let weight = T::lit(0.5) / square; // of each point but the middle one
        // The weights add up to 1, and to 3 - reach² more in the covariance, which is what makes
        // the square of a Gaussian number come out with the right spread at any reach.
        let middle = T::lit(4.0) - square - T::lit(count as f64) / square;
        let shift = (landed.ahead.column_sum() + landed.behind.column_sum()) * weight;
        let (size, _) = shift.shape_generic();
        let mut covariance = OMatrix::<T, M, M>::zeros_generic(size, size);
        covariance.ger(middle, &shift, &shift, T::one()); // adds middle · shift · shiftᵀ
        for i in 0..count {
            for side in [&landed.ahead, &landed.behind] {
                let off = side.column(i) - &shift;
                covariance.ger(weight, &off, &off, T::one());
            }
        }
        (&landed.middle + shift, symmetric(covariance))
    }
}
```

The update draws the points again, fits the straight line that suits them best, and counts what is left over as extra noise of the sensor. With those two it calls the same `correct` as the other filters.

One number is enough because the other two mostly undo each other. With the common α = 1, β = 2 and κ = 0, the spread ahead in the table would be 2.35 m, and 2.76 m once two unrelated numbers join the state. With `reach` it stays the same.

## Ready-made models (`models/`)

These cover a robot on the ground and anything that drifts along at a steady speed. Each reading from [chunk 3](03-simulator-sensors.md) has a model that takes its noise from the reading itself, so nothing has to be typed in twice.

| Model | State | What drives it, or what it reads |
| --- | --- | --- |
| `ConstantVelocity<D>` | Position and velocity, in 1, 2 or 3 dimensions | Nothing. Linear, so it suits `KalmanFilter` |
| `Unicycle` | x, y, heading, forward speed, turn rate | Nothing. The sensors are all readings of the state |
| `DeadReckoning` | x, y, heading | An `Odometry` reading, with its covariance |
| `Position<D>` | Any that begins with a position | A `PositionFix`, as from GPS |
| `Landmark` | Any that begins with x, y, heading | A `RangeBearing` to a known place |
| `BodySpeed` | That of `Unicycle` | The speeds of an `Odometry` reading |
| `TurnRate` | That of `Unicycle` | The z axis of a gyroscope |

"Any that begins with" is checked by size when the program is compiled. What the numbers mean is up to the caller.

```rust
/// A robot in the plane that moves as its wheels say. The state is x, y and heading, and what
/// drives it is a reading of the wheels, which brings its own noise.
pub struct DeadReckoning<T: Float = f64> {
    /// Multiplies the covariance of the odometry: 1 takes it at its word, and more leaves room
    /// for slip and for wheels that are not quite the size on paper.
    pub doubt: T,
}

impl<T: Float> MotionModel<3, T> for DeadReckoning<T> {
    type Control = Odometry<T>;
    fn angles(&self) -> Angles { Angles::at(&[2]) }

    fn predict(&self, state: &Vector<T, 3>, wheels: &Odometry<T>, dt: Duration) -> Vector<T, 3> {
        let dt = dt.as_secs::<T>();
        let turned = wheels.twist.angular.z * dt;
        let moved = Arc::new(turned).moved(state[2], wheels.twist.linear.xy() * dt);
        [state[0] + moved.x, state[1] + moved.y, state[2] + turned].into()
    }
    // process_noise carries the wheels' covariance through the slope of that motion.
}

/// Reads how far away a landmark at a known place is, and in which direction.
pub struct Landmark<T: Float = f64> {
    pub place: Point2<T>,
    pub body_to_sensor: Transform2<T>,
    pub range_deviation: T,
    pub bearing_deviation: T,
}

impl<T: Float> Landmark<T> {
    /// The model of one reading, and its numbers.
    pub fn of(heard: &RangeBearing<T>, place: Point2<T>, body_to_sensor: Transform2<T>) -> (Self, Vector<T, 2>) { /* ... */ }
}

impl<const N: usize, T: Float> MeasurementModel<N, 2, T> for Landmark<T> {
    fn angles(&self) -> Angles { Angles::at(&[1]) }
    fn predict(&self, state: &Vector<T, N>) -> Vector<T, 2> {
        let (sight, _) = self.sight(state); // from the sensor to the landmark, in the world's axes
        [sight.norm(), sight.y.atan2(sight.x) - state[2] - self.body_to_sensor.angle].into()
    }
    // ...
}
```

The noise of `ConstantVelocity` is worked out for continuous time, so two steps of 10 ms give what one of 20 ms does. Changing a filter's rate then changes nothing else.

### How well they find the rover

[Chunk 3](03-simulator-sensors.md)'s simulated rover drove at random for a minute, 40 times, with the default noise of every sensor. The errors are taken after the first ten seconds. Surprise compares the error with how unsure the filter said it was. An honest filter scores 3 here, and one that is too sure scores more.

| Sensors, and how the wheels are used | Place | Heading | Surprise |
| --- | --- | --- | --- |
| Wheels alone | 0.684 m | 0.125 rad | 0.35 |
| Wheels drive the filter, GPS | 0.209 m | 0.075 rad | 2.68 |
| Wheels are a reading, GPS | 0.209 m | 0.075 rad | 2.45 |
| Wheels and gyro drive the filter, GPS | 0.263 m | 0.095 rad | 25.61 |
| Wheels and gyro are readings, GPS | 0.205 m | 0.076 rad | 3.40 |
| Wheels drive the filter, four landmarks | 0.074 m | 0.020 rad | 2.97 |
| Everything, as readings | 0.042 m | 0.011 rad | 2.63 |

These are the `Ekf`. The `Ukf` was tried on three of the rows and came within about 1% of it.

The gyro row stands out. A gyroscope is off by an amount that hardly changes, and this filter has nowhere to put that, so it takes a steady error for noise and becomes far too sure. Adding a sensor made it worse. [Chunk 6](06-other-filters.md)'s error-state filter has a place for that bias.

## States sized at run time (`dynamic.rs`)

Everything above fixes the size of the state when the program is compiled. That catches a wrong size early, needs no memory allocation and runs on a microcontroller. Python cannot name such a size, and neither can a program that reads its model from a file. For them, the module `dynamic` has the same traits over nalgebra's `DVector` and `DMatrix`.

```rust
pub mod dynamic {
    pub struct Gaussian<T: Float = f64> { pub mean: DVector<T>, pub covariance: DMatrix<T> }

    /// As `thunderjaw_filters::MotionModel`, and every answer can fail, because a model written in
    /// Python can.
    pub trait MotionModel<T: Float = f64> {
        type Control: ?Sized;
        fn predict(&self, state: &DVector<T>, control: &Self::Control, dt: Duration) -> Result<DVector<T>>;
        fn process_noise(&self, state: &DVector<T>, control: &Self::Control, dt: Duration) -> Result<DMatrix<T>>;
        fn linear(&self) -> bool { false }
        fn angles(&self) -> Angles { Angles::NONE }
        fn jacobian(&self, state: &DVector<T>, control: &Self::Control, dt: Duration) -> Result<DMatrix<T>> { /* ... */ }
    }
    // MeasurementModel, Filter and Innovation change in the same way.

    impl<T: Float> Filter<T> for crate::Ekf { /* ... */ }
    impl<T: Float> Filter<T> for crate::Ukf<T> { /* ... */ }
    impl<T: Float> Filter<T> for crate::KalmanFilter { /* a model that bends is an error here */ }

    /// A motion model of fixed size for a belief sized at run time.
    pub struct FixedMotion<P, const N: usize>(pub P);
    /// And a measurement model. It reads the first N numbers of the state, and a longer state is fine.
    pub struct FixedSensor<S, const N: usize, const M: usize>(pub S);
}
```

`Ekf`, `Ukf` and `KalmanFilter` are the same types as before, and `equations.rs` does the sums for both. The two adapters at the end mean that every ready-made model is written once. nalgebra stops the program when two sizes do not match, so the sizes are checked first and a wrong one is an error that says what was wrong: "the reading has 1 numbers and 2 were expected".

Time for one predict and one update with a position, on an x86-64 cloud machine:

|  | Fixed size | Sized at run time |
| --- | --- | --- |
| `KalmanFilter`, `ConstantVelocity`, 4 numbers | 0.25 µs | 0.63 µs |
| `Ekf`, `DeadReckoning`, 3 numbers | 0.18 µs | 0.66 µs |
| `Ekf`, `Unicycle`, 5 numbers | 0.31 µs | 0.78 µs |
| `Ekf`, `Unicycle` with its slope found by small steps | 0.46 µs | 0.93 µs |
| `Ukf`, `Unicycle`, 5 numbers | 0.62 µs | 2.76 µs |

## From Python, using it

Python always uses the form sized at run time, so a state can have any number of numbers. This example runs against [chunk 3](03-simulator-sensors.md)'s simulator.

```python
import numpy as np

from thunderjaw import sim
from thunderjaw.core import Transform3, VelocityCommand
from thunderjaw.filters import DeadReckoning, Ekf, Gaussian, Innovation, Landmark, MeasurementModel, Position

simulation = sim.Simulation(sim.World(), step=0.002, seed=7)
rover = simulation.add_robot("rover", sim.DiffDrive(), start=Transform3.identity())
places = [(6.0, 0.0), (0.0, 6.0), (-6.0, 0.0), (0.0, -6.0)]
for x, y in places:
    simulation.add_landmark((x, y, 0.0))
wheels = rover.mount("wheels", sim.WheelOdometry(), hz=50)
gps = rover.mount("gps", sim.Gps(), hz=5)
ears = rover.mount("ears", sim.BeaconReceiver(), hz=5)

# The belief: x, y, heading. Every call gives a new one, so an old one can be kept.
filter = Ekf()
belief = Gaussian([0.0, 0.0, 0.0], np.diag([1.0, 1.0, 0.3]) ** 2)
history = []

rover.drive(VelocityCommand(forward=0.8, turn=0.4))
while simulation.time < 20.0:
    report = simulation.run(seconds=0.02)
    for turned in report.readings_of(wheels):
        belief = filter.predict(belief, DeadReckoning(), dt=0.02, control=turned.value)
    for fix in report.readings_of(gps):
        belief, _ = filter.update(belief, *Position.of(fix.value))
    for heard in report.readings_of(ears):
        for beacon in heard.value:
            sensor, reading = Landmark.of(beacon, places[beacon.landmark])
            belief, innovation = filter.update(belief, sensor, reading)
    history.append((simulation.time, belief))

belief.mean  # x, y, heading
belief.deviations  # and how unsure each one is

# A model of your own: what the sensor should read, and its noise. The slope is found by small
# steps unless the class has a `jacobian`.
class Compass(MeasurementModel):
    angles = (0,)  # its only number is an angle

    def predict(self, state):
        return state[2:3]

    def noise(self):
        return [[0.05**2]]

# Look at a reading before taking it in: 6.6 is where one in a hundred honest readings lies.
compass = Compass()
expected = filter.expect(belief, compass)
if Innovation(expected, [1.0], compass.angles).distance_squared < 6.6:
    belief, _ = filter.update(belief, compass, [1.0])
```

Motion models can be written in Python too, by deriving from `MotionModel`. What one step costs depends on who wrote the model:

| One predict and one update | Time |
| --- | --- |
| `Ekf` with `Unicycle` | 1.4 µs |
| `Ukf` with `Unicycle` | 3.6 µs |
| `KalmanFilter` with a motion model in Python that gives its slope | 41 µs |
| The same without the slope | 133 µs |
| The same sums written in plain NumPy | 13 µs |

A ready-made model is about ten times as fast as NumPy. A model written in Python is slower than NumPy, because each step calls back into Python, and most of the time goes into the model's own NumPy code. It is still a thousand steps in a seventh of a second.

## From Python, the bindings

The belief, the filters and the ready-made models are frozen values, the first pattern of [chunk 1](01-core-types.md). Models written in Python use the fourth pattern, from [chunk 3](03-simulator-sensors.md): a Rust adapter that asks Python for every answer, and an exception raised in there comes back out as itself. New is only how the many model classes reach one generic filter. Each becomes a `Box<dyn MotionModel>`, and the reading that drives it goes in the same box:

```rust
type Motion<'a> = Box<dyn dynamic::MotionModel<Control = ()> + 'a>;

/// Whichever motion model this is.
fn motion<'a>(model: &'a Bound<'_, PyAny>, control: Option<&'a Bound<'_, PyAny>>) -> PyResult<Motion<'a>> {
    if let Ok(found) = model.cast::<Unicycle>() {
        return Ok(Box::new(FixedMotion(found.get().0)));
    }
    if let Ok(found) = model.cast::<DeadReckoning>() {
        let wheels = control.and_then(|control| control.cast::<Odometry>().ok());
        let wheels = wheels.ok_or_else(|| PyTypeError::new_err("DeadReckoning is driven by an Odometry: pass control="))?;
        return Ok(Box::new(Driven(FixedMotion(found.get().0), wheels.get().0)));
    }
    // ... ConstantVelocity, for 1, 2 and 3 dimensions
    if model.cast::<MotionModel>().is_ok() {
        return Ok(Box::new(PythonModel::new(model, control)?));
    }
    Err(PyTypeError::new_err("not a motion model: derive from thunderjaw.filters.MotionModel to write your own"))
}

// The same three methods for each of the three filters. A belief goes in and a new one comes out.
#[pyo3(signature = (belief, model, dt, control = None))]
fn predict(&self, belief: &Gaussian, model: &Bound<'_, PyAny>, dt: f64, control: Option<&Bound<'_, PyAny>>) -> PyResult<Gaussian> {
    let mut next = belief.0.clone();
    let model = motion(model, control)?;
    self.0.predict(&mut next, &*model, &(), Duration::from_secs(dt)).map_err(raise)?;
    Ok(Gaussian(next))
}
```

In Python, `KalmanFilter` finds out that a model bends when it is called, and raises a `ValueError` with the same words.

## Questions the code raised

All eleven were proposals. They were agreed on 22 December 2026 and are in the design.

| \# | Question | In the sketch | The other way |
| --- | --- | --- | --- |
| K1 | Where does the belief live? | Beside the filter, which holds only settings. One filter can look after a hundred tracks | Inside the filter. Each call then has one argument fewer, and every track needs a filter of its own |
| K2 | How does a filter know that a heading is an angle? | The state is a plain list of numbers, and the model says which are angles | A state type with its own plus and minus. It would fit a rotation in space too, and every model would then have to bring such a type. [Chunk 6](06-other-filters.md)'s error-state filter needs that for rotations, and will show whether all filters should have it |
| K3 | What if a Kalman filter gets a model that bends? | The build stops with a message. `cargo check` does not see it, and so neither does an editor | A second trait for linear models, which editors would see. The Kalman filter could then no longer share the `Filter` trait with the others |
| K4 | Must a model write out its slope? | No. Small steps find it, and a model that writes it out runs about 1.5 times as fast | Yes, as the design had it. That is exact, and one more formula to get wrong in every model |
| K5 | What does a model's noise depend on? | The state, what drives it and the time step | Only the time step, as the design had it. The noise could then not grow with speed or lie along the heading, as that of wheels does |
| K6 | Do the wheels drive the filter, or are they one more reading? | Both are there. They came out equally accurate. Driving needs three numbers and not five, and readings take a gyroscope better | Only one of them, so there is less to explain |
| K7 | How is the unscented filter set? | With one number, `reach`, which is √2 | With α, β and κ, as in the papers. That is familiar, but the usual values give an answer that changes with the size of the state |
| K8 | What does a NaN or a broken covariance do? | It is an error, and the belief stays as it was | Go on. One NaN then reaches every number of the belief within a step |
| K9 | Does a filter in Python change the belief? | No, it gives a new one, so a list of old beliefs stays right | Yes, as in Rust. That saves a copy, and old beliefs in a list would all turn into the newest |
| K10 | Where does the steady error of a gyroscope go? | Nowhere yet. The sketch waits for [chunk 6](06-other-filters.md)'s error-state filter, which estimates it | A ready-made planar model with a sixth number for it, so that the simplest filters can use a gyroscope well |
| K11 | Do the two kinds of size share their traits? | No. There are two sets with the same names, and the same sums inside | One set. Every model's signature would then carry nalgebra's bounds on sizes, and users would have to write them |

## What was checked

The crate compiles with and without the standard library, also for a Cortex-M4F microcontroller. Its 15 tests and both documentation examples pass, and so do the tests and Python examples of the earlier chunks.

**Against known answers.** A constant that is read again and again comes out as its average. The written slopes agree with small steps to nine digits, and one long step gives what many short ones do. On a linear model, all three filters give the same belief.

**Against other code.** The Python `KalmanFilter` was compared with the textbook sums in plain NumPy, over 300 steps. The `Ukf` was compared with the one in filterpy, a well-known Python package, over 180 steps of a turning robot and a bearing sensor. Both agree to 13 digits.

**Rounding.** After a million steps in `f32` the covariance is still a valid one. With α = 0.001, which some papers suggest, 4% of hard starts in `f32` ended in a broken covariance. None did at √2.

**The same result everywhere.** A run with every filter and model gave identical numbers on x86-64, on 64-bit ARM and in WebAssembly, in both number types. The ARM run was emulated. The fixed and run-time sizes gave identical numbers too.

**A bad start fools both filters.** The rover was dropped near two landmarks with its heading unsure by 0.6 radians. `Ekf` scored a surprise of 9.2 and `Ukf` 8.5, where 3 is honest. The unscented filter is no cure for a very bent problem. [Chunk 6](06-other-filters.md)'s particle filter is meant for that.

**Not checked.** Real sensor data, the time on the microcontroller itself, and readings that arrive late. Putting a late reading in its right place is the pose filter's job in [chunk 12](12-navigation.md).

**Added on 23 December.** On that page the `Filter` trait gains two methods, so that a particle filter can take an `Ekf`'s place: `start` makes a belief to begin with, and `summary` gives any belief as one best guess. That page also picks up what was left open here: whether every filter should take a state with its own plus and minus (K2), and where the steady error of a gyroscope goes (K10).

**Added on 23 December.** Two more motion models, `ConstantAcceleration` and `CoordinatedTurn`, stand beside `ConstantVelocity`. They were written for tracking and work with every filter here.
