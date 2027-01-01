# Sketch 11: Control and two plants to balance

_One of the [API sketches](README.md): indicative code for the planned API, not the crates themselves._

This is the new crate `thunderjaw-control`: a PID loop, an LQR, and two trackers that keep a robot on its path. The simulator gains a pendulum and a cart-pole for them to hold up.

Read through noisy encoders and then shoved, the cart-pole stayed up in 100 of 100 runs with the LQR. A robot on two wheels drove [chunk 10](10-sampling-planning-and-path-shaping.md)'s paths and was usually within half a centimetre of them.

| Part | Lands in |
| --- | --- |
| `Pid`, `Linear`, `Lqr` | `thunderjaw-control`, 0.4.0, launch |
| `Tracker`, `Following`, `PurePursuit`, `Stanley` | `thunderjaw-control`, 0.4.0, launch |
| `Plant`, `Pendulum`, `CartPole` | `thunderjaw-sim`, 0.4.0, may follow in 0.4.x |
| `dynamic::Lqr`, sized at run time, and the Python side | 0.6.0 |

## In use

```rust
// 1. Balancing: how the cart-pole moves close to upright, and what being off and pushing cost.
let plant = CartPole::default();
let dt = Duration::from_millis(10);
let model = Linear::around(|x, u| plant.after(x, u[0], dt), &upright, &no_push, CartPole::<f64>::ANGLES);
let off = price([0.2, 0.1, 0.5, 0.5]); // m, rad, m/s, rad/s
let lqr = Lqr::new(&model, &off, &price([3.0]))?.with_angles(CartPole::<f64>::ANGLES);
let push = lqr.push(&belief.mean, &target); // the belief of an Ekf from chunk 5

// 2. Driving: a smoothed path with speeds, from chunk 10.
let tracker = PurePursuit::default();
let mut way = Following::new(limits.along(&smooth.path(&plan, &limits, &world), 0.0, 0.0))?;
while way.left() > 0.02 {
    let order = tracker.step(&mut way, &pose, dt)?; // a VelocityCommand
    // … send it, and run the simulation or read the sensors
}
```

A controller holds settings only. What it remembers between two steps is a value of its own, as with the filters in [chunk 5](05-kalman-filters.md) and the planners' routes in [chunk 9](09-grid-planning.md).

## One number at its target (`pid.rs`)

```rust
/// Holds one number at a target: pushes by how far off it is, for how long it has been off, and
/// against how fast it moves. Åström and Murray (2008).
pub struct Pid<T: Float = f64> {
    pub p: T, // output for each unit off
    pub i: T, // and for each unit and second
    pub d: T, // against each unit per second
    pub limits: [T; 2],
    /// Over how long the speed of the measurement is smoothed.
    pub smoothing: T, // s
    /// Whether the number is an angle, so that the short way round counts.
    pub angle: bool,
}

/// What a loop remembers from one step to the next.
pub struct PidState<T: Float = f64> {
    /// What has built up, in the units of the output, so gains can change while it runs.
    pub integral: T,
    speed: T, // of the measurement, smoothed
    last: Option<T>,
}

impl<T: Float> Pid<T> {
    pub fn step(&self, state: &mut PidState<T>, target: T, measured: T, dt: Duration) -> Result<T>;

    /// The same on top of a push that is known to be needed, such as the one that carries a weight.
    pub fn step_on(&self, state: &mut PidState<T>, target: T, measured: T, known: T, dt: Duration) -> Result<T> {
        // …
        // From the measurement and not from the error, so a new target gives no kick.
        if let Some(last) = state.last.filter(|_| dt > T::zero()) {
            let speed = short(measured - last) / dt;
            next.speed = speed + (state.speed - speed) * (-dt / self.smoothing).exp();
        }
        let off = short(target - measured);
        let more = self.i * off * dt;
        let wanted = known + self.p * off + state.integral + more - self.d * next.speed;
        let given = wanted.clamp(self.limits[0], self.limits[1]);
        // At a limit nothing builds up that would only push further past it.
        if (wanted - given) * more <= T::zero() { next.integral += more }
        // …
    }
}
```

We tried three ways to stop the integral from building up at a limit, on six loops. Without any, a 1 kg mass overshot its target by 14 m. With the one above it overshot by 0.57 m, and with the common way that bleeds the integral back, by 1.14 m. Keeping the integral itself within the limits did better on that loop, with 0.37 m, and worse on three of the others.

## Several numbers at once (`lqr.rs`, `linear.rs`, `riccati.rs`)

An LQR needs to know how the system answers to a push. `Linear` finds that out from any step function, by trying a small step each way.

```rust
/// How a system of N numbers moves on by one step under M pushes, close to one state: x ← Ax + Bu.
pub struct Linear<const N: usize, const M: usize, T: Float = f64> {
    pub a: Matrix<T, N, N>,
    pub b: Matrix<T, N, M>,
}

impl<const N: usize, const M: usize, T: Float> Linear<N, M, T> {
    /// What any model does close to a state and a push. `next` gives the state one step later,
    /// just as the simulator or a filter's model works it out.
    pub fn around(
        next: impl Fn(&Vector<T, N>, &Vector<T, M>) -> Vector<T, N>,
        state: &Vector<T, N>, push: &Vector<T, M>, angles: Angles,
    ) -> Self;

    /// From the A and B of a textbook, which give the rate of change. The push is held over each step.
    pub fn from_rates(a: &Matrix<T, N, N>, b: &Matrix<T, N, M>, dt: Duration) -> Self;
}

/// Holds N numbers at once with M pushes, by the feedback that costs the least when being off and
/// pushing both have a price. Anderson and Moore (1990).
pub struct Lqr<const N: usize, const M: usize, T: Float = f64> {
    pub gain: Matrix<T, M, N>,
    pub angles: Angles,
}

impl<const N: usize, const M: usize, T: Float> Lqr<N, M, T> {
    pub fn new(model: &Linear<N, M, T>, off: &Matrix<T, N, N>, effort: &Matrix<T, M, M>) -> Result<Self>;

    /// The push that brings the state to the target, on top of whatever keeps it there.
    pub fn push(&self, state: &Vector<T, N>, target: &Vector<T, N>) -> Vector<T, M>;
}

/// Prices that call it equally bad when each number is off by its own `much`. Bryson and Ho (1975).
pub fn price<const N: usize, T: Float>(much: [T; N]) -> Matrix<T, N, N>;
```

The gain comes from the Riccati equation. The design proposed to repeat it until it stops changing. This version doubles how far it looks ahead in every round, and then checks that the gain really holds:

```rust
// The doubling algorithm: each round looks twice as many steps ahead as the one before.
// Chu, Fan, Lin and Wang (2004).
let (mut f, mut g, mut p) = (a.clone(), b * effort.solve(&b.transpose()), q.clone());
for _ in 0..50 {
    let shrink = (&one + &g * &p).try_inverse().ok_or(Error::CannotHold)?;
    let ahead = &shrink * &f;
    let more = f.transpose() * &p * &ahead;
    g += &f * &shrink * &g * f.transpose();
    f = &f * &ahead;
    settled = more.norm() <= p.norm() * T::default_epsilon();
    p += more;
    // …
}
```

| For the cart-pole | Doubling | Repeating |
| --- | --- | --- |
| Steps of 10 ms | 12 rounds, 1.7 µs | 758 rounds, 33 µs |
| Steps of 1 ms | 15 rounds, 2.2 µs | 6,987 rounds, 324 µs |
| Error of the gain in `f32`, steps of 1 ms | 5 in a million | 6 in ten thousand |

## Keeping to a path (`tracking/`)

The path says where to go and how fast, so a tracker only steers. `Following` keeps the robot's place on the path.

```rust
/// Keeps a robot on its path. The tracker holds settings only, and what changes on the way is in
/// `Following`.
pub trait Tracker<T: Float = f64>: Send + Sync {
    /// What to do for the next `dt`, for a robot at `pose`. At the end of the path it stops.
    fn step(&self, way: &mut Following<T>, pose: &Transform3<T>, dt: Duration) -> Result<VelocityCommand<T>>;
}

/// A path that is being driven, and how far along it the robot is.
impl<T: Float> Following<T> {
    pub fn new(path: Path<T>) -> Result<Self>; // refuses a path without speeds
    pub fn done(&self) -> T; // m
    pub fn left(&self) -> T; // m
    pub fn off(&self) -> T;  // m, from the robot to its path

    /// Finds the robot again, near where it was last. A path that crosses itself, or comes back
    /// on the other side of a wall, cannot confuse it.
    pub fn locate(&mut self, robot: &Vector3<T>) -> Result<Place<T>>;

    /// The path so many metres from its start: its point, heading, bend and speed. Past its end it
    /// goes straight on, so there is always something to steer for.
    pub fn at(&self, far: T) -> Place<T>;

    /// The speed that the path asks for so many seconds later. At the start it is at rest, and so
    /// is the speed there, but not a moment later. A robot that sets out beside its path is as
    /// fast as if it had come that far along it (changed in chunk 17).
    pub fn speed_after(&self, seconds: T) -> T;
}
```

Pure pursuit steers for a point ahead:

```rust
/// Steers along the circle that meets the path a little way ahead. Coulter (1992). On a path that
/// climbs it climbs too, so it also flies a quadrotor.
pub struct PurePursuit<T: Float = f64> {
    pub ahead: T,        // s, how far ahead it looks: 0.5
    pub least: T,        // m, and at least this far: 0.2
    /// How fast a robot that can turn on the spot does so when its path is behind it. `None` for
    /// a car, which drives round instead.
    pub spin: Option<T>, // rad/s
    /// How long the robot takes to do what it is told. Its speed is asked for that much earlier.
    pub delay: T,        // s
}

// in step:
way.locate(&pose.translation)?;
let speed = way.speed_after(dt.as_secs::<T>() + self.delay);
let aim = way.at(way.done() + (self.ahead * speed).max(self.least)).point - pose.translation;
let (level, far) = (aim.xy().norm(), aim.norm());
let (mut forward, up) = (speed * level / far, speed * aim.z / far);
let aside = angle_between(pose.to_planar().angle, aim.y.atan2(aim.x));
// … the circle through that point gives the turn. If the path starts off in another direction, it
// turns at full speed first, and drives once it faces the path to within 45° (changed in chunk 12)
```

Stanley steers a car's front wheels along the path, and towards it by how far off they are:

```rust
/// Hoffmann, Tomlin, Montemerlo and Thrun (2007), here with the rear axle on the path, since that
/// is where a car's pose is.
pub struct Stanley<T: Float = f64> {
    pub wheel_base: T, // m
    pub max_steer: T,  // rad
    pub gain: T,       // 1/s, how quickly it comes back to the path
    pub soft: T,       // m/s, keeps it gentle when it is slow
    pub delay: T,      // s
}

// in step: where the front axle would be, and which way its wheels would point, with the rear
// axle on the path.
let steered = place.heading + (self.wheel_base * place.bend).atan();
let off = (place.point.xy() + ahead(place.heading)) - (pose.translation.xy() + ahead(facing));
let left = off.y * steered.cos() - off.x * steered.sin(); // m, how far left the front axle should move
let steer = angle_between(facing, steered) + (self.gain * left / (self.soft + speed)).atan();
```

## The pendulum and the cart-pole (`plant.rs` in the simulator)

A plant is a set of equations. `Standing` puts one in a world as a robot with joints, so encoders read it, joint torques push it and a scenario file can hold it.

```rust
pub trait Plant<const N: usize, T: Float = f64>: Clone + Send {
    const NAME: &'static str;
    /// Which numbers of the state are angles. Zero is upright.
    const ANGLES: Angles;
    fn rates(&self, state: &Vector<T, N>, push: T) -> Vector<T, N>;
    fn strongest(&self) -> T;
    fn energy(&self, state: &Vector<T, N>) -> T;

    /// The state a step later, with the push held. The classical method of Runge and Kutta (1901).
    fn after(&self, state: &Vector<T, N>, push: T, dt: Duration) -> Vector<T, N> { /* … */ }
}

/// A rod on a motor. Its state is its angle from upright and how fast that changes.
pub struct Pendulum<T: Float = f64> { pub mass: T, pub length: T, pub friction: T, pub max_torque: T }

/// A rod that stands on a cart. Its state is where the cart is, the rod's angle from upright,
/// positive where it leans forward, and how fast the two change. Barto, Sutton and Anderson (1983).
pub struct CartPole<T: Float = f64> {
    pub cart: T, pub pole: T, // kg
    pub length: T,            // m, of the rod
    pub cart_friction: T,     // N per m/s
    pub pole_friction: T,     // N·m per rad/s
    pub max_force: T,         // N, on the cart
}
[[robots]]
name = "pole"
joints = [0.0, 0.1]  # where each joint begins: the cart in metres, the pole in radians
model = { cart_pole = { length = 0.8 } }

[[robots.sensors]]
name = "encoders"
hz = 100.0
sensor = { joint_encoders = { resolution = 0.001, velocity_noise = 0.0 } }
```

## How well they do

The LQR holds the cart-pole and brings the cart back. A PID on the pole's angle also keeps the pole up, but it knows nothing of the cart, which runs away. Each row is 100 runs of 20 s with noisy encoders, a plant 5 to 10% heavier than the model, and a shove half way.

| Controller | Still up | Largest lean | Cart at its furthest |
| --- | --- | --- | --- |
| LQR on the belief of an `Ekf` | 100 of 100 | 17° | 0.8 m |
| LQR on the bare readings | 100 of 100 | 21° | 0.9 m |
| PID on the pole alone | 100 of 100 | 4° | 11 to 13 m |

The filter helps only a little here, because these encoders also give speeds. From rest, the LQR brings the pole back from a lean of up to 29°.

On the smoothed A\* paths of [chunk 10](10-sampling-planning-and-path-shaping.md), 34 to 52 m through generated places, the robots kept this close to their path:

| Place | Two wheels, pure pursuit | Car, pure pursuit | Car, Stanley |
| --- | --- | --- | --- |
| Warehouse, 9 paths | 0.4 cm usually, 2.6 cm at worst | 0.4 cm, 2.5 cm | 0.6 cm, 7.2 cm |
| Hall, 9 paths | 0.2 cm, 2.8 cm | 0.2 cm, 2.4 cm | 1.0 cm, 6.8 cm |
| Office, 7 paths | 0.4 cm, 5.3 cm | 1.5 cm, 43 cm | 2.8 cm, 58 cm |

The car swings wide in the offices because some bends there are far tighter than the 0.73 m circle it can drive. Smoothing knows nothing of a car's smallest circle, and we made the curves twice as long for the car to help it. A plan that a car can always drive is not planned before Hybrid A\*, after 1.0.0.

Pure pursuit also flew the quadrotor along eight climbing paths of RRT\*, usually within 0.3 cm and 2.6 cm at worst. Without the `delay` it flew 17 cm past the end, and with 0.33 s it stopped within half a centimetre.

With 2 cm of noise on the pose, every tracker creeps about 5 cm past the end, because a tracker never drives back. Saying that the robot has arrived is left to the navigator in [chunk 12](12-navigation.md).

## From Python, using it

This is shortened. The whole program, with the filter's two model classes, runs as `example_control.py`.

```python
from thunderjaw import sim
from thunderjaw.control import Following, Lqr, Pid, PurePursuit, linear_around, price

model = sim.CartPole()  # what we think it is
real = sim.CartPole(cart=1.05, pole=0.11, cart_friction=0.1)  # what it is

# How the cart-pole moves close to upright, and what being off and pushing cost.
a, b = linear_around(lambda state, push: model.after(state, push[0], DT), [0, 0, 0, 0], [0], angles=model.ANGLES)
lqr = Lqr(a, b, off=price([0.2, 0.1, 0.5, 0.5]), effort=price([3.0]), angles=model.ANGLES)

simulation = sim.Simulation(sim.World(), step=0.001, seed=3)
robot = simulation.add_robot("pole", real, Transform3.identity(), joints=[0.0, 0.15])
encoders = robot.mount("encoders", sim.JointEncoders(resolution=2 * np.pi / 1024, velocity_noise=0.2), hz=1 / DT)

while simulation.time < seconds:
    for seen in simulation.run(DT).readings_of(encoders):
        belief = filter.predict(belief, Moves(), dt=DT, control=push)
        belief, _ = filter.update(belief, Encoders(), [*seen.value.positions, *seen.value.velocities])
    push = float(np.clip(lqr.push(belief.mean)[0], -10, 10))
    robot.push([push, 0.0])

# A PID gives its push, and what to remember until the next step.
push, memory = pid.step(memory, target=0.0, measured=belief.mean[1], dt=DT)

# Along a path, on wheels or in the air.
way, tracker = Following(path), PurePursuit(delay=0.33)
while way.left > 0.01:
    robot.drive(tracker.step(way, robot.pose, dt=0.02))
    simulation.run(0.02)
```

It prints:

```text
LQR: cart up to 0.42 m away, pole up to 13° over
PID: cart up to 5.08 m away, pole up to 14° over
on wheels: 46.2 m in 54.2 s, planned 54.9 s, never more than 4.9 cm off
in the air: 37.8 m in 26.8 s, planned 26.7 s, never more than 2.0 cm off
```

## From Python, the bindings

Three things differ from earlier chunks:

- `linear_around` calls a Python function for every small step, and what that function raises comes back out as itself.
- `Lqr` is the form sized at run time, `thunderjaw_control::dynamic::Lqr`. It shares its sums with the fixed one.
- `Following` keeps its place, so it is one object that changes, like a route in [chunk 9](09-grid-planning.md). Everything else gives back new values.

<!-- -->

```rust
/// A and B of any `next(state, push)` that gives the state one step later.
#[pyfunction]
#[pyo3(signature = (next, state, push, *, angles = vec![]))]
fn linear_around<'py>(py: Python<'py>, next: &Bound<'py, PyAny>, state: ArrayLike<'py>, push: ArrayLike<'py>, angles: Vec<usize>) -> PyResult<Pair<'py>> {
    let array = |numbers: &DVector<f64>| array1(py, numbers.as_slice().to_vec());
    let made = dynamic::around(|x, u| {
        let later = vector(&next.call1((array(x), array(u)))?.extract()?)?;
        if later.len() == x.len() { Ok(later) } else { Err(raise(tc::Error::WrongSize)) }
    }, &vector(&state)?, &vector(&push)?, places(&angles)?);
    Ok(pair(py, made?))
}
```

## Questions the code raised

All thirteen are proposals. B1 to B4, B8 and B12 change something in the design, and B1 also changes a mark that was confirmed.

| \# | Question | In the sketch | The other way |
| --- | --- | --- | --- |
| B1 | Where does a robot's speed come from? | From the path. A tracker has no target speed of its own, and a path without speeds is refused. The speed profile must then be a launch item of 0.4.0, where the milestones says that it may follow. | A target speed in each tracker, as in the design. The robot then takes every bend at that speed and stops dead at the end. |
| B2 | Is there one `Controller` trait? | No. `Tracker` is a trait, because the navigator takes any tracker. `Pid` and `Lqr` are plain types, because nothing takes "any controller". | The `Controller` trait of the design, with an observation type and a command type. All four would implement it, and only the trackers would ever be used through it. |
| B3 | Where is a controller's memory? | Beside its settings, in `PidState` and `Following`. | Inside the controller, as in the design. There is one value less to hand over, but a copy of the settings copies the memory too. |
| B4 | How is the Riccati equation solved? | By doubling: 12 rounds for the cart-pole, and good to 5 in a million in `f32`. | By repeating until nothing changes, as in the design. That took 758 rounds, and was about 10 to 100 times less exact in `f32`. |
| B5 | Which model does an `Lqr` take? | Whatever steps the state, such as the simulator or a filter's model. `from_rates` is there for textbook matrices. | Only equations for the rates, turned into steps afterwards. The filters' models do not give rates. |
| B6 | How are its prices given? | As matrices, and `price` makes one from how far off each number may be. | As matrices only. |
| B7 | What if nothing can hold the system? | `Lqr::new` refuses with `CannotHold`. | It gives a gain that lets the system fall. |
| B8 | Which axle does Stanley keep on the path? | The rear one, where a car's pose is. | The front one, as in the paper. The car then drives 13 cm inside a circle of 1 m, and stops half a metre short of the end. |
| B9 | Which tracker flies the quadrotor? | Pure pursuit, which climbs with its path. It uses the upward speed that was added in [chunk 1](01-core-types.md). Stanley steers a car's front wheels, so it stays on the ground. | Both. Stanley then needs a second way to steer, for a robot without an axle. |
| B10 | What about a robot that reacts late? | A `delay` in both trackers, zero unless it is set. | No setting. The quadrotor then flew 17 cm past the end. |
| B11 | What if the path is behind the robot? | It turns on the spot first, unless `spin` is `None`, as for a car. | It drives round in a circle, which needs room that may not be there. |
| B12 | Are the pendulum and the cart-pole robots? | Yes, robots with joints. Joint torques and `JointEncoders` then arrive with them in 0.4.0, not in 0.6.0, and a robot in a scenario file gets `joints`. | Plain equations outside the simulation, without encoders, logs or scenario files. |
| B13 | How are the two plants stepped? | With the method of Runge and Kutta, so that a filter can take one step of 10 ms where the simulator takes ten of 1 ms. | With semi-implicit Euler, the choice made for the dynamics crate (A5). That choice stands for the dynamics crate either way. |

## What was checked

Everything here compiles and runs, and every earlier test and example still passes.

- **PID:** its answer to a step matches the closed formula for a second-order loop, and gets closer as the steps get shorter. A limit, a new target, an angle that wraps and a changed rate behave as described.
- **LQR:** on 1,000 random systems of 1 to 12 numbers the gains match SciPy to 1 in 10¹¹. On 500 others no small change of the gain made it cheaper. A system that nothing can hold is refused.
- **Models in steps:** 1,000 of them match SciPy's zero-order hold.
- **Plants:** the pendulum swings as long as the exact formula says, up to 3 rad from hanging. The cart-pole keeps its energy and its momentum. Both have the accelerations of Gymnasium's versions, and over 5 s of tumbling the cart-pole stays within 10⁻¹³ of MuJoCo.
- **Trackers:** a path that starts behind the robot, one that comes back 30 cm beside itself, and a climb straight up. Also a circle, an eight and a weave, in `f32` and `f64`.
- **Platforms:** the same numbers on x86-64, on aarch64 in an emulator and on wasm32, in both number types. The controllers build for a Cortex-M4F without `std`, and the trackers with `alloc`.
- **Speed:** a PID step takes 0.04 µs, an LQR push 0.003 µs, and a tracker's step 1 µs. From Python they take 0.2 to 0.8 µs.

**Not checked.**

- Real motors, and any speed on the Cortex-M4F itself.
- Swinging the pole up from hanging, which none of these controllers can do.
- A car on paths that respect its smallest circle, because nothing plans them yet.
- Obstacles on the way, which come with the navigator in [chunk 12](12-navigation.md).

**Changed in earlier chunks while writing this.**

- `Angles` moved from the filters to core, because the LQR needs it too. The filters still export it.
- The simulator's `RobotModel` has two more robots, and a robot in a scenario file has `joints`.
- Python gained `sim.Ackermann`, `sim.JointEncoders`, `core.JointState`, `Robot.push` and `Robot.joints`.

The source is in [`sketches/crates/thunderjaw-control`](../../sketches/crates/thunderjaw-control) and [`sketches/crates/thunderjaw-sim/src/plant.rs`](../../sketches/crates/thunderjaw-sim/src/plant.rs), with [`sketches/python/example_control.py`](../../sketches/python/example_control.py) and [`sketches/python/check_control.py`](../../sketches/python/check_control.py).
