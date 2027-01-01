# Sketch 13: Dynamics without contact

_One of the [API sketches](README.md): indicative code for the planned API, not the crates themselves._

This is the new crate `thunderjaw-dynamics`: robots made of links and joints, how they move under gravity, torques and pushes, and how they are read from MJCF and URDF files. The simulator gains a robot of links beside the kinematic ones. Nothing touches anything yet, because contact is [chunk 14](14-contact-and-actuators.md).

Over 1,000 steps a quadruped of our own stays within 3 × 10⁻¹³ m and rad of where MuJoCo has it. One step takes about 2 µs, against 4.5 µs in MuJoCo with contact turned off.

| Part | Lands in |
| --- | --- |
| `ArticulatedBody`, `Joint`, `Inertia`, `State` | `thunderjaw-dynamics`, 0.5.0 |
| The three algorithms, and the integrator | `thunderjaw-dynamics`, 0.5.0 |
| Loading MJCF and URDF | `thunderjaw-dynamics`, 0.5.0 |
| `DynamicRobot`, and robot files in scenarios | `thunderjaw-sim`, 0.5.0, feature `dynamics` |
| The Python side | 0.7.0 |

## In use

```rust
// Everything in the file that is not read yet has to be left out by name.
let walker = load::mjcf(path, &["actuator", "geom contact", "joint range"])?;
let (body, mut state) = (walker.body, walker.postures[0].1.clone()); // it stands
let mut scratch = Scratch::default(); // room to work in, one for each thread

// Everything that follows from one state is asked of a look at it.
let foot = body.find("FL foot")?;
let mut now = body.look(&state, &mut scratch)?;
let height = now.point(&foot).z;
let push = Push { site: foot, wrench: Wrench3 { force: Vector3::new(0.0, 0.0, 7.0), torque: Vector3::zeros() } };
let still = Acceleration { base: Twist3::zero(), joints: vec![0.0; 12] };
let (_, torques) = now.inverse_dynamics(&still, &[push])?;
let torques = torques.to_vec();

for _ in 0..500 {
    body.step(&mut state, &torques, &[push], Duration::from_millis(1), &mut scratch)?;
}
```

This is the crate's doc example, so it is compiled with every test run. The model, the state and the room to work in are three separate things. One model can therefore serve thousands of robots on many threads, which is what training in [chunk 15](15-gym-and-gait-testing.md) needs, and a step allocates nothing.

## Spatial algebra (spatial.rs)

The public part is small. A motion is core's `Twist3`, which has the straight part first, and its partner is a `Wrench3`. Inertias are made from shapes, moved, and added together.

```rust
/// A push and a twist on a body, at one point. The partner of `Twist3`: together they give power.
pub struct Wrench3<T: Float = f64> {
    pub force: Vector3<T>,  // N
    pub torque: Vector3<T>, // N·m
}

/// How hard a body is to move and to turn.
pub struct Inertia<T: Float = f64> {
    pub mass: T, // kg
    pub center: Vector3<T>, // m, of the mass, in the link's frame
    pub moment: Matrix3<T>, // kg·m², about the centre of mass, along the link's axes
}

impl<T: Float> Inertia<T> {
    pub fn cuboid(mass: T, size: Vector3<T>) -> Self; // and sphere, ellipsoid, cylinder, capsule
    pub fn moved(&self, place: &Transform3<T>) -> Self;
    pub fn with(&self, other: &Self) -> Self; // two bodies fixed to one another
    /// Whether anything could be made that has these numbers.
    pub fn check(&self, link: &str) -> Result<()>;
}
```

The algorithms use 3 × 3 blocks inside, and never a 6 × 6 matrix. The one exception is the base at the end of forward dynamics.

## The model (model/)

```rust
pub struct ArticulatedBody<T: Float = f64> {
    pub gravity: Vector3<T>, // m/s²
    // the base, the links with every parent before its children, and the places that have a name
}

pub enum Base<T: Float = f64> {
    /// Bolted to the world, as an arm on a table.
    Fixed,
    /// Free to move, as the trunk of a robot that walks or flies.
    Floating(Inertia<T>),
}

pub struct Link<T: Float = f64> {
    pub name: String,
    pub parent: Option<usize>, // `None` for the base
    pub place: Transform3<T>,  // on its parent, with the joint at zero. The joint sits at its origin
    pub joint: Joint<T>,
    pub inertia: Inertia<T>,
}

/// What lets a link move on its parent, in one way only.
pub struct Joint<T: Float = f64> {
    pub name: String,
    pub kind: JointKind, // Revolute or Prismatic
    pub axis: Vector3<T>,
    pub damping: T, // N·m per rad/s, or N per m/s
    /// What the motor's own rotor adds, already multiplied by the square of the gear ratio.
    pub rotor_inertia: T, // kg·m², or kg
}

/// A place on a link: a foot, a sensor, or the link itself.
pub struct Site<T: Float = f64> { pub link: Option<usize>, pub place: Transform3<T> }

/// Where a body is and how it moves. A few numbers beside the model.
pub struct State<T: Float = f64> {
    pub pose: Transform3<T>,
    pub twist: Twist3<T>, // of the base, in its own frame
    pub positions: Vec<T>, // one for each joint
    pub velocities: Vec<T>,
}

impl<T: Float> ArticulatedBody<T> {
    pub fn new(name: &str, base: Base<T>) -> Result<Self>;
    pub fn add(&mut self, link: Link<T>) -> Result<usize>;
    /// Fixes something to a part of the body for good. Its name still says where it is.
    pub fn weld(&mut self, name: &str, onto: Site<T>, inertia: &Inertia<T>) -> Result<Site<T>>;
    pub fn mark(&mut self, name: &str, site: Site<T>) -> Result<()>;
    pub fn find(&self, name: &str) -> Result<Site<T>>;
    // For training on many versions of one robot:
    pub fn set_inertia(&mut self, link: Option<usize>, inertia: Inertia<T>) -> Result<()>;
    pub fn change_joint(&mut self, link: usize, change: impl FnOnce(&mut Joint<T>)); // chunk 14
}
```

Every joint has exactly one freedom, so every algorithm works with single numbers at a joint and has no special case for one that has six. The floating base is a property of the robot, and fixed parts become one with what they are fixed to.

## A look at one state (snapshot.rs)

```rust
impl<T: Float> ArticulatedBody<T> {
    /// Works out where every link is and how it moves.
    pub fn look<'a>(&'a self, state: &'a State<T>, scratch: &'a mut Scratch<T>) -> Result<Snapshot<'a, T>>;
}

impl<T: Float> Snapshot<'_, T> {
    pub fn point(&self, site: &Site<T>) -> Point3<T>;
    pub fn pose(&self, site: &Site<T>) -> Transform3<T>;
    pub fn twist(&self, site: &Site<T>) -> Twist3<T>; // in the site's own frame, as an IMU feels it
    pub fn jacobian(&self, site: &Site<T>, into: &mut DMatrix<T>);
    pub fn center_of_mass(&self) -> Point3<T>;
    pub fn kinetic_energy(&self) -> T; // and potential_energy, momentum

    pub fn forward_dynamics(&mut self, torques: &[T], pushes: &[Push<T>]) -> Result<&Acceleration<T>>;
    pub fn inverse_dynamics(&mut self, wanted: &Acceleration<T>, pushes: &[Push<T>]) -> Result<(Wrench3<T>, &[T])>;
    pub fn mass_matrix(&mut self) -> &DMatrix<T>;
}
```

A snapshot borrows the state that it belongs to. An answer can therefore never be about another state than the question, and the compiler sees to that.

## The three algorithms (algorithm/)

| Algorithm | Call | Time for the quadruped, with the places |
| --- | --- | --- |
| Articulated body (`aba.rs`) | `forward_dynamics` | 2.4 µs |
| Recursive Newton-Euler (`rnea.rs`) | `inverse_dynamics` | 0.7 µs |
| Composite rigid body (`crba.rs`) | `mass_matrix` | 1.6 µs |

The heart of forward dynamics is the way in. It asks what each link seems to weigh once its own joint gives way:

```rust
for i in (0..count).rev() {
    let (hinge, look, mut this) = (&links[i].hinge, &s.looks[i], s.inward[i]);
    let load = this.times(&hinge.motion(T::one()));
    let size = hinge.along(&load) + hinge.rotor_inertia + hinge.damping * later;
    if size <= T::zero() { return Err(Error::MovesNothing(/* the joint's name */)) }
    let rest = torques[i] - hinge.damping * self.state.velocities[i] - hinge.along(&this.push);
    // … take out what the joint gives way to, and add the rest to the parent
}
```

`later` is zero when you ask for an acceleration, and the length of the step inside the integrator. That one term is the whole of implicit damping, and it costs nothing. Rotor inertia is a single number in the same line.

The three algorithms check one another. In 200 random states, with a push on a foot, the mass matrix times the acceleration plus the bias equals the torques, to 10⁻¹¹ in f64 and to 3 × 10⁻³ in f32.

## The integrator (integrate.rs)

```rust
impl<T: Float> ArticulatedBody<T> {
    /// One step with these torques held. First the velocities, and then the places with the new
    /// ones: semi-implicit Euler. An error leaves the state as it was.
    pub fn step(&self, state: &mut State<T>, torques: &[T], pushes: &[Push<T>], dt: Duration, scratch: &mut Scratch<T>)
        -> Result<()>;
}

// inside, for the base:
let linear = pose.rotation * (twist.linear + (a.base.linear + twist.angular.cross(&twist.linear)) * dt);
let angular = twist.angular + a.base.angular * dt;
let rotation = Rotation::new_normalize((pose.rotation * Rotation::from_scaled_axis(angular * dt)).into_inner());
```

This is semi-implicit Euler, as decided on 19 December. The measurements brought up three things.

**Damping.** If damping is a torque from the speed before the step, it sets the largest step. If it is taken with the speed after the step, it does not. This is the longest step at which the quadruped's joints still settle when each is pulled with 30 N·m/rad, in the air:

| Rotor inertia | Damping | Taken after the step | Taken before the step |
| --- | --- | --- | --- |
| none | 0.05 N·m·s | 2.5 ms | 2 ms |
| none | 0.5 | 17 ms | 0.5 ms |
| 0.002 kg·m² | 0.05 | 5 ms | 4.5 ms |
| 0.002 kg·m² | 0.5 | 19.5 ms | 7 ms |
| 0.002 kg·m² | 2 | 20 ms or more | 2 ms |

**The base's velocity** is carried on along the world's axes. Along the base's own axes the energy of a tumbling robot was off by 54% after a second at 1 ms, and along the world's by 9%.

**Energy.** The design says that the energy error of this integrator stays bounded in undamped motion. For a robot of links it does not. A double pendulum without any damping swings with 12.2 J, and within a minute at 1 ms its energy was off by up to 6.5 J. MuJoCo's Euler does the same: over ten seconds the undamped quadruped gained up to 1.5% at 1 ms, there and here. The midpoint rule looks twice in every step, so it costs twice as much, and was off by 0.007 J. See D4.

## Robots from files (load/)

```rust
/// A robot from a file, and the states that the file has for it.
pub struct Loaded {
    pub body: ArticulatedBody,
    pub start: State, // where the file puts it, with every joint at zero
    pub postures: Vec<(String, State)>, // the ones that the file names, such as `home`
}

pub fn mjcf(path: impl AsRef<Path>, leave_out: &[&str]) -> Result<Loaded>;
pub fn urdf(path: impl AsRef<Path>, floating: bool, leave_out: &[&str]) -> Result<Loaded>;
// and mjcf_text and urdf_text for a browser, which has no files
```

Whatever would change how the robot moves and is not read is an error. It lists all of it at once, with the places:

```text
the model uses what Thunderjaw cannot do: joint range (quadruped.xml:7 and 1 more), actuator (quadruped.xml:71 and 11 more), geom contact (FL foot and 3 more). Name what may be left out to load it without
```

Everything on that list arrives in 0.6.0, so the list to leave out gets shorter with every release. Zero of something, looks, sensors and solver settings are passed over without a word.

`mjcf-rs` reads what MuJoCo reads: on eight public robots it gave the same poses, masses and joint settings. But it passes over what it does not know in silence. It even drops a part of a robot that is included from inside a body. So a check of our own goes over the file first, with a list of what is known to be read or harmless. Everything that is not on that list is reported, and so is whatever MJCF gains later.

`urdf-rs` turned out not to fit. It refuses Unitree's own files for the Go2, Go2-W, B2 and B2-W because a part has two colours, and iCub's for a similar reason. The loader reads URDF directly, in about 90 lines with the checks.

Files with an impossible inertia are refused, as MuJoCo refuses them. That was so for 5 of 32 public URDF files.

## In the simulator (robot/dynamic.rs)

```rust
/// A robot of links and joints, moved by gravity and by torques on its joints.
pub struct DynamicRobot<T: Float = f64> {
    pub body: ArticulatedBody<T>,
    /// What pushes it in the next steps, such as wind or a test of its balance.
    pub pushes: Vec<Push<T>>,
    // its state, its torques and its scratch
}

/// A robot from a file, as a scenario names it. Loading the scenario puts the file itself in its
/// place, so that a saved scenario or a log has the whole robot in it.
pub struct Dynamic {
    pub file: Option<String>, // an MJCF or URDF file, beside the scenario
    pub text: Option<String>, // what stands in that file
    pub leave_out: Vec<String>,
    pub posture: Option<String>,
    pub floating: bool, // for URDF, which does not say
}
[[robots]]
name = "walker"
start = { x = 1.0, y = 2.0, z = 3.0 }
[robots.model.dynamic]
file = "quadruped.xml"
leave_out = ["actuator", "geom contact", "joint range"]
posture = "stand"
```

`DynamicRobot` is one more `Robot`, so the IMU, the joint encoders, scripts and logs from chunks 2 to 4 work on it as they are. It takes joint torques. Joint targets need the actuators of 0.6.0.

## From Python, using it

```python
from thunderjaw import sim
from thunderjaw.core import Transform3
from thunderjaw.dynamics import ArticulatedBody, Inertia, Push, State, load_mjcf

walker = load_mjcf("quadruped.xml", leave_out=["actuator", "geom contact", "joint range"])
body, stand = walker.body, walker.postures["stand"]

now = body.look(stand)
now.pose("FL foot").translation, now.center_of_mass, now.jacobian("FL foot")  # places go by name
floor = [Push(f"{leg} foot", (0, 0, 6.9)) for leg in ("FL", "FR", "RL", "RR")]
base, torques = now.inverse_dynamics(pushes=floor)  # what standing takes

state = State(stand.pose, stand.positions, linear=(1, 0, 3), angular=(0, 2, 0))
state = body.step(state, dt=0.001, steps=600)  # thrown into the air

# an arm, built here
arm = ArticulatedBody("table")  # bolted down, because it has no inertia of its own
rod = Inertia.capsule(1.0, 0.03, 0.4).at(Transform3.from_translation(0, 0, 0.2))
arm.add("upper", rod, axis=(0, 1, 0), at=Transform3.from_translation(0, 0, 0.1), damping=0.1)
arm.add("lower", rod, axis=(0, 1, 0), onto="upper", at=Transform3.from_translation(0, 0, 0.4), damping=0.1)
arm.weld("hand", Inertia.box(0.2, (0.1, 0.1, 0.05)), onto="lower", at=Transform3.from_translation(0, 0, 0.45))

# a heavier trunk, as training wants
body.set_inertia("trunk", body.inertia("trunk") * 1.2)

# and in a simulation, with sensors on it
robot = simulation.add_robot("walker", sim.Dynamic("quadruped.xml", leave_out=[...], posture="stand"), start)
encoders = robot.mount("encoders", sim.JointEncoders(resolution=0.001, velocity_noise=0.01), hz=500)
robot.push(-20 * (robot.joints.positions - stand.positions) - 0.5 * robot.joints.velocities)
```

The robot files, the numbers and the errors are the same as in Rust. A body made by hand can be put into a simulation too.

## From Python, the bindings

Only two things differ from [chunk 1](01-core-types.md)'s patterns.

```rust
/// A robot as data. It may be changed at any time: what was looked at before stays as it was.
#[pyclass(frozen, module = "thunderjaw.dynamics")]
pub struct ArticulatedBody(Mutex<Arc<td::ArticulatedBody>>);

impl ArticulatedBody {
    fn change<R>(&self, f: impl FnOnce(&mut td::ArticulatedBody) -> td::Result<R>) -> PyResult<R> {
        f(Arc::make_mut(&mut lock(&self.0))).map_err(raise)
    }
}

/// A body in one state. It holds both, because Python has nothing to borrow with.
#[pyclass(frozen, module = "thunderjaw.dynamics")]
struct Snapshot { body: Arc<td::ArticulatedBody>, state: td::State, scratch: Mutex<Scratch> }
```

Links, joints and places go by their names in Python, and by a number or a `Site` in Rust, where a name would be looked up in every step.

## Questions the code raised

| \# | Question | In the sketch | The other way |
| --- | --- | --- | --- |
| D1 | How is URDF read? | Directly. This changes the design, which says through `urdf-rs`. That crate refuses five of the public files that we tried, four of them Unitree's. | Through `urdf-rs`, and those robots stay out until it is mended there. |
| D2 | How is MJCF read? | By `mjcf-rs`, with a strict check of our own before it. That settles whether it reads the subset we need. | Wholly by our own reader, which would be about 400 lines more. Or `mjcf-rs` alone, and what it drops is lost without a word. |
| D3 | What does a loader do with what it cannot read? | It lists all of it in one error, and `leave_out` names what may be missing. | A warning, and the robot moves differently from MuJoCo's. Or an error for the first thing only. |
| D4 | Does semi-implicit Euler stay, as decided on 19 December? | Yes. It gives MuJoCo's numbers exactly, contact in 0.6.0 is planned for it, and real joints have damping. But the energy gate cannot ask for conserved energy. It would ask that the energy is as in MuJoCo at the same step, and that its error halves when the step does. | The midpoint rule beside it, for twice the time and a thousandth of the energy error. MuJoCo has nothing to compare it with. |
| D5 | When does damping act? | With the speed after the step, as in MuJoCo's Euler. The design's text takes the speed before it. | Before the step. A damped joint then needs steps of 0.5 ms or less without rotor inertia, and MuJoCo has to be told to do the same. |
| D6 | Does the integrator sit behind a trait? | No. There is one, and it is a method of the body. | A trait from the start, as the design proposes, for the day when there is a second. |
| D7 | Is the floating base a joint? | No, the robot has it or not. All other joints have one freedom. A ball joint is refused, and nothing in the plan needs one. | A joint with six freedoms, as the design lists it. Several free bodies would then fit into one model. |
| D8 | What becomes of fixed joints? | The two parts become one link when the robot is built. The name of the part still finds its place. | They stay as joints without a freedom, and every step pays for them. Unitree's URDF of the Go2 has 29 of them beside its 12 joints. |
| D9 | Whom do you ask for a pose or a mass matrix? | A snapshot that is tied to its state. | The body, with results kept inside it. Then a call can answer for the state before. |
| D10 | How tight is the comparison with MuJoCo? | 10⁻⁹ m and rad over 1,000 steps, because 3 × 10⁻¹³ is what we get. It pins MuJoCo 4.2.0, its Euler, 1 ms, and contact, limits and actuators off. | 10⁻⁴ to 10⁻³, as was proposed earlier. A wrong rotor inertia could hide in that. |
| D11 | Where does the comparison run? | The script writes MuJoCo's runs to files, and a Rust test follows them on every build without MuJoCo. The nightly job runs the script itself. | In the nightly job only. |
| D12 | Is there a second reference beside MuJoCo? | No. The `featherstone` crate that the design names works in f32 only, and could not show more than the three algorithms show about one another. | It stays, for a check to about five digits. |
| D13 | Does a scenario hold the robot or the name of its file? | The name in the file that you write. Once loaded, the whole robot, so a log runs again without the file. | Always the name. Then a log from last month runs with today's robot. |
| D14 | Does a log keep the joints of a robot? | Yes, their true places, speeds and torques. It did not before, not even the pole of the cart-pole. | Only through joint encoders, if there are any. |

D1, D4, D5, D6, D7 and D12 change something in the design, and D4 touches the decision of 19 December.

## What was checked

Everything here compiles and runs, and every earlier test and example still passes: 226 tests in Rust and 23 scripts in Python.

- **MuJoCo, the stand-in quadruped:** in 100 random states, with a push on a foot, the mass matrix, the accelerations, the energies, the places and the Jacobian agree to 3 × 10⁻¹⁵. Free fall, a joint swing with damping and rotor inertia, and a tumble agree to 3 × 10⁻¹³ over 1,000 steps, and a pendulum to 3 × 10⁻¹⁵ over 5,000.
- **MuJoCo, public robots:** 19 robots from 24 files, among them Go1, Go2, A1, ANYmal C, G1, Panda, UR5, iiwa and Talos. Masses and accelerations agree to 10⁻¹³ or better. After 1,000 steps they are between 10⁻¹⁷ and 10⁻⁷ apart. The largest are robots with light legs and no damping, which is chaotic motion.
- **Physics without MuJoCo:** the period of a pendulum with a swing of 90° to six digits, the path of a thrown robot, momentum in a tumble, the energy that torques put in and damping takes out, and inertias of shapes against sums over random points.
- **Files:** 8 MJCF and 32 URDF files, and some made to be wrong. The same arm written in both formats moves the same.
- **Errors:** wrong sizes, NaN, infinite pushes and joints that move no mass. The state stays as it was.
- **Platforms:** the same bits on x86-64, on aarch64 in an emulator and on wasm32, in both number types, also for what `mjcf-rs` works out.

**Not checked.**

- The real quadruped. No model file of it was at hand, so the largest stable step is measured on the stand-in, which has 12 joints and weighs 2.8 kg. On that one 2 ms is safe. The number that counts comes with contact and actuators in [chunk 14](14-contact-and-actuators.md).
- Robots with more than 32 joints, and robots with closed loops, which are for after 1.0.0.
- Whether the app can play MuJoCo's kept runs. The files hold plain numbers so far, and it was decided on 21 December that the app plays them from 0.7.0.

**Changed in earlier chunks while writing this.**

- [Chunk 4](04-simulator-scenarios.md): the truth in a log has the joints of every robot that has some, see D14. Older logs from these sketches cannot be read any more.
- [Chunk 4](04-simulator-scenarios.md): a scenario can name a robot's file, see D13.
- [Chunk 2](02-simulator-world-and-robots.md): the comment on `Robot` spoke of the dynamic robot of 0.6.0. It is there from 0.5.0, and meets the ground from 0.6.0.

The source is in [`sketches/crates/thunderjaw-dynamics`](../../sketches/crates/thunderjaw-dynamics) and [`sketches/crates/thunderjaw-sim/src/robot/dynamic.rs`](../../sketches/crates/thunderjaw-sim/src/robot/dynamic.rs), with [`sketches/python/example_dynamics.py`](../../sketches/python/example_dynamics.py) and [`sketches/python/check_dynamics.py`](../../sketches/python/check_dynamics.py).
