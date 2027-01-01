# Sketch 14: Contact and actuators

_One of the [API sketches](README.md): indicative code for the planned API, not the crates themselves._

A robot of links now stands on something. It has solid parts, motors that give only what they can, and joints that end somewhere. It meets the floor, hills, walls and boxes. The simulator gains uneven ground, foot sensors and timed pushes, and there is inverse kinematics to pose a robot and leg odometry to tell how far it walked.

The hard solver lets nothing sink in on a floor, and 0.4 mm at most on hills, and the stand-in quadruped stands and trots with it at every step from 0.5 to 8 ms. The soft solver follows MuJoCo to 10⁻¹⁰ m and rad over 400 steps of landing, sliding and stumbling.

| Part | Lands in |
| --- | --- |
| Contact, hard solver, joint limits, dry friction | `thunderjaw-dynamics`, 0.6.0 |
| Soft solver, on MuJoCo's model | `thunderjaw-dynamics`, before 1.0.0, see H3 |
| `Motor`, joint targets, `Reach` | `thunderjaw-dynamics`, 0.6.0 |
| `LegOdometry` | `thunderjaw-dynamics`, 0.7.0 |
| Terrain, contact with the world, foot sensors, shoves | `thunderjaw-sim`, 0.6.0 |
| The Python side | 0.7.0 |

## In use

```rust
let walker = load::mjcf(path, &["own contact"])?; // its feet pass through one another
let stand = walker.postures[0].1.clone();
let mut machine = walker.machine();
machine.motors.fill(Motor::servo(60.0, 0.5, 5.0)); // N·m/rad, N·m per rad/s, and N·m at most

let hold = JointCommand::Targets { positions: stand.positions.clone(), feed_forward: None };
let (mut motion, mut scratch) = (Motion::new(stand), Scratch::default());
for _ in 0..1000 {
    machine.step(&mut motion, &hold, &[], &Floor::default(), Duration::from_millis(2), &mut scratch)?;
}
let up: f64 = motion.contacts.iter().map(|contact| contact.force.z).sum(); // its weight
```

This is the crate's new doc example. `leave_out` is down from three names to one, as [chunk 13](13-dynamics-without-contact.md) promised.

## The machine (machine.rs)

```rust
/// A body with its motors, and how it meets the world. All that stays as it is while the machine
/// moves, so that one serves thousands of `Motion`s.
pub struct Machine<T: Float = f64> {
    pub motors: Vec<Motor<T>>, // one for each joint
    pub contact: Arc<dyn ContactSolver<T>>,
    // the body
}

/// All that changes: the state, and what the next step has to know of the last one.
pub struct Motion<T: Float = f64> {
    pub state: State<T>,
    pub contacts: Vec<Contact<T>>, // where the last step touched something, or nearly did
    pub torques: Vec<T>,           // what each motor gave in it
    // what held each joint, and orders that some motor has yet to hear
}

impl<T: Float> Machine<T> {
    pub fn new(body: ArticulatedBody<T>) -> Self;
    pub fn body(&self) -> &ArticulatedBody<T>;
    pub fn change(&mut self, change: impl FnOnce(&mut ArticulatedBody<T>)); // for training on many versions
    /// One step. An error leaves the motion as it was.
    pub fn step(&self, motion: &mut Motion<T>, order: &JointCommand<T>, pushes: &[Push<T>],
        around: &dyn Surroundings<T>, dt: Duration, scratch: &mut Scratch<T>) -> Result<()>;
}
```

A step does five things, in this order:

1. The motors: what each one has heard, and what it can give.
2. Where everything goes if it meets nothing. This is [chunk 13](13-dynamics-without-contact.md)'s forward dynamics.
3. What is in the way: contacts, joints near their ends, and dry friction in joints.
4. The solver finds the impulses that keep the body from going there.
5. The state moves on, and the contacts are kept for the next step to start from.

A robot in the air skips the fourth, and then it costs what it did in [chunk 13](13-dynamics-without-contact.md).

## What a body meets (contact/)

```rust
/// What a body can meet. The simulator's world is one, and so is a flat `Floor`.
pub trait Surroundings<T: Float>: Sync {
    /// Tells every point where this solid comes within `reach` of something: one for a ball, and
    /// as many as it takes to stand on for anything else.
    fn meet(&self, part: &Solid<T>, reach: T, tell: &mut dyn FnMut(Meeting<T>));
}

pub struct Meeting<T: Float = f64> {
    pub solid: SolidId,
    pub point: Point3<T>,   // halfway between the two surfaces
    pub normal: Vector3<T>, // out of the solid, toward the body
    pub gap: T,             // m. Below zero is how deep the body has sunk in
    pub friction: Option<T>, // of this surface. `None` leaves it to the part of the body
}
```

The dynamics crate asks, and whoever has the world answers. It holds no walls, no boxes and no parry3d of its own. `Floor` is 40 lines and enough for training on flat ground.

A robot is covered with parts: boxes, balls, cylinders and capsules. They come from the MJCF file's geoms or from `body.cover(..)`. `feet()` are the furthest parts of the last links, or the ones that you name.

## The two solvers (contact/impulses.rs, contact/soft.rs)

```rust
/// Finds the impulses that keep a body out of the ground and its joints in their range.
pub trait ContactSolver<T: Float>: Debug + Send + Sync {
    /// How near a part has to come to be looked at.
    fn reach(&self) -> T;
    /// `impulses` holds those of the step before, and is to hold those of this one. The body moves
    /// on with them. `kept` is what its speed keeps, where that is not the same.
    fn solve(&self, problem: &Problem<T>, impulses: &mut [T], kept: &mut [T]);
}

/// What a solver settles together.
pub enum Block<T: Float = f64> {
    Contact { gap: T, friction: T }, // three rows: out of the surface, and two along it
    End { gap: T },                  // one row: a joint that nears the end of its range
    Dry { most: T },                 // one row: dry friction in a joint, up to this torque
}
```

Contacts, joint limits and dry friction go to the solver together, because each of them moves the others.

**Hard,** `Impulses`**.** At the end of a step nothing moves into anything, and friction holds as long as it can. The heart of it goes from block to block and mends one at a time:

```text
match *block {
    Block::Contact { gap, .. } | Block::End { gap } =>
        impulses[row] = (last + (asked(gap) - speed) / size).max(zero),
    Block::Dry { most } =>
        impulses[row] = (last - speed / size).max(-most * p.dt).min(most * p.dt),
}
```

It starts from the last step's answer, so a standing robot takes 2 or 3 rounds. What has sunk in, such as a robot that was put a little too low, comes out by moving its place and not its speed. Nothing jumps for having sunk in.

**Soft,** `Soft`**.** MuJoCo's model: the deeper a part has sunk in, the harder it is pushed back, and friction creeps a little. Its settings are MuJoCo's `solref`, `solimp` and `impratio` under names that say what they do.

|  | Hard | Soft |
| --- | --- | --- |
| Standing | 0.0 mm in | 0.9 mm in |
| Landing from 30 cm | 0.0 mm in | 14 to 19 mm in |
| Steps at which the quadruped trots, with 25 and 100 N·m/rad | all from 0.5 to 8 ms | all from 0.5 to 8 ms |
| Energy gained in a step when pushed into a box | under 10⁻⁶ J | 0.003 J |
| A box on a slope that it slides down | speeds up as in the textbook, to four digits | speeds up 1% too fast, as in MuJoCo, and up to 6% on hills |
| Compares with MuJoCo | over a short window | to 10⁻¹⁰ |

A step of 2 ms therefore stays, and has fourfold room. Standing takes 9.5 µs a step on the floor or among 200 boxes, 13 µs on a box and 30 µs on hills, with all 18 parts checked. MuJoCo takes 6 µs for the four feet alone on a floor, and we take 7.

## Motors (motor.rs)

```rust
pub struct Motor<T: Float = f64> {
    pub gains: Option<Gains<T>>, // how the driver holds a target. `None` if it only takes torques
    pub peak: T,    // the most that it ever gives, N·m or N
    pub stall: T,   // what it would give standing still, if the driver let it
    pub no_load: T, // rad/s, at which nothing is left. In between it falls in a straight line
    /// How long an order takes to reach it. Whole steps, so at least one if it is not zero.
    pub delay: Duration,
}

impl<T: Float> Motor<T> {
    pub fn servo(stiffness: T, damping: T, peak: T) -> Self;
    pub fn none() -> Self; // for a joint that nothing drives
    pub fn limit(&self, speed: T) -> T; // the most that it can give at this speed
}
```

A target is held with the place and the speed that the joint will have at the end of the step. Stiff gains then cannot make it swing: in a test a wheel is held ten thousand times as stiffly as an explicit controller could bear, and it settles. The torque still never exceeds the peak.

Dry friction and the range belong to the joint: `Joint::revolute("knee", axis).range(-2.5, -0.5).friction(0.1)`. The loader reads both, and MJCF's motor, position and general actuators.

## Inverse kinematics (reach.rs)

```rust
/// Damped least squares, with more damping whenever a step makes things worse.
pub struct Reach<T: Float = f64> { pub damping: T, pub tolerance: T, pub rounds: u32 }

pub enum Aim<T: Float = f64> {
    Point(Point3<T>),    // whichever way it is turned. Enough for a foot
    Pose(Transform3<T>), // as a gripper needs
}

impl<T: Float> Reach<T> {
    /// Moves the joints only. Of two answers, such as a knee forward or backward, it finds the
    /// one nearer to where it starts.
    pub fn solve(&self, body: &ArticulatedBody<T>, from: &State<T>, goals: &[(Site<T>, Aim<T>)],
        scratch: &mut Scratch<T>) -> Result<Reached<T>>; // positions, off, done, rounds
}
```

All four feet take 2 rounds for a crouch. An arm with six joints found 488 of 500 random poses from a start about 0.3 rad off in each joint, in 29 µs each. What it cannot reach is an answer and not an error: `done` is false, and the joints are as near as they get.

## Leg odometry (leg_odometry.rs)

```rust
/// A foot that stands stays where it is, so the body must have moved the other way.
pub struct LegOdometry<T: Float = f64> {
    pub threshold: T, // N, how hard a foot has to press to count as standing
    pub slip: T, pub encoder: T, pub gyro: T, // one standard deviation each
    pub push: [T; 2], // chunk 20: how fast it can change its pace while no foot stands, m/s² and rad/s²
}

impl<T: Float> LegOdometry<T> {
    pub fn step(&self, body: &ArticulatedBody<T>, walked: &mut Walked<T>, joints: &JointState<T>,
        feet: &FootContacts<T>, gyro: Option<Vector3<T>>, dt: Duration, scratch: &mut Scratch<T>)
        -> Result<Odometry<T>>;
}
```

It gives the same `Odometry` that wheels give, with a covariance that says which way it cannot tell. `PoseFusion` from [chunk 12](12-navigation.md) takes it unchanged. With an IMU and GPS, over 2 cm bumps and four seeds, the legs help this much:

| Off by, RMS | With the legs | Without them |
| --- | --- | --- |
| Speed | 0.011 to 0.014 m/s | 0.29 to 0.40 m/s |
| Place | 0.24 to 0.61 m | 0.82 to 1.27 m |
| Tilt | 0.08 to 0.28° | 0.49 to 0.69° |

A trot has two feet down, and a robot could turn about the line between them without either foot telling. So the gyro goes in as well.

## In the simulator

```rust
/// Uneven ground: heights on a square grid, with two flat triangles to each cell.
pub struct Terrain {
    pub heights: Vec<Vec<f64>>, // m. One row for each step along y
    pub cell: f64,              // m
    pub corner: [f64; 2],       // where the first height of the first row is
}

impl World {
    pub fn set_terrain(&mut self, terrain: Terrain) -> Result<()>;
    pub fn ground_at<T: Float>(&self, p: &Point2<T>) -> (T, Vector3<T>); // its height and its normal
    // and `pub friction: Option<f64>`, how well everything here grips
}

impl<T: Float> Surroundings<T> for World { /* floor, terrain and solids, through parry3d */ }

/// A push from outside that a robot has to live with: a kick, a gust, a hand.
pub struct Shove<T: Float = f64> {
    pub force: Vector3<T>, // N, along the world's axes
    pub time: Duration,
    pub on: Option<String>, // a link or a place. The middle of its body if left out
}
[world.terrain]
heights = [[0.0, 0.02], [0.01, 0.0]]
cell = 0.05

[[robots]]
name = "walker"
[robots.model.dynamic]
file = "quadruped.xml"
leave_out = ["own contact"]
posture = "stand"
gains = { stiffness = 60.0, damping = 0.5 } # where the file does not say
contact = { hard = {} }

[[script]]
time = 1.0
robot = "walker"
order = { push = { force = [0.0, 12.0, 0.0], time = 0.15, on = "trunk" } }
```

Rays, clearance and touch count the terrain too, so lidar sees hills. A foot that slides over the edge of two level triangles does not trip on it. A robot of links takes targets as well as torques, and after `Stop` its motors hold every joint where it is, if they have gains.

The world generator has a new place, `Field`, which is open country with bumps. `FootSwitches` gives `FootContacts`. A log holds the terrain and every shove, and runs again to the last bit.

## From Python, using it

```text
walker = load_mjcf("quadruped.xml", leave_out=["own contact"])
body, stand = walker.body, walker.postures["stand"]
machine = Machine(body, Motor((60.0, 0.5), peak=5.0))
motion = machine.step(Motion(stand), stand.positions, dt=0.002, steps=1000)
for touch in motion.contacts:
    print(body.parts[touch.part], touch.force)

# where the joints have to be for the feet to be 4 cm higher on the body
crouch = Reach().solve(body, level, {leg: place + [0, 0, 0.04] for leg, place in rest.items()})

# a world with bumps from an array, and a box
world = sim.World()
world.set_terrain(np.load("hill.npy"), cell=0.05, corner=(0.3, -2.0))
world.add(Shape.box((0.3, 3.0, 0.5)), Transform3.from_translation(1.6, 0, 0.2))
simulation = sim.Simulation(world, step=0.002, seed=1)
robot = simulation.add_robot("walker", machine, stand.pose, joints=list(stand.positions))
feet = robot.mount("feet", sim.FootSwitches(threshold=3.0), hz=250)
robot.hold(crouch.positions)
robot.shove((0, 12, 0), seconds=0.15, on="trunk")

# what the legs say, to be heard by the pose filter
moved = odometry.step(body, walked, joints.value, down.value, gyro, dt=1 / 250)

# the same in a scenario, with a check
scenario.set_terrain(bumps, cell=0.05)
scenario.add_robot("walker", sim.Dynamic("quadruped.xml", leave_out=["own contact"], gains=(60.0, 0.5)))
scenario.shove(1.0, "walker", (0, 12, 0), 0.15, on="trunk")
scenario.expect("stays on its feet", sim.collisions("walker"), at_most=0, when="always")
```

The example script does all of this in 0.8 s. The robot trots over the bumps, keeps its heading by its own pose filter, and stops at the box. It passes the check with a shove of 12 N and fails it with 30 N.

## From Python, the bindings

One thing differs from the earlier patterns. A step may take a world, and thousands of steps run without holding up other Python threads.

```rust
#[pyo3(signature = (motion, targets = None, *, dt, torques = None, steps = 1, world = None, pushes = vec![]))]
fn step(&self, py: Python<'_>, motion: &Motion, /* … */ world: Option<&World>, pushes: Vec<Push>) -> PyResult<Motion> {
    let world = world.map(World::copy); // cheap: the solids are shared
    let around: &dyn Surroundings<f64> = match &world { Some(world) => world, None => &Floor { friction: None } };
    py.detach(|| (0..steps).try_for_each(|_| self.0.step(&mut motion, &order, &pushes, around, dt, &mut scratch)))
        .map_err(raise)?;
    Ok(Motion(motion))
}
```

This is why `Surroundings` asks for `Sync`.

## Questions the code raised

| \# | Question | In the sketch | The other way |
| --- | --- | --- | --- |
| H1 | Who finds what a robot touches? | Dynamics asks through the `Surroundings` trait, and the simulator's `World` answers. The shapes move to core. Dynamics needs no parry3d, and has no `detect.rs` or `geom.rs`. | Dynamics has parry3d and its own copy of the walls and boxes, as the design plans. Then there are two worlds to keep equal. |
| H2 | How does a hard contact get out of what it has sunk into? | Its place is moved and its speed is not. | A little speed outward, as many game engines do, which makes robots hop. Or springs, as was proposed earlier, which let them sink in. |
| H3 | When does the soft solver come? | In 0.6.0 beside the hard one, with hard as the default. It is about 100 lines on the same rows, and it is what makes an exact comparison with MuJoCo possible. | Later, before 1.0.0. The release was left open on 21 December. |
| H4 | How are contacts compared with MuJoCo? | The soft solver has to follow it to 10⁻⁷ over 400 steps, on MuJoCo's runs kept as files. Hard contact is held against physics: slopes, weight, energy. | Over a short window only, as decided on 22 December. That was meant for the hard solver, and stays true for it. |
| H5 | Which friction counts between two things? | The surface's if it has one, else the robot part's. A world has one number. The trait already allows one for every surface, for the patches of 0.7.0. | The larger of the two, as in MuJoCo. A slippery floor then cannot be set without changing the robot. |
| H6 | Where does gearbox friction act? | On the joint, settled together with the contacts, so it can hold a joint still. | In the motor, taken off its torque last, as the design has it. A joint at rest then trembles or creeps. |
| H7 | What describes a motor? | Peak, stall torque and no-load speed, and its delay as a time. | Peak and no-load speed only, and the delay in steps, as the design has it. The slope then has to start at the peak, and a new step length changes the delay. |
| H8 | Where does the memory of the contacts live? | In a `Motion` beside the state. The `Machine` stays constant. | In the machine. Then each robot in training needs its own. |
| H9 | What does the loader say to things about contact that it does not read? | Contact between a robot's own parts, meshes that touch, `solref`, `solimp`, margins and twisting friction are all reported by name. `solref` and `solimp` can be set for a whole robot in `Soft`. | Silence. The Go1 then stood 1 mm lower than in MuJoCo, and that is how we found it. |
| H10 | What counts as a foot? | The furthest part of each last link, or the ones that you name. | Always named, and then no public file works without extra settings. |
| H11 | When has a robot of links collided? | When any part of it touches anything, except a foot on something that faces up. It counts once for as long as the touch lasts. This settles what the step reports. | Every touch, and scenarios sort them out. |
| H12 | Is an unreachable goal an error? | No. `Reach` gives the nearest it got, and how far off that is. | Yes. A script that aims 1 mm too far would then stop. |
| H13 | What do the legs give the pose filter? | A velocity with its covariance, as `Odometry`. They use the gyro too. | The planted feet correct velocity and position inside the filter, as the design says. The filter then needs three more numbers for every foot. |
| H14 | What is around a terrain? | The flat floor, with one more row of cells that leads down to it. A world has one terrain. | A cliff, or nothing at all. |
| H15 | What are hills to everything else? | A wheeled robot stays on the flat floor. A hill that rises above the lowest height that 2D planners look at is an obstacle to both. | Wheels follow the ground, which is a model of its own. |
| H16 | How is a push written in a script? | As `push`, beside the orders. It appears in the step's report and in the log. It is not an `Action`, so no controller can give one. | In a list of its own beside the script. |

H1, H3, H6, H7 and H13 change something in the design. H3 fills in a release that was left open, and H4 narrows the decision of 22 December.

## What was checked

Everything here compiles and runs, and every earlier test and example still passes: 258 tests in Rust and 25 scripts in Python.

- **MuJoCo, the stand-in quadruped:** landing, sliding, joints at their ends and dry friction with up to 13 contacts at once. The soft solver stays within 10⁻¹⁰ m and rad for 400 steps. Joint damping is off there, because MuJoCo leaves its own implicit damping out of the contact solve.
- **MuJoCo, public robots:** the A1, Go1 and Go2 load with their motors and stand for 3 s on their four feet. Go1's and Go2's joints are within 10⁻³ rad of MuJoCo's.
- **Textbooks:** boxes hold and slide on slopes, balls roll down at five sevenths, a thrown box stops after v² / 2μg, and what stands presses with its weight.
- **Hills and boxes:** boxes, balls, cylinders and capsules thrown on hills half a metre tall sink in by 0.4 mm at most and come to rest. Level terrain slides exactly as the flat floor does. The quadruped trots 1.26 m over 3 cm bumps in 5 s.
- **The 0.6.0 gate:** dropped, it settles and carries its weight. Pushed into a box with 60 N, it stops there, 0.0 mm deep.
- **Errors:** wrong sizes, NaN, targets without gains, unknown names, uneven terrain rows. The motion stays as it was.
- **Platforms:** the same bits on x86-64, on aarch64 in an emulator and on wasm32, in both number types and with both solvers.

**Not checked.**

- The real quadruped, and a trot against a real log. The gait here is open loop, so it drifts, and a sudden step of 2 cm can stop it.
- ANYmal C, Barkour and G1 load, but their files have no posture named `home`, so nobody stood them up. Cassie has ball joints and is refused.
- Robots that meet one another, or are bumped by moving people. The first is for after 1.0.0, and the second is settled with 0.9.0.
- Large parts on fine hills. A box of 40 cm on cells of 25 cm has up to 40 contacts, one or more for every triangle under it, and the time of a solve grows with the square of their number. Keeping only the few that carry it is not written.

**Changed in earlier chunks while writing this.**

- [Chunk 13](13-dynamics-without-contact.md): `set_joint` is now `change_joint`, which can set the range and the friction too. `DynamicRobot::new` takes a `Machine` and a `State`. A mass or a joint of a robot in use is changed through `Machine::change`.
- [Chunk 2](02-simulator-world-and-robots.md): `Shape`, `Solid` and `SolidId` live in core, and the simulator still offers them. A robot that slides along a wall counts as one collision, and no longer as a new one every centimetre.
- [Chunk 4](04-simulator-scenarios.md): a script holds an `Order`, which may be a push, and a log starts with the terrain and the friction. Older logs from these sketches cannot be read any more.

The source is in [`sketches/crates/thunderjaw-dynamics`](../../sketches/crates/thunderjaw-dynamics) and [`sketches/crates/thunderjaw-sim`](../../sketches/crates/thunderjaw-sim), with [`sketches/python/example_contact.py`](../../sketches/python/example_contact.py) and [`sketches/python/check_contact.py`](../../sketches/python/check_contact.py).

**Corrected on 25 December.** Between two strides of a fast trot no foot stands firmly for a moment, and leg odometry then counted nothing. On the trained trot it came out a third too short. It now goes on at the pace it had, and is 2 to 6 % off.
