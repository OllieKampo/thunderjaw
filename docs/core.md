# thunderjaw-core

Release 0.1.0. The crate holds types and no algorithms, but four of its parts carry mathematics that every other crate inherits. The data types have a section of their own, and so have free space and shapes. The traits of every crate are listed together below.

## Modules

Types only, with no algorithms. `PointCloud` and the other growable types need `alloc`; everything else works without it.

```text
math.rs          Float (the number every crate is generic over), vector and matrix aliases over nalgebra
angles.rs        Wrapping an angle, the turn between two, and Angles: which numbers of a vector are angles; filters and control both use it
transform.rs     Transform2, Transform3, and their small motions Twist2 and Twist3
frame.rs         FrameId, Stamped<V>, Framed<X> (a transform that knows its two frames), FrameTree (transform between any two named frames)
time.rs          Time, Duration (nanosecond counts)
noise.rs         Rng (seeded ChaCha8), Gaussian<N>: mean and covariance, also the filters' state; sampling helpers
data/
├── motion.rs    Odometry, VelocityCommand (forward, sideways, up, turn rate; shared by trackers, local planner and gym), Path
├── reading.rs   Reading: one reading of any sensor, and Measurement, the way back to its own type (0.2.0)
├── sensing.rs   ImuSample, ImuNoise, PositionFix, Detection, TrackedObject and TrackId, LaserScan, CameraIntrinsics, DepthImage, PointCloud, RangeBearing (0.3.0), Sighting (0.5.0)
├── joints.rs    JointState, JointCommand, FootContacts (0.6.0)
├── command.rs   Command, Action, ClockCommand and RobotId (0.2.0); here so link needs only core (decided)
├── telemetry.rs Telemetry, Activity, GroundTruth (0.11.0); here for the same reason
└── sharing.rs   Post, Claim, Tile: what robots tell each other, and Message, bytes of a program's own (0.11.0)
occupancy.rs     the Occupancy trait and CellState (free, occupied, unknown); under it, check.rs is the test kit for maps
shape.rs         Shape and Solid: the shapes that sim and dynamics share
grid.rs          Grid and Bounds: how space is cut into cells, and which cells a segment passes (cells_between, also for map updates); holds no data (0.4.0)
```

## Shared types and traits

The simulator and the algorithm crates never import each other, so everything they exchange is defined in `thunderjaw-core`. These types are plain data with public fields.

| Type | Holds | Produced by | Consumed by |
| --- | --- | --- | --- |
| `Transform2`, `Transform3` | A rigid transform, named for the step it takes | All | All |
| `Stamped<T>` | A value with its time and frame | All | All |
| `Odometry` | Pose and twist | `sim`, `slam` | `filters`, `control` |
| `ImuSample` | Angular velocity and linear acceleration | `sim` | `filters` |
| `ImuNoise` | How noisy a gyroscope or an accelerometer is | A robot's settings | `sim`, `filters` |
| `PositionFix` | A position with its covariance | `sim` | `filters` |
| `Detection` | A measured target position with its covariance | `sim`, `cloud` | `tracking` |
| `TrackedObject` | A followed target's id, position and velocity, with their covariance | `tracking` | `planning`, `nav` |
| `LaserScan` | Ranges at even angular steps | `sim` | `mapping`, `slam` |
| `Reading` | One reading of any sensor, or a list of numbers from one that `core` does not know (0.2.0) | `sim` | Logs, `link`, the app |
| `DepthImage` | The depth at each pixel, with the camera's `CameraIntrinsics` | `sim` | `cloud` |
| `RangeBearing` | Range and bearing to a known landmark, with their noise; the landmark's number, the range and the bearing may each be missing (0.3.0, decided 1 January 2027) | `sim` | `filters` |
| `Sighting` | A direction in space, with its noise; the distance and the speed toward or away may be missing (0.5.0, a proposal of 1 January 2027) | `sim` | `filters`, `tracking` |
| `PointCloud` | Points with optional normals, intensities and ages, and where the sensor was | `sim`, `cloud` | `cloud`, `mapping`, `slam` |
| `JointState` | Joint positions, velocities and efforts | `sim` | `control`, `gym` |
| `JointCommand` | Joint targets or torques | `control`, `gym` | `sim` |
| `FootContacts` | Which feet touch the ground, with each contact force (0.6.0) | `sim` | `dynamics`, `gym` |
| `VelocityCommand` | Forward speed, sideways speed, upward speed (zero for ground robots) and turn rate | `control`, `planning`, `nav`, `link` | `sim`, `gym` |
| `Command` | What one robot or the clock is told (0.2.0). A robot: a velocity or stop, and later a waypoint or a goal (0.4.0), thrusts (0.5.0), joints (0.6.0) or to explore (0.11.0) | The app's controls, scenario scripts, `link` | `sim`, a real robot's driver |
| `Telemetry`, `GroundTruth` | Pose, status and sensor data from one robot; true state apart (0.11.0) | `sim`, a real robot's driver | `link`, the app |
| `Path` | An ordered list of poses, with an optional speed at each | `planning` | `control` |
| `Shape`, `Solid` | A box, a ball, a post or a post with round ends, and where it is | Worlds, robots and model files | `sim`, `dynamics` |

**Decided (22 December 2026).** A transform is named for its step, so `world_to_body` is the step from the world to the body. Shared poses and positions are always 3D, and planar algorithms flatten them. `Occupancy` takes its dimension and number type as parameters. A `Path` can carry a speed at each pose. There is one `Gaussian<N>`, in `core`, and the filters use it. Frames are checked only in `Framed` and `FrameTree`, by an id hashed from the frame's name. `Command` can carry joint targets from 0.6.0. Python sees `f64` everywhere except the gym's `f32` arrays. nalgebra's own switch fixes one software maths library on every platform.

Six traits carry the connections between crates. Signatures are simplified.

```rust
// thunderjaw-core: free space, as the simulator knows it or as a map believes it.
// Implemented by the simulator's world and by every map type.
pub trait Occupancy<const D: usize, T: Float = f64> {
    fn is_free(&self, point: &Point<T, D>) -> bool;
    fn is_segment_free(&self, from: &Point<T, D>, to: &Point<T, D>) -> bool;
    // Four more queries, each with a default body, so simple maps need no new code
    // (decided 22 December 2026, and their names on 26 December 2026).
    fn state(&self, point: &Point<T, D>) -> CellState;  // Free, Occupied or Unknown
    fn clearance(&self, point: &Point<T, D>) -> Option<T>;  // distance to the nearest obstacle, where the map knows it
    fn first_hit(&self, from: &Point<T, D>, to: &Point<T, D>) -> Option<Point<T, D>>;  // where a segment is first blocked
    fn cost(&self, point: &Point<T, D>) -> T;  // extra cost of passing here for each metre, zero in open space
    // And one for robots with a width (decided 23 December 2026). It walks along the
    // segment by the clearance, unless a map can sweep a circle.
    fn is_sweep_free(&self, from: &Point<T, D>, to: &Point<T, D>, radius: T) -> bool;
}

// thunderjaw-filters: one model drives every filter.
// Decided 22 December 2026.
pub trait MotionModel<const N: usize, T: Float = f64> {
    const LINEAR: bool = false;  // KalmanFilter takes only linear models
    type Control;
    fn predict(&self, state: &Vector<T, N>, control: &Self::Control, dt: Duration) -> Vector<T, N>;
    fn angles(&self) -> Angles;  // which numbers are angles; none unless a model says so
    fn jacobian(&self, state: &Vector<T, N>, control: &Self::Control, dt: Duration)
        -> Matrix<T, N, N>;  // found by small steps unless a model writes it out
    fn process_noise(&self, state: &Vector<T, N>, control: &Self::Control, dt: Duration) -> Matrix<T, N, N>;
}

// thunderjaw-planning: every planner takes a budget and a stop signal, and reports how it ended
// with its path and its search statistics (decided 22 December 2026, and this shape
// on 23 December 2026).
pub trait Planner<const D: usize, T: Float = f64> {
    fn plan(&self, request: &Request<D, T>, world: &dyn Occupancy<D, T>, budget: &Budget) -> Outcome<D, T>;
    fn route(&self) -> Box<dyn Route<D, T> + Send>;  // what it keeps between two searches
}
pub trait Route<const D: usize, T: Float = f64> {
    fn replan(&mut self, request: &Request<D, T>, changed: &[Bounds<D, T>], world: &dyn Occupancy<D, T>, budget: &Budget)
        -> Outcome<D, T>;
}
// Request: start, goal, bounds and tolerance.
// Budget: how many nodes may be opened, and a stop function that is asked now and then.
// Outcome: a Plan, or a NoPlan that says why and holds the way toward the goal; both carry SearchStats.

// thunderjaw-control: keeps a robot on its path. The tracker holds settings only, and what changes
// on the way is in Following (decided 23 December 2026,
// in place of one Controller trait for every controller).
pub trait Tracker<T: Float = f64>: Send + Sync {
    fn step(&self, way: &mut Following<T>, pose: &Transform3<T>, dt: Duration) -> Result<VelocityCommand<T>>;
}

// thunderjaw-sim: the type holds a sensor's settings and nothing else. What it remembers is its State
// (decided 22 December 2026). Noise comes from the generator it is handed, and faults of its own will come from
// another one (0.3.0). `follow` is called after every step, and `sense` when a reading is due.
pub trait Sensor<T: Float = f64>: Send {
    type Output: Measurement<T>;
    type State: Default + Send;
    fn frame(&self) -> SensorFrame;
    fn validate(&self) -> Result<()>;
    fn start(&self, scene: &Scene<T>, noise: &mut Rng) -> Result<Self::State>;
    fn follow(&self, state: &mut Self::State, scene: &Scene<T>, noise: &mut Rng) -> Result<()>;
    fn sense(&self, state: &mut Self::State, scene: &Scene<T>, noise: &mut Rng) -> Result<Option<Self::Output>>;
}

// thunderjaw-gym
pub trait Env {
    fn sizes(&self) -> Sizes;
    fn limit(&self) -> u32; // steps in an attempt; the batch counts them
    fn reset(&mut self, seed: u64, observation: &mut [f32]) -> Result<()>;
    fn step(&mut self, action: &[f32], observation: &mut [f32]) -> Result<StepResult>; // reward, failed
}
```

**Decided (22 December 2026).** `Occupancy` answers four more questions, each with a default body so the simulator's world and simple maps need no new code: whether a point is free, occupied or unknown; the distance to the nearest obstacle, where the map knows it; where a segment is first blocked; and a cost. The Explorer uses the first, and planners that keep away from walls use the distance and the cost. A fifth question was decided on 23 December 2026: whether a round robot can go along a segment.

**Decided (26 December 2026).** The queries stay separate, with the names and signatures above, and their answers mean the following.

- **`is_free` and `state` can differ.** `is_free` says whether a planner may go there, and `state` says what the map knows. A hopeful view of a map lets a robot into unknown space and still calls it unknown.
- **No clearance means that the map cannot say how far.** It does not mean that the place is free or blocked, so a planner then asks `is_free`. The default gives none.
- **A cost is extra metres per metre.** A cost of 1 makes a metre count as two. It is never negative.
- **A map that wraps another passes on every question.** One that it forgets falls back to the default without a word, so a test asks a wrapper and what it wraps the same questions.

What a map gets that answers only the first two is under [free space](#free-space-and-shapes-occupancy-shape-solid).

**Decided (22 December 2026).** `Planner::plan` takes a budget and a stop signal and returns a typed outcome. The Navigator can then cap or stop any planner in one way, and can tell a found path from the best so far, a spent budget, a cancelled search, a blocked start, a blocked goal and no path. The types and their names were decided on 23 December 2026: the budget counts nodes and a time limit is one kind of stop, a search that is kept lives in a `Route` beside the planner, and planners take the world as `&dyn Occupancy`. Neither roadmaps nor improving a path in place needs a trait of its own, as decided the same day: a roadmap that has been built is a planner, and RRT\* goes on improving its path through its route.

The measurement model in `thunderjaw-filters` mirrors `MotionModel`.

## Numbers (`Float`)

Every type and algorithm is generic over one trait, `Float`, and `f64` is the default.

```rust
pub trait Float: nalgebra::RealField + Copy + Default + private::Sealed {
    fn lit(value: f64) -> Self;  // a constant written in the source, such as T::lit(0.5)
    fn to_f64(self) -> f64;
    fn larger(self, other: Self) -> Self;  // in place of max, which may return either zero
    fn smaller(self, other: Self) -> Self;
    const INFINITY: Self;  // what a sensor reports when nothing was hit
    const BITS: u32;  // binary digits: 24 or 53
}
```

- **Decided (26 December 2026).** Only `f32` and `f64` implement it. It can therefore gain a method without breaking anyone, and both types are tested everywhere. Opening it to other types later, such as dual numbers for exact derivatives, would break nobody.
- **Where the two types meet (decided 26 December 2026).** An algorithm stays in one type from start to end, and nothing converts on its own. Every shared type has a `cast`, used only at an edge: the simulator's world, which is always `f64`, the gym's `f32` arrays, the [frames sent to the app](app.md#how-an-app-is-built), and files and messages in another program's format.
- **nalgebra comes along (decided 26 December 2026).** The crate passes on the nalgebra it uses, as `thunderjaw_core::nalgebra`, so a user's own code has the version that our functions take.
- **The catch of a default type.** `Transform3::from_translation(2.0, 1.0, 0.5)` is `f64` with nothing said, but a bare `Transform3::identity()` does not compile until something fixes its type, so examples write `Transform3::<f64>::identity()`.

## The velocity command (`VelocityCommand`)

What a robot's body is asked to do. The path trackers, the dynamic window planner, the Navigator and the gym's walking task all speak it.

| Field | Unit | Positive |
| --- | --- | --- |
| `forward` | m/s | The way the robot faces |
| `sideways` | m/s | To the left |
| `up` | m/s | Up; zero for ground robots |
| `turn` | rad/s | Anticlockwise, seen from above |

- **Axes.** They turn with the robot and stay level, so `forward` is horizontal even when a quadrotor tilts or a walking robot leans.
- **Limits (decided 26 December 2026).** They belong to the robot, not to the command. Asked for more speed than it has, a robot shrinks all the speeds by the same share, so it keeps the curve and arrives later. A car whose steering cannot make the turn at any speed takes its tightest turn. How quickly the speeds may change is a limit of its own.
- **What the sender sees.** Nothing says that a command was slowed. It shows in the odometry.
- **How long it holds.** Until the next command. One that is not finite is refused, and the robot carries on with the one before.

## The shared data (`data/`)

Plain values with public fields, in the units, frames and orders of the [conventions](conventions.md). A type that holds a list needs `alloc`, and the others build without it.

- **Checks (decided 27 December 2026).** The fields are public, so a value that a program made may hold anything. `validate` says what is wrong with one: the part, the place in it, what is there and what is valid. A function that needs a sound value calls it first, and a stored value goes through it as it is read. It refuses a number that is not finite, a matrix that is no covariance, lists that do not have one entry for each point, pixel, pose or joint, and a noise, a sweep or a focal length that makes no sense.
- **Ranges (decided 27 December 2026).** A range is a distance from the shortest to the longest that the sensor can measure, or one of three values: infinity where nothing was hit, minus infinity where it was too near, and NaN where the reading was lost. Any other number is refused. Many drivers give 0 for a lost beam, and that would be a wall at the sensor. A depth image has no limits, so its depths only have to be above zero.
- **Scans.** A beam has an `angle`, positive anticlockwise from the sensor's x axis, and an `age`, how long before the scan's own time it was taken. The last beam is taken at that time.
- **Readings.** A log, a message or a robot with several sensors holds readings of different types in one list, and `Reading` is the type of such a list. `Measurement` gives each back as the type that it was. It is closed to other crates, and a sensor of your own gives one of the shared types or a list of numbers. New kinds join at the end, since a log and a message hold the place of a kind and not its name.
- **Cameras.** `ray` gives where something is that a pixel shows at a depth of one metre, in the camera's frame. A depth is measured along the camera's x axis and not along the ray, so a flat wall straight ahead has one depth.
- **To another frame.** `to_parent` moves a `Detection` with its covariance, and a `PointCloud` with its normals and the place it was seen from. It counts the pose as certain. A cloud goes by a matrix, which took a sixth less time than the quaternion for 100,000 points in `f64`, and a quarter less in `f32`.
- **Joints.** A `JointState` leaves its velocities or its efforts empty where they were not measured. A `JointCommand` can be matched without a last arm for the rest, so a driver that does not know a new kind does not compile.
- **Stored.** By the names of the fields. In a format that people can read, the three values of a range are the texts `"Infinity"`, `"-Infinity"` and `"NaN"`, as Protocol Buffers write them in JSON. JSON has no such numbers, and `serde_json` would make all three `null` without an error. TOML's own `inf` and `nan` are read as well. Where a part may be left out, a name that is not known is refused, for a misspelt one would count as left out.
- **Commands (0.2.0).** A `Command` is for one robot, named by its place in the scenario, or for the clock. A robot is told a velocity or to stop, and the clock to pause, to go on, to go ahead by some time, or how fast to run. **Decided (31 December 2026):** each release adds only the kinds that something in it obeys. A program that matches one needs an arm for the rest, which refuses what it does not know, so a new kind breaks nobody. That is unlike a `JointCommand`, which a motor's driver has to know in full. A log holds a kind by its place in the list, so new ones go at the end.
- **What comes later.** Methods that only one crate needs come with that crate: a path through places with its length and duration (0.4.0), picking points of a cloud (0.9.0), and a camera from its angle of view (0.9.0).

## Free space and shapes (`Occupancy`, `Shape`, `Solid`)

A map answers the first two questions of `Occupancy` itself. The other five have a default, which a map replaces where it knows better or can tell faster.

- **State, clearance and cost.** A place that is not free is occupied, the clearance is not known, and nowhere costs extra.
- **The first hit.** The way is halved 24 times, between the part that is free and the part that is not. That finds the place to within a ten-millionth of the way, for 26 questions. If the start is blocked, it is the start.
- **A robot with a width.** `is_sweep_free` asks for the centre line, and then walks along it. At each place the robot may go on by the clearance less its radius, for nothing is nearer than that. Next to a wall this would come to a standstill, so each step is longer than that by 1/50 of the radius (decided 27 December 2026).
- **What the longer step costs.** With *s* added to its steps, a robot of radius *r* can overlap an obstacle by *s*²/8*r* at the most, which is 1/20,000 of the radius: 0.015 mm for a robot 60 cm wide. A way that is wide enough is never refused. This was tried on a million ways past discs for the plane and for space, in both types, every other one within 2 mm of touching. None was refused with room to spare, and the most that a robot overlapped was 1/20,608 of its radius (space, `f64`, seed 1). Such narrow ways took 13 clearances each on average.
- **What makes no sense.** A place that is not finite is never free, and neither is a way to one. A radius that is not finite or below zero does not fit anywhere.
- **A test kit (0.2.0, decided 28 December 2026).** `OccupancyCheck` takes any map that answers `Occupancy`, asks it all seven questions and says which answers break the rules of the trait, such as a way that is called free through a place that is not. Thunderjaw's own maps are tested with it, and so can anyone's be.
- **How the kit works.** It needs no list of right answers, for each rule ties two answers together. It asks about places that are not finite, about 1,000 random places and 1,000 random ways, and about ways aimed through places that it found blocked. Every clearance and every width is then held against the nearest obstacle it found. The report has each broken rule once, how often it was broken, and an example with every digit.
- **What the kit lets pass.** Each answer may be wrong by the `slack` at the edge of an obstacle, a millionth of the size of the area unless it is set. So a disagreement counts only if it is still there four times as far to every side.
- **What the kit cannot find.** A map that is wrong everywhere in the same way, such as a metre off, contradicts nothing. Nor does a wrapper that forgets to pass on a question. An obstacle that no try meets is not checked.
- **How well it does.** It was tried on discs in the plane and balls in space, in `f32` and `f64`. It found nothing in 4,000 sound worlds, or in 4,000 whose every answer was wrong by up to 4 mm when the slack was as much. It found each of 40 mistakes with each of 100 seeds in all four, such as a clearance that is 1% too large or a way that is tested every half metre. On a world of 40, a run asked 24,000 to 35,000 questions. That took 7 to 11 ms, and 0.3 s at the most in a debug build (Intel Xeon, 2.3 GHz), most of it for the answers of the world itself.
- **Five rules for maps (0.2.0, decided 31 December 2026).** The way back is free if the way there is. A way of no length is free if its place is. A map may close a place where nothing is, but not open one that it knows to be occupied. A cost is finite where a planner may go. A map that knows its clearance does not refuse a robot that fits by it with 2% to spare, or a way along which it is over 1% of the way's length. To the clearance, any place that is not free is an obstacle, an unknown one included.
- **Pointers.** A reference, a `Box` and an `Arc` to a map pass on all seven questions, so one map can serve several planners.
- **Shapes.** A `Shape` is a box, a sphere, a cylinder or a capsule, centred on its own origin and upright along z. A `Solid` adds where it is. `block` stands a box on the floor, `extent` says how far a solid reaches along a direction, and `to_parent` places a part of a robot in the world. Sizes are whole and a capsule's height counts its round ends. MuJoCo's files hold half of a box's sides and of a cylinder's height, and for a capsule half of its straight part, so its height here is twice the sum of that and the radius. A new shape will be a breaking change: every solver then has to say what it does with it.
- **Limits.** The walk is only as good as the clearance: a map that gives too much lets a robot into a wall. A robot narrower than 1/10,000 of the way's length may overlap by more, for a millionth of the way is then added to each step. Without a clearance no robot with a width gets through, since "cannot say" must not become "free". Meshes and terrain are not shapes, and belong to the simulator.

## Rigid transforms (`Transform2`, `Transform3`, `Twist2`, `Twist3`)

A transform is a rotation and a translation: the pose of a body, or the change from one frame to another.

- **How it works.** `Transform2` holds an angle and a 2D vector. `Transform3` holds a unit quaternion and a 3D vector. Both offer compose, invert, apply to a point, and interpolate (slerp for the rotation, linear for the translation).
- **Small steps on a pose.** A twist is a small motion or a velocity, the straight part first. `exp` gives where a motion ends and `log` gives the motion back. `plus` adds a motion to a pose in the pose's own frame, `minus` gives the motion between two poses, and `adjoint` moves a twist or its covariance to the parent frame. ICP, scan matching, the pose graph and any filter with a pose in its state add their corrections with these.
- **Exact near zero.** The textbook form of `exp` divides `1 - cos(angle)` by the angle, which loses every digit of a small turn, in `f32` long before `f64`. Ours is written in the sine and cosine of half the angle, where nothing cancels. Over turns from 1e-30 rad to just under half a turn, `exp` and `log` stay within 16 roundings of a table summed from the matrix exponential in exact fractions, and `minus` keeps the digits of a small step far from the origin. Slerp follows the same path, for its usual form takes two `f32` rotations 1e-3 rad apart for one.
- **Stored.** With the `serde` feature on, each is written by the names of its fields, a rotation as x, y, z and w. A pose that these methods made comes back to the last bit, from a format whose reader is exact: TOML's is, and `serde_json`'s needs its `float_roundtrip` feature for `f64`. A rotation that was chained with nalgebra's own `*` has drifted from a length of 1, and is brought back to it. Reading refuses NaN, infinity and a rotation whose length is more than 2% off 1, brings one that is nearer to a length of 1, and wraps an angle.
- **Seen from above.** `to_planar` keeps the place on the floor and the heading, which is the way the x axis points from above. `to_spatial` goes back, level and at a given height.
- **Angles.** Helpers wrap an angle into (-π, π\] and take the shortest difference between two angles.
- **Limits.** A quaternion and its negative are the same rotation, so comparisons go through the rotation, not the raw numbers. Euler angles are offered for input and display only, by nalgebra. A nose that points straight up has no heading, and `to_planar` then gives an arbitrary one. A transform passes NaN on, and `is_finite` finds it.
- **Follows.** Solà, Deray and Atchuthan, "A micro Lie theory for state estimation in robotics" (2018); Barfoot, *State Estimation for Robotics* (2017).

## Frames and stamped values (`FrameId`, `Stamped`, `Framed`, `FrameTree`)

A transform can carry the two frames it joins, and every measurement carries its time and frame.

- **Names.** A `FrameId` is a frame's name as a number of 32 bits, so nothing is allocated and `world` is the same frame in every program, log and message. The number is the FNV-1a hash of the name in UTF-8. Two names can have the same one: among 100 names that happens once in about a million times, among 30,000 once in ten. A tree refuses the second.
- **Checks.** Plain transforms chain without one, which suits the inside of an algorithm. `Framed` and the tree check at run time that the frames fit (decided 22 December 2026). World-to-body followed by body-to-sensor is accepted, and the reverse order gives an error.
- **The frame tree (`FrameTree`).** It gives the transform between any two named frames, and joins in 0.1.0 as decided on 19 December 2026 (gap G15). Each frame hangs from one parent, and every chain ends at `world`, which cannot move. `add` hangs a new frame, `set` moves one with all that hangs from it, `between` gives the step between two, and `iter` lists them, parents first. Decided (26 December 2026): the tree holds only where each frame is now, with no history.
- **The way between two frames.** It goes up from each to the nearest frame that both hang from, and no further. The step between two sensors of a robot is then the same to the last bit wherever the robot is. By the world, an `f32` could lose 5 cm of it 100 km out.
- **What is refused.** A parent or a frame that is not in the tree, a frame that is placed already, a name whose number is taken, moving the world, and a pose that is not finite. The tree then stays as it was. The error gives a frame's number, for a number cannot be turned back into a name.
- **Stored.** A tree is a list of frames, each with its parent's name, its own and its pose in the parent. A parent comes before its children, so no loop can be read. What `add` refuses is refused here too, with the frame's name. A `FrameId` on its own is stored as its number.
- **Limits.** Each sensor holds its own mounting transform. The tree cannot place a late reading by itself: a scan that comes 50 ms late, from a robot turning at 1 rad/s, would put a wall 10 m away about 50 cm off. The [pose fusion](nav.md) gives the pose at the time of the reading, and the tree gives the mounting. A frame cannot be taken out of the tree or hung elsewhere. The tree needs `alloc`.
- **Follows.** RFC 9923, "The FNV Non-Cryptographic Hash Algorithm" (2026), sections 2 and 5.

## Time (`Time`, `Duration`)

Simulation time is a signed 64-bit count of nanoseconds, which covers about 292 years either way.

- **Why integers.** A fixed step added a million times lands on exactly the same instant on every machine, which floating-point seconds do not guarantee. Sensor rates divide the clock without drift, once each is rounded to a whole nanosecond.
- **At the end of the range** a sum stays where it is. It neither wraps round nor stops the program.
- **Seconds** are for equations, text files and Python. The nearest `f64` gives the nanosecond back for any time under 97 days, and the end of the range comes back as the end. A binary file holds the nanoseconds.
- **What is refused.** Seconds that are not finite or out of range: `try_from_secs` and a stored time give an error, and `from_secs`, for a length written in a program, panics.
- **Limits.** No crate reads the wall clock. Real-time pacing belongs to the app.

## Seeded noise (`Rng`, `Gaussian`)

Every random draw in Thunderjaw comes from a generator the caller hands in, so a seed fixes the whole run.

- **How it works.** `Rng` wraps one named generator, ChaCha8 from the `rand_chacha` crate, and no type of that crate shows. A scalar Gaussian is drawn directly. A `Gaussian` over several numbers is drawn as the mean plus a root of the covariance, by Cholesky's method, times a vector of unit normals.
- **Streams.** A child generator is derived from a parent seed and an index, so each sensor and each training environment owns a stream that does not depend on the order in which the others are stepped. **Decided (28 December 2026):** from 0.2.0 a child can also go by a name. A sensor then keeps its draws when another one is added before it or taken out. **Decided (31 December 2026):** the whole name goes into the child's key, as the table says, so two names never share a stream, and neither do a name and a number.
- **Decided (19 December 2026).** The generator is ChaCha8, fixed by name and never taken from `rand`'s default, because `rand` does not promise that its default generator stays the same between versions. ChaCha8's output is defined by a published algorithm, so a seed means the same run on every version and platform.
- **Decided (27 December 2026).** The draws are made from ChaCha8 by Thunderjaw's own code, as below, and not by `rand` and `rand_distr`, whose values may change in a minor release. The normal draw is a ziggurat, which was four times as fast in a trial as the method of Box and Muller. It hardly depends on the maths library, for 98.5% of its draws use none of its functions.
- **What is a covariance.** It is symmetric and gives no direction a negative variance, to within the rounding of an `f32` beside its largest variance, in both types. So a belief keeps being one when it changes its type, and in `f64` when it goes to another frame. In `f32` a frame far away costs digits, because the heading's variance turns into one of place, and may cancel most of what was there. One way, a belief whose place and turn have deviations of their own was never refused in 100,000 tries up to 1 km away. One whose place and turn vary together along a single line was, 4 times at 10 metres and 44 times at 1 km. There and back again, the first kind was refused 4 times at 10 metres and 8,081 times at 30 metres. A belief that goes that far belongs in `f64`. A direction may have no variance, such as sideways for wheels that cannot slide. Anything else, and any number that is not finite, is refused with the place that shows it, by `sample` and when a `Gaussian` is read from a file.
- **Limits.** The same seed gives the same result on the same build, and on every platform as the next section says. After 0.1.0 a change to a draw changes what every seed means, so it needs a decision and a line in the changelog.

How each draw is made. A test holds them to a second program, in Python, written from this section alone.

| Draw | How |
| --- | --- |
| Words | ChaCha with 8 rounds, a 64-bit block counter from 0 and a 64-bit stream number. A draw takes 64-bit words in order, each from 8 bytes, the lowest first |
| `new(seed)` | The key is the seed as 8 bytes, the lowest first, and then 24 zeros. The stream is 0 |
| `child(index)` | The key is the first 32 bytes of block 2^63 of the stream `index`, under the parent's key. The stream is 0 |
| `named(name)` | The numbers are the length of the name in bytes and then its UTF-8 bytes in pieces of 8, the lowest first, the last piece filled up with zeros. For each number in turn, the key becomes the first 32 bytes of block 2^63 + 1 of the stream with that number, under the key so far. The stream is 0 |
| `uniform` | The top 53 bits of a word, divided by 2^53. For `f32` the top 24, divided by 2^24 |
| `below(limit)` | The top 64 bits of the word times `limit`. If the low 64 bits are less than 2^64 modulo `limit`, a new word is taken |
| `happens(chance)` | A 53-bit `uniform` is less than the chance, in both types |
| `poisson(mean)` | The mean is cut into pieces of 500 and a last one of what is left. For each, 53-bit `uniform`s are multiplied until the product is at most exp(-piece), and all but the last are counted |
| `shuffle` | From the last item down to the second, each is swapped with the one at `below(its place + 1)`, where places count from 0 |
| `gaussian` | mean + deviation × a unit normal, which is drawn in `f64` and rounded to the type |
| `Gaussian::sample` | mean + root × a list of N unit normals, drawn in order. The root is below |

A unit normal comes from a ziggurat: 256 layers of equal area under exp(-x²/2), with layer 0 at the bottom, which holds the tail. `edge[i]` is how far layer `i` reaches: `edge[1]` is 3.654152885361009, up to `edge[256]`, which is 0. Layer 0 is flat up to `edge[1]`, and `edge[0]` is the area of a layer divided by the height at `edge[1]`.

1. Take a word. Bits 0 to 7 are the layer, and bit 8 is 1 for a negative number. Bits 11 to 63, divided by 2^53 and times `edge[layer]`, are x.
2. If x is less than `edge[layer + 1]`, it is the draw.
3. Otherwise, in layer 0, the draw is in the tail. Take a = -ln(1 - `uniform`) / `edge[1]` and then b = -ln(1 - `uniform`), again until 2b > a². The draw is `edge[1]` + a.
4. Otherwise, in another layer, take h + (H - h) × `uniform`, where h and H are the heights at `edge[layer]` and `edge[layer + 1]`. If that is less than exp(-x²/2), x is the draw. If not, start again.

The root of a covariance C of N numbers comes from Cholesky's method. Each column belongs to a number, and is zero until a step takes that number. What is left of C starts as C. ε is 2^-52 for `f64` and 2^-23 for `f32`, V is the largest variance in C, and L is 32 N ε V.

1. If C and its transpose differ by more than L anywhere, C is no covariance.
2. A number can be taken once, and only while the variance it has left is more than 8 N ε times its variance in C. Less than that counts as rounding.
3. A step takes the first number that can be taken and has at least 1/π of the most variance that any of them has left.
4. The column is that number's column of what is left, divided by the square root of the variance it has left, with 0 for the numbers taken before. If the square of the column is anywhere more than L above the variance left there, the number explains nothing: its column stays zero. Otherwise the column times its transpose is taken from what is left.
5. If more than L is left anywhere at the end, C is no covariance. If it is none in `f64`, all is done again with the ε of `f32`. If it is none then either, it is refused.

A number with little variance left is not taken while another has much, because its column is divided by the square root of that little, which blows up the rounding of all the others. That is what a turn into another frame leaves behind when a belief has variance in one direction only.

The step does not take the number that has the most, because two that are equal except for rounding would change places between `f32` and `f64`, and all the noise with them. Any such rule has a share where it changes its mind. It is 1/π of the most because halves and thirds are common in real covariances. A step that does fall there may take one number in `f32` and another in `f64`. Otherwise the two samples differ by what an `f32` cannot hold of the covariance, which is most where the covariance has next to no variance in some direction.

L is measured against the largest variance, for a number without any has a little once it was turned into another frame and back, and little may also mean below zero. The price is that an error in a small variance goes unnoticed if it is below L, which for three numbers in `f32` is a hundred-thousandth of the largest.

- **Follows.** Marsaglia and Tsang, "The Ziggurat Method for Generating Random Variables" (2000), sections 3 and 3.1, with the tail of Marsaglia (1964). Lemire, "Fast Random Integer Generation in an Interval" (2019), Algorithm 5. Knuth, *The Art of Computer Programming*, volume 2, sections 3.4.1 (Poisson) and 3.4.2 (Algorithm P, the shuffle). Bellare, Canetti and Krawczyk, "Pseudorandom functions revisited: the cascade construction and its concrete security" (1996), for names: it is sound where no input begins another, so the length goes first.

## The same result on every platform

The same source and the pinned toolchain give the same result on x86-64, aarch64 and wasm32. This covers every crate that computes, which is all but `link` (decided 22 and 26 December 2026). Rust leaves the precision of `sin`, `exp` and their kind open, so six rules keep the promise.

- **One maths library.** nalgebra is built with `libm-force`, so every function called on a `T: Float` comes from the `libm` crate on every target. parry3d has a switch of its own for the same.
- **No platform maths.** `x.sin()` on a plain `f64` goes to the platform's library. Clippy refuses it and its kind (`clippy.toml` lists them). Square roots and rounding are exact everywhere and stay allowed.
- **No `max` or `min` of floats (decided 26 December 2026).** Of zero and minus zero, Rust lets them return either: `max(0.0, -0.0)` gave -0 on x86-64 and 0 on aarch64, and an `atan2` after it turned that into a whole turn. `larger` and `smaller` on `Float` put minus zero first. Clippy refuses the others, those of nalgebra's `RealField` and `Matrix` included.
- **No fast matrix kernels.** nalgebra's `std` feature brings matrix products that choose their instructions by processor. No build of ours turns it on, and `just rules` checks that none does.
- **Stored results.** A test in `core` holds each maths function, the transforms, the random draws and the answers about free space to the bits they gave when they were stored, in both types.
- **Runs to compare (decided 28 December 2026).** CI plays two scenarios on every change, in `f32` and `f64`: [the route](../scenarios/route.toml) of the 0.2.0 gate, and [one that holds every robot, sensor and fault there is](../scenarios/everything.toml). A crate that computes brings a run of its own when it arrives. Each run gives three numbers: for where the robots are after every step, for what they ran into and for what the sensors read. They have to be the ones stored in the repository, so no system waits for another. Where one is not, CI keeps the log, and `just run --again` says at which step it parts from a good one. A NaN is compared as a NaN and not by its bits, which Rust leaves open.
- **Where they run.** On Linux on Intel and on ARM, on Windows and in WebAssembly for each change, and on macOS once a day. In WebAssembly that is every test of the crates and not only these (decided 1 January 2027), for a `usize` has 32 bits there. `just wasm` runs them in Node. Left out are those that need threads, files or a panic that is caught, and each says so.
- **A number that changes on purpose** is stored anew, and the changelog says that runs no longer match those of the release before.

What it costs, measured with the trial code on 26 December 2026. One run of each on an Intel Xeon at 2.1 GHz with Rust 1.101.0 and nalgebra 0.35.0, compared with each platform's own maths and the kernels on:

| Run | Platform's own | One library | Difference |
| --- | --- | --- | --- |
| A robot that maps a hall | 5.45 s | 5.18 s | 5% faster |
| Particle, error-state and attitude filters | 0.91 s | 0.97 s | 7% slower |
| Sampling planners and smoothing | 1.21 s | 1.01 s | 17% faster |
| The lab's searches | 1.36 s | 1.75 s | 29% slower |

The results differ in their last digits, so a search may also have taken a different route. With the kernels on and one maths library, eight runs gave exactly the results they give without them, so nothing there uses the kernels. They would matter for large matrices sized at run time: a product of 100 by 100 takes 243 µs without them and 36 µs with them.

- **Limits.** Cargo turns a feature on for the whole program. If a user's program turns on nalgebra's `std`, products from 6 by 6 up that are sized at run time may differ between machines. Matrices of a fixed size are not affected.
