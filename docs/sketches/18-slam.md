# Sketch 18: SLAM

_One of the [API sketches](README.md): indicative code for the planned API, not the crates themselves._

A robot that makes its own map also has to find out where on it it is. This chunk is `thunderjaw-slam` (0.10.0): SLAM for the first time in a place, and localisation for every time after that. Until now the simulator told the robot its pose.

Six drives of 69 m on average through offices, warehouses and halls that the robot has never seen. By its wheels alone it is 109 cm off on the way.

| What the robot has | The way on its map is off by | The same without closing loops | Off at the end, back where it was before |
| --- | --- | --- | --- |
| Lidar, wheels and IMU | 1.1 cm | 1.6 cm | 2.5 cm |
| The same, among 12 people | 2.0 cm | 2.3 cm | 3.0 cm |
| The same at 2 m/s, with a lidar that takes 100 ms to look around | 1.4 cm | 2.1 cm | 3.3 cm |
| A poor lidar: 5 m, 180 beams, 3 cm of noise | 7.8 cm | 10.1 cm | 2.7 cm |
| Lidar and wheels | 1.1 cm | 1.4 cm | 0.6 cm |
| Lidar and IMU | 3.8 cm | 14.9 cm | 2.6 cm |
| The lidar alone | 3.2 cm | 14.4 cm | 0.7 cm |

For the first two columns the whole way is laid onto the true one. While it drives, seen from where the map began, the robot is 5 cm off with all three sensors, because a small wrong turn near the start moves everything that is far away.

The Navigator of [chunk 12](12-navigation.md) can drive on this alone. With no pose and no map from the simulator, 11 of 11 robots crossed an unknown place and came back, and touched nothing. Of the 11 that trusted their wheels, none did.

We also ran it on four public recordings of real lidars, which come with Google's Cartographer. All four give clean maps.

| Recording | Way | Scans kept | Loops closed | Time for a scan |
| --- | --- | --- | --- | --- |
| A factory robot, with wheels | 118 m | 495 | 84 | 3 ms |
| A robot vacuum, with its lidar and nothing else | 255 m | 832 | 84 | 4 ms |
| A backpack in a museum, with an IMU and no wheels | 178 m | 570 | 9 | 18 ms |
| The same backpack, a longer walk | 422 m | 1,332 | 48 | 16 ms |

![Two maps drawn by the SLAM of this chunk. Left, the halls of a museum. Right, the rooms and corridors a robot vacuum drove through. Free floor is white, walls are black, and the way is a red line.](pictures/slam-real-maps.png)

The museum (422 m) and the floor that the robot vacuum cleaned (255 m), at different scales. White is free, black is a wall, grey has not been seen, and red is the way.

## In use

```rust
let slam = Slam2d { rig: Rig { lidar: eye, ..Default::default() }, ..Default::default() };
let mut survey = slam.start()?;

// Every reading as it comes: odometry, IMU, scans or clouds.
let news = slam.hear(&mut survey, &reading)?;
field.update(&survey.map().hopeful(), &news.changed);
let pose = survey.pose().to_spatial(0.0);
let order = navigator.step(&mut trip, &pose, &Around::new(&field).changed(&news.changed), dt)?;

// Another day, on the same map.
let place = Place::new(survey.map(), 0.3)?;
let mut tracked = localizer.start(&place, &Start::Search)?;
localizer.hear(&place, &mut tracked, &reading)?;
let at = localizer.located(&tracked); // nothing, until it has found the robot
```

## The pipeline (slam/slam2d.rs)

```rust
pub struct Slam2d<T: Float = f64> {
    pub rig: Rig<T>,
    pub icp: Icp<T>,       // lays each scan onto the walls of the scans that were kept last
    pub window: usize,     // 20, how many those are
    pub least: T,          // 0.5: the share of points that have to lie on walls, or ICP was led astray
    pub search: Search<T>, // for robots without wheels, and for when ICP was led astray
    pub every: T,          // 0.3 m, and
    pub every_turn: T,     // 0.3 rad: how far the robot goes before a scan is kept
    pub noise: T,          // 0.05 m, how far points are off the walls
    pub closing: Option<LoopClosure<T>>,
    pub solve: Solve<T>,
    pub map: MapSettings<T>,
    pub redraw: usize,     // 50, how many old scans are drawn anew with each new one
}

/// What a robot has seen, and where it was.
pub struct Survey<T: Float = f64> { graph: PoseGraph<T>, scans: Vec<FlatScan<T>>, /* ... */ }

pub struct News<T: Float = f64> {
    pub overlap: Option<T>,         // the share of the scan that lies on known walls
    pub lost: bool,                 // it fits nowhere, and there are no wheels to go by
    pub kept: Option<usize>,        // as this pose of the graph
    pub closed: Option<usize>,      // the robot was here before, at this older pose
    pub changed: Vec<Bounds<2, T>>, // where the map has changed
}

impl<T: Float> Slam2d<T> {
    pub fn start(&self) -> Result<Survey<T>>;
    pub fn start_at(&self, begin: Transform2<T>) -> Result<Survey<T>>; // chunk 20: put down at a known place
    pub fn hear<M: Measurement<T> + Clone>(&self, survey: &mut Survey<T>, reading: &Stamped<M>) -> Result<News<T>>;
}

// One scan, in short:
let (by, pace) = survey.pace.go_on(wheels, gyroscope, secs); // a first guess
let fit = icp.align(&scan.walls, &last_20, last * by)?;      // laid onto the walls
let pose = guess.plus(&pace.settle(&off, &held));            // both have a say
if moved_enough {
    graph.poses.push(pose);
    graph.edges.push(from_the_last_one);
    if let Some(edge) = closing.find(&graph, &scans, &driven, noise)? {
        graph.edges.push(edge);
        solve.run(&mut graph)?;
    }
}
```

A scan is laid onto the last 20 kept scans, taken together. The design lays it onto the map's distance field instead. We tried both, and scan onto scan as well: over the same drives without loops the last 20 scans were 1 to 4 cm off, and the distance field 2 to 154 cm. A map blurs its walls to a cell, and it keeps the mistakes it was drawn with.

When a closed loop moves the poses, the map no longer fits them. It is then drawn anew behind the shown one, 50 scans at a time, and swapped when it is done. `pose()` always belongs to the map that is shown, so a planner never sees one without the other.

## From what a sensor says to a flat look around (slam/rig.rs)

```rust
/// Where the sensors sit on a robot, and how to make a flat scan of what they say.
pub struct Rig<T: Float = f64> {
    pub lidar: Transform3<T>, // from the body to the lidar
    pub imu: Transform3<T>,
    pub height: T,            // m, of the body's origin above the floor
    pub level: Level<T>,
    pub to_scan: ToScan<T>,   // for a lidar with many rings, from chunk 16
    pub attitude: ComplementaryAttitude<T>, // which way the robot leans, from chunk 6
}

pub struct Level<T: Float = f64> {
    pub low: T,     // 0.05 m: a beam that ends lower than this has hit the floor
    pub reach: T,   // 30 m: a longer beam tells nothing
    pub nothing: T, // 5 m: this much is free along a beam that came back from nowhere
    pub normals: Normals<T>,
}

pub struct FlatScan<T: Float = f64> { pub walls: PointCloud<T>, pub open: Vec<Point2<T>> }
```

Each scan is straightened for how the robot moved while the lidar turned, and levelled for how it leaned, which is what a walking robot needs. A robot that speeds up seems to its IMU to lean back, so what the wheels say about that is taken out first.

The real recordings taught us `nothing`. Glass and black things send no light back, and a map that takes such beams to be free for 30 m has holes in its walls.

## Wheels and walls (slam/pace.rs)

```text
/// How a robot goes along from scan to scan: a small Kalman filter in which the wheels and the
/// walls each have a say, by how sure they are.
pub(crate) struct Pace<T: Float> { velocity: Twist2<T>, unsure: Matrix<T, 6, 6> }
```

The design takes the wheels for a first guess and then believes the walls. In an empty aisle with a crowd walking along, the walls are the people, and the map was dragged off by 40 cm. ICP already says how surely it holds each direction (`grip`, [chunk 16](16-point-clouds.md)), so now the surer one wins, in each direction by itself. Without wheels the robot is taken to go on as it went, and a scan that would need a sudden jump is not believed.

## Finding a scan without a first guess (slam/search.rs)

```rust
pub struct Search<T: Float = f64> {
    pub reach: T,   // 2 m to each side of the guess
    pub turn: T,    // 0.35 rad to each side, and pi looks all the way round
    pub spacing: T, // 0.1 m between points, so that a wall counts by its length
    pub least: T,   // 0.5: the share of a perfect fit below which nothing was found
    pub apart: T,   // 1 m: poses closer than this are one place
}

/// Walls as a scan would see them: brightest where a point was, and darker the further off.
pub struct Picture<T: Float = f64> { grid: Grid<2, T>, levels: Vec<Vec<u8>> }

impl<T: Float> Search<T> {
    pub fn find(&self, points: &[Point2<T>], on: &Picture<T>, guess: &Transform2<T>) -> Result<Option<Found<T>>>;
    /// The best pose, and then the best ones elsewhere, since many places look alike.
    pub fn places(&self, points: &[Point2<T>], on: &Picture<T>, guess: &Transform2<T>, share: T, most: usize) -> Result<Vec<Found<T>>>;
}

// Every level of the picture holds the brightest of 2 by 2 cells of the one before. So the sum of
// a scan on a coarse level is the most that any pose in that square can get, and most squares can
// be left out unseen. The most promising square comes first:
while let Some(square) = waiting.pop() {
    if square.is_one_pose() { return square }
    waiting.extend(square.four_quarters());
}
```

This is the correlative matcher that was decided on (A3), with the way of searching from Cartographer's paper. It finds exactly what trying every pose finds. A window of 1 m takes 1 to 2 ms, and a whole floor of 30 by 20 m, in every direction, about a second.

## Closing loops (slam/loop_closure.rs)

```rust
pub struct LoopClosure<T: Float = f64> {
    pub near: T,       // 2 m: how near an old pose has to be to show the same walls
    pub drift: T,      // 0.03: how far off the robot may be by now, as a share of its way
    pub search: Search<T>,
    pub rival: T,      // 0.9: if another place fits this well too, nobody can say which it is
    pub apart: T,      // 10 m along the way: what came since then is no return
    pub every: T,      // 1 m along the way, from one loop to the next
    pub around: usize, // 10 scans before and after the old one make the picture to look in
    pub icp: Icp<T>,
    pub least: T,      // 0.7: the share of points that have to lie on the old walls in the end
}
```

A false loop can ruin a map, and shelves look alike. With a window of 5 m, 24 to 40 of about 300 loops led to the wrong aisle. Now the window is half a metre, plus 3 % of the way since the last loop, and a loop is refused if the scan fits a second place nearly as well. After that none of about 850 loops led to a wrong aisle. With the poor lidar or among people, 3 of about 250 were still more than 25 cm wrong, and the graph outvoted them.

## The pose graph (slam/graph, slam/solve)

```rust
pub struct Graph<P, const N: usize, T: Float = f64> { pub poses: Vec<P>, pub edges: Vec<Edge<P, N, T>> }
pub type PoseGraph<T = f64> = Graph<Transform2<T>, 3, T>;  // in the plane
pub type PoseGraph3<T = f64> = Graph<Transform3<T>, 6, T>; // in space

pub struct Edge<P, const N: usize, T: Float = f64> {
    pub from: usize,
    pub to: usize,
    pub measured: P,                  // the step from one to the other
    pub information: Matrix<T, N, N>, // how sure it is
    pub doubted: bool,                // it may be plain wrong, as a closed loop may
}

pub struct Solve<T: Float = f64> {
    pub method: Method,
    pub steps: u32,   // 50 at most
    pub tolerance: T, // 1e-6
    pub doubt: T,     // 3 deviations: beyond this a doubted edge is believed less and less
}
pub enum Method { GaussNewton, LevenbergMarquardt }

impl<T: Float> Solve<T> {
    /// Moves the poses to where they agree best. If it fails, they stay as they were.
    pub fn run<P: Pose<N, T>, const N: usize>(&self, graph: &mut Graph<P, N, T>) -> Result<Solved<T>>;
}
```

The linear step at its heart is a sparse Cholesky of our own, 150 lines long. The design takes it from `nalgebra-sparse`, so we measured that too. On a graph of 10,000 poses and 64,000 edges:

| One step | Time |
| --- | --- |
| All of it with our own | 63 to 82 ms |
| Its parts with `nalgebra-sparse`: putting the matrix together, factoring, solving | 80 ms, 88 to 162 ms, 7 ms |
| All of it with GTSAM | 160 to 210 ms |

`nalgebra-sparse` also has no way to choose the order of the unknowns, and in the order they came it had no answer after 55 s. My own is quicker, works in blocks of whole poses, and leaves out a dependency and the `LinearSolver` trait.

## Finding a robot on a known map (slam/place.rs, slam/localize.rs)

```rust
/// A known map, made ready for finding a robot on it: a distance field, a picture, and where a
/// robot can be.
pub struct Place<T: Float = f64> { /* ... */ }
impl<T: Float> Place<T> { pub fn new(map: &OccupancyGrid<T>, radius: T) -> Result<Self>; }

pub struct Localizer<T: Float = f64> {
    pub rig: Rig<T>,
    pub filter: ParticleFilter<T>, // 500 guesses, from chunk 6
    pub beams: usize,              // 60 of each scan
    pub blur: T,                   // 0.1 m, how far a beam's end may be off a wall
    pub stray: T,                  // 0.1, the share of beams that end on what the map does not have
    pub trust: T,                  // 0.3, how much one beam counts
    pub search: Search<T>,
    pub least: T,                  // 0.7: with fewer beams that fit, the robot may be elsewhere
    // ...
}

pub enum Start<T: Float = f64> {
    Near(Transform2<T>, Matrix<T, 3, 3>), // a pose, and how sure that is
    Spread(usize),                        // nothing: this many guesses all over the map
    Search,                               // nothing: the first scan is searched for
}

pub struct Located<T: Float = f64> { pub pose: Transform2<T>, pub covariance: Matrix<T, 3, 3>, pub sure: T }
```

| Switched on | Found | After driving |
| --- | --- | --- |
| Somewhere on the map, and the first scan is searched for | 17 of 17 | 1 m on average, 8 m at most |
| Somewhere on the map, and 10,000 guesses are spread over it | 17 of 17 | 12 m, 52 m at most |
| With a pose that is wrong | 6 of 6 | 1 m, 7 m at most |
| The same among 12 people | 6 of 6 | 1 m, 7 m at most |

Once found, a robot is known to 3 cm, with cells of 5 cm. 100 guesses do that as well as 2,000. When five looks in a row do not fit, the whole map is searched again. A scan can fit two rooms that mirror each other, so a beam that would have had to pass through a wall counts against a place.

## From Python, using it

```text
from thunderjaw.slam import Localizer, Place, PoseGraph, Rig, Slam2d, Solve

slam = Slam2d(Rig(lidar=eye))
survey = slam.start()
for reading in simulation.run(0.02).readings_of(lidar, wheels, imu):
    news = slam.hear(survey, reading)
    field.update(survey.map.hopeful(), news.changed)
rover.drive(navigator.step(trip, survey.pose, field, 0.02, changed=news.changed))

states, box = survey.map.states()
plt.imshow(states, origin="lower", extent=box.T.ravel())
plt.plot(*survey.graph.poses[:, :2].T)     # rows of x, y and heading

place = Place(survey.map, radius=0.3)      # the next morning
localizer = Localizer(Rig(lidar=eye))
tracked = localizer.start(place)           # or near=pose, or spread=10_000
localizer.hear(place, tracked, reading)
found = localizer.located(tracked)         # None, or .pose, .covariance and .sure
guesses, weights = tracked.guesses         # to draw them

square = PoseGraph(poses)                  # a graph of your own
square.add(pairs, steps, information)
square.add([(3, 0)], [side], information, doubted=True)
Solve().run(square)
```

## From Python, the bindings

A survey is a thing with state, as in [chunk 1](01-core-types.md). Its map is a snapshot. The survey and Python share it, and it is copied only if a new scan comes while Python still holds it:

```rust
#[pyclass(frozen, module = "thunderjaw.slam")]
struct Survey(Mutex<ts::Survey>);

#[getter]
fn map(&self) -> OccupancyGrid { OccupancyGrid::of(lock(&self.0).map().clone()) } // an Arc
```

A graph takes and gives whole arrays: N by 3 in the plane, and N by 4 by 4 in space.

## Questions the code raised

| \# | Question | In the sketch | The other way |
| --- | --- | --- | --- |
| S1 | What is a scan laid onto? | The last 20 kept scans, 1 to 4 cm off without loops. | The map's distance field, as in the design: 2 to 154 cm off. |
| S2 | Who is right, the wheels or the walls? | The surer one, in each direction by itself. | The walls, as in the design. A crowd then dragged the map 40 cm. |
| S3 | Where does the sparse solver come from? | My own, 150 lines, and no trait around it. | `nalgebra-sparse` behind a trait, as in the design. It is slower, and someone else looks after it. |
| S4 | Is the graph only for the plane? | No. The same code takes poses in space, which 3D SLAM will need after 1.0.0. | Only the plane. That saves about 60 lines now. |
| S5 | When does the search without a guess run? | Also on every scan of a robot that has no wheels, which costs 4 ms more. | Only where the guess is poor, as in the design. The robot vacuum lost its way like that. |
| S6 | How is a robot found on a known map? | Its first scan is searched for on the whole map, and again whenever it is lost. | Guesses all over the map, and some random ones when the fit drops, as in the design. The first took 12 m instead of 1 m. |
| S7 | What keeps false loops out? | A window that grows with the way, no loop where two places fit, and a cost that lets the graph outvote one. | A fixed window, strict thresholds and that cost, as in the design. |
| S8 | When is the map drawn anew? | Behind the shown one, a part with each scan. | All at once, and the robot waits for it, longer with every metre it has driven. |
| S9 | What does a beam say that came back from nowhere? | That 5 m are free. | That everything up to the lidar's range is free. Behind glass that is wrong. |
| S10 | Is the map cut into parts? | No. Every kept scan is a pose of the graph, and all are solved together. | Submaps, as Cartographer has them. They should pay off for walks of many kilometres. |
| S11 | What does the crate take in? | Odometry, IMU, scans and clouds, and it flattens them itself. | Odometry and scans, as in the design, and each program flattens its own. |

S1, S2, S3, S5 and S6 change what the design says. S3 changes the dependency table too, and S5 widens a decision of yours (A3). S4, S7, S8, S9 and S11 add to it.

## What was checked

It all compiles, and 24 tests run on it. With the earlier chunks that makes 360 Rust tests and 34 Python scripts, and all pass.

- **Pose graphs** end with the same strain as GTSAM's to six digits, in the plane and in space, also with wrong loops in them. On the graph of 10,000 poses both put every pose in the same place to 0.02 mm, and f32 gives the same strain to six digits.
- **The search** finds a fit as good as trying every pose does.
- **The gate of 0.10.0** passes: 5 cm of error on the way with SLAM, and 109 cm with odometry alone.
- **Navigator, SLAM and map together** cross and come back in 11 of 11 places, 69 m each on average.
- **x86-64, ARM and WebAssembly** give the same numbers, bit for bit, for a drive with closed loops, a search on its map and a graph in space.

**Not checked.**

- How exact the maps of the real recordings are. They have straight walls and nothing twice, but there is nothing to measure them against. 6 of their 225 loops disagree with the rest, and the graph believes them less.
- A real lidar with rings, a real walking robot, and the outdoors. The cloud test runs in the simulator.
- A place that changes from one day to the next.
- One reading can take long: 60 ms when a loop closes in the simulator, 325 ms in the museum, and about a second for a search of a whole floor. A robot has to do that on a thread of its own.
- On a level floor the IMU still costs more than it gives: 5 cm on the way instead of 2.5. A tilt that is wrong by half a degree moves what the lidar sees by 4 mm.

**Changed in earlier chunks while writing this.**

- `Transform2` in core has all the methods that [chunk 1](01-core-types.md) gives it, the same as `Transform3`. Until now the code had only a few of them.
- `Icp` ([chunk 16](16-point-clouds.md)) takes anything that knows its nearest point, through a small trait `Surface`. A `CloudIndex` still works as before. We needed it to compare against the distance field.
- In Python, `readings_of` ([chunk 2](02-simulator-world-and-robots.md)) takes several sensors, and gives their readings in the order they came.

The source is in [`sketches/crates/thunderjaw-slam`](../../sketches/crates/thunderjaw-slam), with [`sketches/python/example_slam.py`](../../sketches/python/example_slam.py) and [`sketches/python/check_slam.py`](../../sketches/python/check_slam.py).

**Added on 25 December.** `Slam2d::start_at` begins from a known place, so that the maps of several robots lie on one another.
