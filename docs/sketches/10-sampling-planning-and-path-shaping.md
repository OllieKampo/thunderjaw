# Sketch 10: Sampling planning and path shaping

_One of the [API sketches](README.md): indicative code for the planned API, not the crates themselves._

This is the second half of `thunderjaw-planning`: three planners that scatter points instead of cutting space into cells, and the steps that turn any planner's path into one that a robot can drive. The interface is the one from [chunk 9](09-grid-planning.md).

The main finding is about the second part. Once a path is smoothed, it hardly matters which planner found it.

| Part | Lands in |
| --- | --- |
| `Rrt`, `RrtStar`, `Prm` and `Roadmap` | 0.4.0 |
| `Inflated`, which gives the robot its width | 0.4.0 |
| `Smooth` | 0.4.0 |
| `SpeedLimits`, the speed profile | 0.4.0, or a later 0.4.x |
| All of it from Python | 0.6.0 |

## In use

```rust
let request = Request::new([1.0, 1.0], [28.0, 18.0], Bounds::new([0.0, 0.0], [30.0, 20.0]));
let world = Inflated::new(&world, 0.3); // a round robot, 60 cm across
let limits = SpeedLimits::default();

let planner = ThetaStar { cell: 0.1, ..Default::default() };
let plan = planner.plan(&request, &world, &Budget::nodes(50_000))?;

let path = Smooth::default().path(&plan, &limits, &world); // curves in place of corners
let path = limits.along(&path, 0.0, 0.0);                  // a speed at every place
follow(path);
```

Every step takes any `Occupancy`, so the same lines work in the simulator, on a drawn map, and later on a map that a robot built itself. `ThetaStar` can be swapped for any of the six planners.

## Random trees (`sample/rrt.rs`, `sample/rrt_star.rs`)

`Rrt` finds some way soon, and not a short one. `RrtStar` keeps rearranging its tree, so its path gets shorter with every sample.

```rust
/// A tree that grows in random directions from the start until it reaches the goal. It finds
/// some way soon, and not a short one. LaValle (1998).
pub struct Rrt<T: Float = f64> {
    pub step: T, // m, the longest branch (1.0)
    /// The share of the branches that grow straight for the goal.
    pub toward_goal: T, // 0.1
    /// It gives up after drawing this many places.
    pub samples: u64, // 100_000
    pub seed: u64,
}

/// A tree that keeps rearranging itself, so that its path gets shorter with every sample.
/// Karaman and Frazzoli (2011), sampling only where a shorter path can lie, Gammell, Srinivasa
/// and Barfoot (2014).
pub struct RrtStar<T: Float = f64> {
    pub step: T, // m, how far a new branch may reach from the nearest place (2.0)
    /// Until it has a path, the share of the branches that grow straight for the robot.
    pub toward_start: T, // 0.1
    /// It is done after drawing this many places. A budget that ends earlier gives the best path
    /// so far.
    pub samples: u64, // 5000
    pub seed: u64,
}
```

The tree of `RrtStar` grows from the goal. Its route therefore keeps the tree while the robot drives, and goes on improving it:

```rust
/// Grown from the goal, so that it still holds when the robot has moved.
struct Tree<const D: usize, T: Float> {
    request: Request<D, T>,
    rng: Rng,
    drawn: u64,
    near: Near<D, T>,
    nodes: Vec<Node<T>>,
    start: Option<u32>, // the robot's place, once a branch has reached it
}

/// Adds a place by the cheapest way there is through its neighbours, and then sees which of
/// them had better go through it.
fn join(&mut self, place: Point<T, D>, /* ... */) -> Option<u32> {
    // ... `order` holds the neighbours, those with the shortest way to the goal first
    let (mut left, mut parent) = (T::INFINITY, None);
    for (least, far, node) in order {
        if least >= left { break } // no way is cheaper than it is long
        let cost = self.nodes[node as usize].left + way(&place, &self.near.points[node as usize], detail, world);
        if cost < left && sees(self, far, node) { (left, parent) = (cost, Some(node)) }
    }
    let parent = parent?;
    let new = /* add the place */;
    for (far, node) in near {
        // Looked up anew each time, because the one before may have taken this one along.
        let now = self.nodes[node as usize].left;
        if node == parent || left + far >= now { continue }
        let through = left + way(&place, &self.near.points[node as usize], detail, world);
        if through < now && sees(self, far, node) { self.hang(node, new, through) }
    }
    Some(new)
}
```

When the world changes, the route throws away only the branches that the change blocks, and draws that share of places again. A new goal starts a new tree.

`Plan` from [chunk 9](09-grid-planning.md) gains two fields for this:

```rust
pub struct Plan<const D: usize, T: Float = f64> {
    // points, cost, stats ...
    /// The request's. No later change to the path may leave it either.
    pub bounds: Bounds<D, T>,
    /// Why the search ended before it was done, if it did. The path is then the best so far.
    pub early: Option<Why>,
}
```

## Roadmaps (`sample/prm.rs`)

A roadmap is built once and then answers many searches. `Prm` holds the settings, and the `Roadmap` that it builds is itself a planner.

```rust
/// Scatters places, joins each to its neighbours, and searches the roads between them.
/// Kavraki, Švestka, Latombe and Overmars (1996).
pub struct Prm {
    pub samples: u32, // 2000
    pub seed: u64,
}

impl Prm {
    pub fn build<const D: usize, T: Float>(
        &self, bounds: &Bounds<D, T>, world: &dyn Occupancy<D, T>, budget: &Budget<'_>, watch: &mut dyn FnMut(Step<D, T>),
    ) -> (Roadmap<D, T>, Option<Why>);
}

impl<const D: usize, T: Float> Roadmap<D, T> {
    /// Closes the roads that a change has blocked, and opens those that are free again. No new
    /// roads are built.
    pub fn update(&mut self, changed: &[Bounds<D, T>], world: &dyn Occupancy<D, T>);
    /// Every open road, once, for drawing.
    pub fn roads(&self) -> impl Iterator<Item = [Point<T, D>; 2]>;
}

impl<const D: usize, T: Float> Planner<D, T> for Roadmap<D, T> { /* A* over the roads */ }
impl<const D: usize, T: Float> Planner<D, T> for Prm { /* builds, then searches */ }
```

The route of a `Prm` keeps its roadmap even for a new goal, and closes and opens roads as the world changes.

## Finding neighbours (`near.rs`)

All three planners ask for the nearest places so far. They use a k-d tree of our own, Bentley (1975), in 81 lines, which stays inside the crate. The design has kiddo here, so this is question S2.

## A robot with a width (`inflate.rs`)

A planner treats the robot as a point. `Inflated` wraps a world and makes every obstacle larger by the robot's radius, so that this is right.

```rust
/// The world as a round robot meets it: every obstacle is larger by the robot's radius, so the
/// robot itself can be planned as a point. It wraps anything that knows about free space.
pub struct Inflated<W, T: Float = f64> {
    pub world: W,
    pub radius: T, // m
    /// Room that the robot likes to have beyond its radius, and gives up where a way is narrower.
    pub margin: T,
    /// What a metre costs more where there is no such room at all. It fades out over the margin.
    pub price: T,
}

impl<W, T: Float> Inflated<W, T> {
    pub fn new(world: W, radius: T) -> Self;
    /// Keeps ways off the walls where there is room, without closing the narrow ones.
    pub fn shy(self, margin: T, price: T) -> Self;
}

impl<W: Occupancy<D, T>, const D: usize, T: Float> Occupancy<D, T> for Inflated<W, T> {
    fn is_free(&self, point: &Point<T, D>) -> bool { self.world.is_sweep_free(point, point, self.radius) }
    fn is_segment_free(&self, from: &Point<T, D>, to: &Point<T, D>) -> bool { self.world.is_sweep_free(from, to, self.radius) }
    // ... clearance, state and cost follow from the world's
}
```

It rests on one new method in core's `Occupancy`, which has a default so that no map has to write it:

```rust
/// Whether a round robot can go along a segment. The default walks along it by the clearance,
/// and says no where the map does not know that. A map that can sweep a circle, or a ball,
/// answers directly.
fn is_sweep_free(&self, from: &Point<T, D>, to: &Point<T, D>, radius: T) -> bool { /* ... */ }
```

The simulator's world sweeps the circle directly. In 2D that takes 5 µs instead of 10 µs, and it is why Theta\* now needs 29 to 110 ms where [chunk 9](09-grid-planning.md)'s stand-in took 57 to 413 ms.

## Smoothing (`smooth.rs`)

`Smooth` looks for the path that the robot drives quickest. It is not always the shortest one.

```rust
/// Makes a planner's path one that a robot drives quickly: short, with few turns, and a wide
/// curve at each. It changes the path at random, a little at a time, and keeps what is quicker
/// and still free. The shortcuts are those of Geraerts and Overmars (2007).
pub struct Smooth<T: Float = f64> {
    /// How many changes are tried.
    pub tries: u32, // 500
    pub seed: u64,
    /// How far before a turn its curve may begin at most, and how far after it end.
    pub curve: T, // m (2.0)
    pub spacing: T, // m, between the poses in a curve (0.05)
}

impl<T: Float> Smooth<T> {
    pub fn path<const D: usize>(&self, plan: &Plan<D, T>, limits: &SpeedLimits<T>, world: &dyn Occupancy<D, T>) -> Path<T>;
    /// The same for a robot that already moves along the first leg, at this speed (since chunk 12).
    pub fn path_from<const D: usize>(&self, moving: T, /* and the same */) -> Path<T>;
}
```

Each try does one of four things: it cuts a stretch short, moves a turn a little, makes one turn out of two, or drops a turn. Then it finds the largest free curve for each turn that changed, and keeps the result if the robot would arrive sooner.

```rust
let mut best = self.settle(&mut now, T::INFINITY, limits, world, true).unwrap();
for _ in 0..self.tries {
    let other = /* a shortcut, or a turn moved, merged or dropped */;
    if let Some(time) = self.settle(&mut other, best, limits, world, false) { (now, best) = (other, time) }
}

/// A Bézier curve of the fifth degree inside a turn. Its bend grows from nothing and fades to
/// nothing, so a robot never has to jerk its wheel, because three of its handles lie on each leg.
fn curve<const D: usize, T: Float>(turn: &Point<T, D>, before: &Vector<T, D>, after: &Vector<T, D>, size: T, parts: u32) -> Vec<Point<T, D>>;
```

The first version followed the design: shortcuts first, then a curve at each turn. It made paths shorter but not quicker. A shortest path touches the corners of the obstacles, so there is no room left inside its turns for a curve. That is question S1.

## Speeds along a path (`profile.rs`)

`SpeedLimits` says what a robot can do, and `along` gives every place on a path the fastest speed within that.

```rust
/// How fast a robot may go, speed up, slow down and turn.
pub struct SpeedLimits<T: Float = f64> {
    pub top: T,      // m/s (1.0)
    pub speed_up: T, // m/s² (0.5)
    pub slow_down: T, // 0.5
    pub sideways: T, // m/s², in a curve (0.5)
    pub turn: T,     // rad/s (1.5)
    /// How far a robot may be off a sharp turn. It decides how fast the turn is taken.
    pub off: T, // m (0.02)
    pub spacing: T, // m, between speeds (0.05)
}

/// The fastest way along a path within these limits, for a robot that has the speed `now` and
/// is to have `end` at the end. Where it is too fast already to slow down for what comes, the
/// first speed is lower than `now`.
pub fn along(&self, path: &Path<T>, now: T, end: T) -> Path<T> {
    // ... each turn gets a speed from the circle that fits it
    // Backward first, so that it can always slow down in time, and then forward.
    speeds[last] = speeds[last].min(end);
    for i in (0..last).rev() { speeds[i] = speeds[i].min(after(speeds[i + 1], self.slow_down, leg(i))) }
    speeds[0] = speeds[0].min(now);
    for i in 0..last { speeds[i + 1] = speeds[i + 1].min(after(speeds[i], self.speed_up, leg(i))) }
    // ...
}
```

The same limits go into `Smooth`, so the two agree on what is quick. Core's `Path` gained `through`, `length`, `duration` and `filled` for this.

## How they compare

On the ground, a grid planner followed by smoothing is the best choice. Once their paths are smoothed, all six planners end within 1 to 3.5 seconds of each other, and Theta\* and A\* never miss a door.

The race ran in 9 warehouses, 7 offices and 9 halls of 30 × 20 m, with 10 cm cells and a robot 60 cm across. The random planners had five seeds in each. Each cell reads warehouse / office / hall.

| Planner | Planning (ms, median) | Drive as planned (s, mean) | Drive after smoothing (s, mean) |
| --- | --- | --- | --- |
| A\* | 34 / 21 / 10 | 61.4 / 71.0 / 74.6 | 40.7 / 44.1 / 36.2 |
| Theta\* | 110 / 89 / 29 | 44.9 / 46.8 / 36.2 | 40.6 / 44.2 / 36.0 |
| D\* Lite | 33 / 23 / 12 | 66.0 / 78.1 / 81.6 | 40.9 / 44.1 / 36.3 |
| RRT | 2.4 / 29 / 1.1 | 81.4 / 109.1 / 72.8 | 42.7 / 46.8 / 36.8 |
| RRT\*, 5000 samples | 108 / 126 / 65 | 44.6 / 48.5 / 36.8 | 40.7 / 44.1 / 36.0 |
| PRM, 2000 samples | 100 / 98 / 121 | 45.3 / 49.9 / 37.2 | 40.6 / 43.4 / 36.1 |

Smoothing itself takes 5 to 32 ms. PRM found no way in 4 of its 35 office runs, because no place fell inside a door, so its office times leave those out. RRT\* with only 1000 samples failed in 6 of 35.

In the air RRT\* is the better choice: about as short as Theta\*, in a quarter of the time or less. This is a quadrotor 50 cm across in three offices, between 0.3 and 3 m above the floor:

| Planner | Planning (ms) | Length (m) |
| --- | --- | --- |
| A\*, 20 cm cells | 67 | 37.2 |
| A\*, 10 cm cells | 724 | 37.2 |
| Theta\*, 20 cm cells | 188 | 34.3 |
| RRT | 3 | 50.4 |
| RRT\*, 1000 samples | 11 | 35.4 |
| RRT\*, 5000 samples | 41 | 34.9 |
| PRM, 2000 samples | 50 | 35.5 |

A wish for room (`shy`) costs time in RRT\*, three to eight times as much, because the price has to be added up along every branch.

## From Python, using it

This runs as it stands, with the output as comments.

```python
import numpy as np

from thunderjaw.planning import (
    AStar, CellMap, DStarLite, Inflated, Prm, Roadmap, Rrt, RrtStar, Smooth, SpeedLimits, ThetaStar,
)
from thunderjaw.sim import generate_office

office, start, goal = generate_office(rooms=(4, 3), size=(30.0, 20.0), seed=1)
everywhere = [(0, 0), (30, 20)]
world = Inflated(office, radius=0.3, margin=0.1)  # a round robot that likes 10 cm of room
robot = SpeedLimits(top=1.0, speed_up=0.5, slow_down=0.5)

planners = [AStar(cell=0.1), ThetaStar(cell=0.1), DStarLite(cell=0.1), Rrt(seed=1), RrtStar(seed=1), Prm(seed=1)]
for planner in planners:
    plan = planner.plan(world, start, goal, bounds=everywhere)
    before = robot.along(plan.path())
    after = robot.along(Smooth().path(plan, robot, world))
    print(f"{type(planner).__name__:10} {before.length:5.1f} m in {before.duration:5.1f} s, smoothed {after.length:.1f} m in {after.duration:.1f} s")
# AStar       47.6 m in  81.2 s, smoothed 46.0 m in 50.1 s
# ThetaStar   45.9 m in  55.6 s, smoothed 46.6 m in 52.2 s
# DStarLite   47.6 m in  73.9 s, smoothed 46.4 m in 51.1 s
# Rrt         71.5 m in 141.3 s, smoothed 57.6 m in 60.2 s
# RrtStar     57.4 m in  71.1 s, smoothed 56.3 m in 59.7 s
# Prm         48.2 m in  64.4 s, smoothed 46.3 m in 50.3 s

# What a tracker gets: a place, a heading and a speed every 5 cm at most.
print(after.positions.shape, after.yaws.shape, f"{after.speeds.max():.2f} m/s at most")
# (1101, 3) (1101,) 1.00 m/s at most

# RRT* can be stopped whenever somebody needs an answer, and goes on from there.
route = RrtStar(samples=4000, seed=2).route()
while True:
    plan = route.replan(world, start, goal, bounds=everywhere, nodes=1000)
    print(f"RRT*: {plan.length:.2f} m so far" if plan else "RRT*: nothing yet")
    if plan and plan.early is None:
        break
# nothing yet, then 47.70 m, 47.22 m and 47.22 m so far

# One roadmap for many robots.
roads = Roadmap(Prm(samples=3000), world, everywhere)
ways = [roads.plan(world, start, place, bounds=everywhere) for place in [(3.0, 3.0), (14.0, 17.0), (27.0, 3.0)]]
print(f"{len(roads)} places, {len(roads.roads)} roads:", ", ".join(f"{way.length:.1f} m" if way else way.why for way in ways))
# 2436 places, 40948 roads: 3.1 m, 23.1 m, 36.5 m

# A drawn map, with a door that is too narrow for a wide robot.
room = np.zeros((60, 80), bool)
room[:, 40] = True
room[8:14, 40] = room[45:57, 40] = False  # 0.6 m and 1.2 m
for radius in (0.25, 0.35):
    plan = AStar(cell=0.05).plan(Inflated(CellMap(room), radius), (2, 1), (6, 1))
    print(f"radius {radius} m: {plan.length:.1f} m")
# radius 0.25 m: 4.1 m
# radius 0.35 m: 9.7 m
```

With seed 1, `RrtStar` took another corridor and stayed 10 m longer. Smoothing hardly ever moves a path into another corridor, so the choice of planner still decides which way round a robot goes.

## From Python, the bindings

Three things differ from the bindings of [chunk 9](09-grid-planning.md).

- `Inflated` is accepted wherever a world is. Python has no generic types, so the binding copies the world and wraps the copy just before the search.
- `Roadmap` hides whether it is 2D or 3D. The bounds decide that when it is built, and `roads` comes back as an N × 2 × D array, ready to draw.
- `Path` from core is in Python now, because `Smooth` and `SpeedLimits` return it. It was planned for [chunk 11](11-control-and-two-plants.md).

<!-- -->

```rust
/// A copy of a world as it is now, so nobody has to wait for a search, and nothing moves under it.
struct Seen { map: Map, inflated: Option<[f64; 3]> }
enum Map { Cells(Cells), Solid(thunderjaw_sim::World) }

#[pymethods]
impl Smooth {
    /// The world is the one that the plan was made in.
    fn path(&self, py: Python<'_>, plan: &Plan, limits: &SpeedLimits, world: &Bound<'_, PyAny>) -> PyResult<Path> {
        let world = Seen::new(world)?;
        // ... in 2D or 3D, as the plan is
        let (plan, world) = (plan.back::<2>(), world.occupancy::<2>()?);
        Ok(Path(py.detach(|| self.0.path(&plan, &limits.0, &*world)))) // other Python threads go on
    }
}
```

## Questions the code raised

All twelve are proposals. S1 and S2 differ from what the design says today, and S3 adds a method to the `Occupancy` trait that was agreed in [chunk 1](01-core-types.md).

| \# | Question | In the sketch | The other way |
| --- | --- | --- | --- |
| S1 | What does smoothing aim for? | The quickest path to drive, for a given `SpeedLimits`. An A\* path in a warehouse goes from 61 s to 41 s. | Shortcuts and then a fitted curve, as in the design. That gave shorter paths which took just as long to drive. |
| S2 | Where do nearest places come from in planning? | An index of our own, 81 lines. It takes 6.1 µs where kiddo takes 3.4 µs, out of about 20 µs for a whole RRT\* sample. | kiddo, as in the design. It returns an error when more than 32 places share one coordinate, adds 19 crates, and shows its number traits in our signatures. It stays the choice for point clouds, where its speed counts. |
| S3 | How does a map answer for a wide robot? | A new method `is_sweep_free` on `Occupancy`, with a default that uses the clearance. | No new method. Every line is then walked in small steps, which takes twice as long. |
| S4 | Is the inflated map worked out ahead? | No, each question is answered as it comes. | Yes, as a second map. Searches get faster, and every change has to be spread into it. |
| S5 | How does a robot keep off the walls? | A wish, `margin` and `price`, which gives way in a narrow door. Off by default. | Only a larger radius, which closes narrow doors. |
| S6 | How does RRT\* go on improving a path? | Through its route. The tree grows from the goal, so it stays useful while the robot drives, and `early` marks a path that was cut short. | A separate trait for planners that improve in place. |
| S7 | Where does RRT\* sample once it has a path? | Only where a shorter path can lie, Gammell and others (2014). | Everywhere, as in the paper of 2011. Most samples then change nothing. |
| S8 | What is a roadmap? | A planner itself, which `Prm` builds and its route keeps up to date. | A separate trait for roadmaps, with its own way to search. |
| S9 | How many neighbours are looked at? | The number follows from the number of places, by the rule in Karaman and Frazzoli. | A setting, which someone has to tune. |
| S10 | What if the samples run out? | The outcome is `Why::Budget`, because a random planner cannot know that there is no way. | `NoPath`, which would be wrong in 4 of 35 office runs with PRM. |
| S11 | How is a sharp turn driven? | On a circle that leaves the corner by 2 cm at most. | By stopping, turning on the spot and starting again. |
| S12 | When does `Path` get its length, its duration and its Python class? | Now, because smoothing and speeds need them. | With path tracking in [chunk 11](11-control-and-two-plants.md). |

S6 and S8 also answer an item on the 0.4.0 "To settle" line: roadmaps and improving in place need no extra traits.

## What was checked

Everything compiles, all tests pass, 14 of them new, and every Python example so far still runs.

- **Against the true shortest way.** In 60 random worlds of boxes, where the shortest way can be worked out exactly, RRT\* came within 2.3% with 500 samples, 1.1% with 2000 and 0.3% with 8000. PRM came within 5.5%, 1.8% and 0.9%. RRT was 41% longer, and 6% after smoothing.
- **Sweeps.** 80,000 random sweeps in 2D and 3D agree with walking along the line in small steps.
- **Smoothing.** On small random maps a smoothed path takes 62% of the time in 2D and 50% in 3D. Every one is free, stays inside the bounds, and keeps its start and goal. NumPy confirms the distance to the walls for 60 of them.
- **Speeds.** They match the closed formulas for a straight line and for circles, and a numeric integration along a wave. Every speed is held by one of the limits, so none could be higher.
- **Roadmaps.** 60 searches are never longer than the ones that SciPy's Dijkstra finds over the same roads.
- **Same result everywhere.** x86-64, 64-bit ARM (emulated) and WebAssembly give identical paths, in `f64` and in `f32`.

**Not checked.**

- No robot has driven these paths yet. That comes with path tracking in [chunk 11](11-control-and-two-plants.md).
- The heading at the start is ignored, so a path may begin with a turn on the spot.
- A car's smallest turning circle is not guaranteed, because a turn with no room for a curve stays sharp.
- Without a `margin`, a path passes corners at exactly the robot's radius.

**Changed in earlier chunks while writing this.**

- Core: `Occupancy::is_sweep_free`, `Bounds::distance` and `may_meet`, `Grid::cells_in`, and four methods on `Path`.
- Simulator: `World` sweeps circles and balls itself.
- Planning: `Plan` has `bounds` and `early`, and `CellMap` now answers `clearance`.

**Added on 25 December.** When a change cuts the start off from the tree of RRT\*, the start is first joined to what is left of the tree. If it sees nothing of it, the tree grows on by half of its samples. Before, it could give up although there was a way.
