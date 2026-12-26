# Sketch 9: Grid planning

_One of the [API sketches](README.md): indicative code for the planned API, not the crates themselves._

This is the first half of `thunderjaw-planning`: the interface that every planner shares, and the three planners that search on a grid of cells. The sampling planners and the path shaping follow in [chunk 10](10-sampling-planning-and-path-shaping.md).

| Part | Lands in |
| --- | --- |
| `Planner`, `Request`, `Budget`, `Plan` and the rest of the interface | 0.4.0 |
| `AStar`, `ThetaStar` and `DStarLite` in the plane | 0.4.0 |
| `CellMap`, and `Grid` and `Bounds` in `thunderjaw-core` | 0.4.0 |
| The same planners in 3D | 0.5.0 |
| All of it from Python | 0.6.0 |

## In use

A request says where to go, a planner holds the settings, and a budget says how long it may take. The world is anything that implements `Occupancy`: the simulator, a drawn map, and later the robot's own map.

```rust
let request = Request::new([1.0, 1.0], [28.0, 18.0], Bounds::new([0.0, 0.0], [30.0, 20.0]));
let planner = ThetaStar { cell: 0.1, ..Default::default() };

match planner.plan(&request, &world, &Budget::nodes(50_000)) {
    Ok(plan) => follow(plan.path()),
    Err(no) => println!("{no}"), // "the goal is blocked, after 0 nodes"
}
```

Points with three numbers in place of two plan in 3D, with the same planners.

## What every planner shares (`plan.rs`)

```rust
pub struct Request<const D: usize, T: Float = f64> {
    pub start: Point<T, D>,
    pub goal: Point<T, D>,
    /// No path leaves this box. Without it a search for a goal that is walled in would never end.
    pub bounds: Bounds<D, T>,
    /// How near the goal is near enough, in metres. With zero a path ends exactly on it.
    pub tolerance: T,
}

/// How long a search may take.
pub struct Budget<'a> {
    /// How many nodes may be opened. This limit gives the same answer on every machine.
    pub nodes: u64,
    /// Asked every now and then while the search runs. It ends when the answer is `true`.
    pub stop: &'a dyn Fn() -> bool,
}

/// A `stop` that says so once this much time has passed. Not for browsers, which have a clock of
/// their own.
pub fn after(limit: Duration) -> impl Fn() -> bool { /* ... */ }

/// What a search came to: a way to the goal, or why there is none.
pub type Outcome<const D: usize, T> = Result<Plan<D, T>, NoPlan<D, T>>;

pub struct Plan<const D: usize, T: Float = f64> {
    /// The start, every place where the way turns, and the goal.
    pub points: Vec<Point<T, D>>,
    pub length: T, // m
    /// The length, plus what the world's `cost` added to it. This is what was kept small.
    pub cost: T,
    pub stats: SearchStats,
}

pub struct NoPlan<const D: usize, T: Float = f64> {
    pub why: Why,
    /// The way to the place nearest to the goal that was found, if the search began at the start.
    pub toward: Option<Plan<D, T>>,
    pub stats: SearchStats,
}

pub enum Why {
    /// Everywhere that can be reached was searched.
    NoPath,
    /// Something stands on it, or it is outside the bounds.
    StartBlocked,
    GoalBlocked,
    /// The budget's nodes are used up.
    Budget,
    /// The budget's `stop` said so.
    Stopped,
    /// The cell size is not above zero, or the bounds hold too many cells of that size.
    CellSize,
}

/// What a search took. There is no time in it, so the same search gives the same numbers anywhere.
pub struct SearchStats {
    /// Nodes taken up and looked around from.
    pub opened: u64,
    /// Questions put to the world, about points and segments together.
    pub asked: u64,
}

impl<const D: usize, T: Float> Plan<D, T> {
    /// For a path tracker: a pose at every turn, facing the next one. In 2D it lies on the floor.
    pub fn path(&self) -> Path<T> { /* ... */ }
}
```

A drive button that is let go, a time limit and a new goal are all the same thing to a planner: a `stop` that turns true. Counting nodes is the limit to prefer, because a search that is cut short by the clock ends somewhere else on every run.

### The trait, and a search that is kept

A planner holds settings only, as the filters and the tracker do. What a search leaves behind for the next one is a `Route` beside it. D\* Lite keeps nearly everything there, and the other two keep nothing. A navigator can treat them all alike.

```rust
pub trait Planner<const D: usize, T: Float = f64> {
    fn plan(&self, request: &Request<D, T>, world: &dyn Occupancy<D, T>, budget: &Budget<'_>) -> Outcome<D, T> {
        self.plan_watched(request, world, budget, &mut |_| ())
    }

    /// The same, with a look at every node as it is opened.
    fn plan_watched(/* and */ watch: &mut dyn FnMut(Step<D, T>)) -> Outcome<D, T>;

    /// What this planner keeps from one search to the next, for a robot that plans again and
    /// again while it drives. A planner that keeps nothing gives `Again`.
    fn route(&self) -> Box<dyn Route<D, T> + Send>;
}

/// The way to a goal, kept up to date while the robot drives and its map changes.
pub trait Route<const D: usize, T: Float = f64> {
    /// The way on from the request's start, which is where the robot is now. `changed` are boxes
    /// that hold every place where the world is not what it was at the last call. A new goal
    /// starts a new search.
    fn replan(
        &mut self,
        request: &Request<D, T>,
        changed: &[Bounds<D, T>],
        world: &dyn Occupancy<D, T>,
        budget: &Budget<'_>,
    ) -> Outcome<D, T>;
    /* and replan_watched */
}

/// One node that was opened, and the one it was reached from. Drawn one after another they show
/// how a search went.
pub struct Step<const D: usize, T: Float = f64> {
    pub at: Point<T, D>,
    pub from: Point<T, D>,
}
```

The Planner race needs six planners in one list, so the trait works behind `dyn`. The Planning workspace replays a search from its `Step`s.

## Cells (`grid.rs` in core, and `cell_map.rs`)

How space is cut into cells is needed again by every map in `thunderjaw-mapping`, so that part is in `core` and holds no data.

```rust
// in thunderjaw-core

/// A box with its sides along the axes.
pub struct Bounds<const D: usize, T: Float = f64> {
    pub low: Point<T, D>,
    pub high: Point<T, D>,
}

/// How space is cut into square cells. Cells are numbered with x running fastest.
pub struct Grid<const D: usize, T: Float = f64> {
    pub low: Point<T, D>, // the outer corner of the first cell
    pub cell: T,          // m, the side of a cell
    pub size: [usize; D],
}

impl<const D: usize, T: Float> Grid<D, T> {
    /// Enough cells to cover a box, or nothing if there is no such number of them.
    pub fn over(bounds: &Bounds<D, T>, cell: T) -> Option<Self> { /* ... */ }
    pub fn center(&self, cell: [usize; D]) -> Point<T, D> { /* ... */ }
    pub fn cell_at(&self, point: &Point<T, D>) -> Option<[usize; D]> { /* ... */ }
    pub fn index(&self, cell: [usize; D]) -> usize { /* and cell(index) back again */ }
    /// Every cell that a segment passes through, in order, with how far along the segment it is
    /// entered, from 0 to 1. Cells outside the grid come as `None`. A segment that goes through a
    /// corner passes every cell that shares it. Amanatides and Woo (1987).
    pub fn cells_along(&self, from: &Point<T, D>, to: &Point<T, D>) -> impl Iterator<Item = (Option<[usize; D]>, T)> { /* cells_between, from chunk 17 */ }
}

// in thunderjaw-planning

/// A map of square cells, each free or blocked: drawn by a person, or read from an array.
/// Everything outside it is blocked. The map that a lidar fills in comes with `mapping`.
pub struct CellMap<const D: usize, T: Float = f64> { /* a grid and a list of bools */ }

impl<const D: usize, T: Float> CellMap<D, T> {
    /// Asks about the centre of every cell.
    pub fn new(grid: Grid<D, T>, blocked: impl FnMut(Point<T, D>) -> bool) -> Self { /* ... */ }
    /// Draws or rubs out every cell whose centre is in a box, and gives back the box that
    /// changed, for a planner that keeps its search.
    pub fn fill(&mut self, area: &Bounds<D, T>, blocked: bool) -> Bounds<D, T> { /* ... */ }
}

impl<const D: usize, T: Float> Occupancy<D, T> for CellMap<D, T> { /* ... */ }
```

The planner's own cells and the map's cells need not match. A planner may use cells of 10 cm on a map drawn in cells of 50 cm.

## How the planners see the world (`grid/lattice.rs`)

All three planners share this part, and nobody else sees it. It makes three choices.

**A move is free only if its whole line is free.** The design used to test the centre of each cell and nothing between them. We tried that with a point robot in 53 generated offices whose walls are 15 cm thick. With cells of 10 and 15 cm all was well. With cells of 20 cm, every one of the 53 paths went through a wall. A diagonal move also needs both cells beside it to be free, so no corner is cut.

**A path begins at the start and ends on the goal.** Both may lie anywhere in their cells. Each is joined to the free centres around it by straight lines, so nothing has to be corrected afterwards.

**One answer about clearance serves many cells.** A place with nothing within a metre has free moves all around it, and so do the cells near it. In the simulator this saves about four questions in five and changes no path. A world that cannot tell its clearance is asked about every move.

```rust
/// The moves that can be made from a free cell, one bit for each.
pub fn open(&mut self, node: u32, world: &dyn Occupancy<D, T>) -> u32 {
    let clear = self.clear(node, world); // how much room there is around the centre, at least
    if clear == T::zero() { return 0 }
    /* inside: the moves that stay in the bounds */
    if clear > self.reach { return inside }
    /* room: the same for the cells beside it, and free: a bit for each that is above zero */
    for (i, room) in room.into_iter().enumerate().take(self.moves.len()) {
        let wanted = self.moves[i].sides | 1 << i; // so that no corner is cut
        if free & wanted == wanted {
            // Two circles with nothing in them that meet cover the line between their centres.
            let sure = clear + room > self.moves[i].length;
            let free = sure || self.sees(&self.point(node), &self.point(self.after(node, i)), world);
            open |= u32::from(free) << i;
        }
    }
    open
}
```

The world's `cost` adds to each metre. A straight line pays for each cell by the length that lies in it.

## A\* and Theta\* (`grid/astar.rs`, `grid/theta_star.rs`)

```rust
/// The shortest way from cell to cell, along the sides and the diagonals.
/// Hart, Nilsson and Raphael (1968).
pub struct AStar<T: Float = f64> {
    pub cell: T, // m, 0.1
    /// Above 1 the search heads for the goal and opens fewer nodes. The path is then at most
    /// this many times as costly as the best one.
    pub weight: T, // 1
}

/// Like A*, but a path turns only where something is in the way, and at any angle.
/// Nash, Daniel, Koenig and Felner (2007).
pub struct ThetaStar<T: Float = f64> {
    pub cell: T,
    /// Above 1 the search heads for the goal and opens fewer nodes, for a longer path.
    pub weight: T,
}
```

The two are one search in `grid/forward.rs`. They differ in how much is still to go at least, and in this step:

```rust
/// A move from an open node to one beside it. Theta* also tries the straight line from the
/// place this node was reached from, which skips the node.
fn reach(&mut self, at: u32, to: u32, way: T) {
    let here = self.nodes.get(at);
    let by_move = here.cost + way;
    if self.straight {
        let (from, end) = (self.point(here.from), self.point(to));
        let before = self.nodes.get(here.from).cost;
        let hair = T::one() + T::lit(8.0) * T::default_epsilon();
        // Most lines are too long already, and need not be asked about.
        let least = before + (end - from).norm();
        if least < self.nodes.get(to).cost && least <= by_move * hair && self.lattice.sees(&from, &end, self.world) {
            let straight = self.lattice.way(&from, &end, self.world);
            if before + straight <= by_move * hair { return self.offer(to, here.from, straight) }
        }
    }
    self.offer(to, at, way);
}
```

Of two nodes that promise the same, the one that has come further goes first, and then the one with the lower number. No order is left to chance, so every platform finds the same path.

There is a later variant, Lazy Theta\*, that asks about a line only when its node is opened. We tried it. It saved 12 to 20% of the time in the plane and took about 40% longer in 3D, so the sketch keeps the first form.

## D\* Lite (`grid/dstar_lite.rs`)

```rust
/// The same path as A*, searched from the goal, so that most of the search still holds when the
/// robot has moved on or the map has changed. Koenig and Likhachev (2002).
pub struct DStarLite<T: Float = f64> {
    pub cell: T,
}
```

It can plan once, as the others do. It pays off when it keeps its route:

```rust
let planner = DStarLite { cell: 0.1 };
let mut route = planner.route();
let mut changed = vec![];
while robot != request.goal {
    request.start = robot;
    let plan = route.replan(&request, &changed, &map, &Budget::nodes(20_000))?;
    /* drive a little way along the plan, look around, and note the boxes that changed */
}
```

Every cell keeps two numbers: its way to the goal when it was last opened, and the same by what the cells beside it say now. Only cells where the two differ have to be opened again. A change close to the goal, or a new goal, begins a new search.

A budget that runs out costs nothing. The next call carries on where the last one stopped, and the calls together open as many nodes as one long call.

**What it depends on.** `changed` has to hold every change. If one is left out, the path may lead through a new wall and nothing here will notice.

## How they compare

These are generated places of 30 by 20 m, with cells of 10 cm and a robot of 30 cm radius: 9 warehouses, 7 offices and 9 halls with 40 crates. The lengths are averages, the nodes and times are medians.

| Planner | Warehouse | Office | Hall |
| --- | --- | --- | --- |
| `AStar` | 40.25 m, 15,001 nodes, 25 ms | 43.00 m, 21,647 nodes, 28 ms | 36.05 m, 9,371 nodes, 13 ms |
| `AStar`, `weight` 1.5 | 41.66 m, 2,451 nodes, 5 ms | 45.35 m, 6,946 nodes, 14 ms | 36.91 m, 320 nodes, 2 ms |
| `ThetaStar` | 38.38 m, 14,484 nodes, 413 ms | 40.72 m, 21,580 nodes, 247 ms | 34.05 m, 4,764 nodes, 57 ms |
| `ThetaStar`, `weight` 1.5 | 39.85 m, 2,476 nodes, 57 ms | 41.04 m, 5,540 nodes, 88 ms | 34.68 m, 307 nodes, 7 ms |
| `DStarLite` | 40.25 m, 18,955 nodes, 25 ms | 43.00 m, 21,591 nodes, 32 ms | 36.05 m, 14,495 nodes, 12 ms |

**Theta\*** gives paths about 5% shorter, with 3 to 7 turns where A\* has 22 to 44. Nearly all of its time goes into lines of sight. The robot's width came from a stand-in for [chunk 10](10-sampling-planning-and-path-shaping.md)'s inflation, which walks along each line step by step. For a point robot, where the simulator answers a line in one go, Theta\* took 27 ms in offices of 20 by 15 m. So the real inflation has to answer lines in one go too.

**D\* Lite** driving on with nothing changed took about 0.01 ms. Then a box of 60 cm was dropped on its path. The repair took about 3 ms and 14 ms at worst, and a new A\* search took 7 to 25 ms.

## From Python, using it

This runs as it stands. A map is an array of bools, and here it is drawn in text.

```python
import numpy as np

from thunderjaw.planning import AStar, CellMap, DStarLite, NoPlan, Plan, ThetaStar
from thunderjaw.sim import generate_office

DRAWN = """
....................
.......####.........
..........#.........
..........#....#####
...####...#.........
......#.............
......#.........#...
......#####.....#...
................#...
"""

blocked = np.array([[cell == "#" for cell in row] for row in DRAWN.split()])[::-1]
room = CellMap(blocked, cell=0.5)
start, goal = (0.25, 0.25), (9.6, 4.3)

for planner in (AStar(cell=0.25), ThetaStar(cell=0.25), DStarLite(cell=0.25)):
    plan = planner.plan(room, start, goal, steps=True)
    print(f"{type(planner).__name__:10} {plan.length:5.2f} m, {plan.opened} nodes opened, {len(plan.points) - 2} turns")
# AStar      11.60 m, 216 nodes opened, 6 turns
# ThetaStar  11.15 m, 258 nodes opened, 2 turns
# DStarLite  11.60 m, 273 nodes opened, 5 turns

# A robot drives, and a wall appears across its way.
route = DStarLite(cell=0.25).route()
first = route.replan(room, start, goal)
wall = room.fill((6.0, 0.0), (6.4, 3.4))
again = route.replan(room, first.points[1], goal, changed=[wall])

# In a simulator world, with every way it can end.
office, start, goal = generate_office(rooms=(4, 3), size=(20.0, 15.0), seed=1)
match AStar(cell=0.1).plan(office, start, goal, bounds=[(0, 0), (20, 15)], nodes=500):
    case Plan(length=length, opened=opened):
        print(f"{length:.1f} m, {opened} nodes")
    case NoPlan(why="budget", toward=toward):
        print(f"the budget ran out {toward.length:.1f} m along")
    case NoPlan(why=why):
        print(why)
# the budget ran out 5.7 m along

# The same planners fly: three numbers instead of two.
flown = ThetaStar(cell=0.25).plan(office, (*start, 0.5), (*goal, 1.5), bounds=[(0, 0, 0.2), (20, 15, 3)])
# 23.0 m, over the walls
```

A `Plan` counts as true and a `NoPlan` as false, so `if plan := planner.plan(...)` works too. With `steps=True` the plan also holds an array of every node in the order it was opened, ready for a plot.

## From Python, the bindings

The limits go by name: `bounds`, `tolerance`, `nodes`, `seconds` and `stop`. `stop` is any function that returns a bool, such as the `is_set` of a `threading.Event`. An error inside it comes out of `plan`, and Ctrl-C ends a search as well.

Python has no sizes in its types, so the number of coordinates in the start chooses between 2D and 3D. A route holds one of two kinds of search:

```rust
#[pyclass(frozen, module = "thunderjaw.planning")]
struct Route { method: Method, kept: Mutex<Kept> }

enum Kept { Two(Box<dyn planning::Route<2> + Send>), Three(Box<dyn planning::Route<3> + Send>) }
```

A search works on a copy of the world and lets other Python threads run meanwhile. Nobody has to wait for it, and nothing moves under it. The copy is cheap: a call to a route with nothing to do takes 12 µs in all. Four long searches in four threads took as long as one.

The path of poses is not in Python yet. `Path` gets its class with the path trackers in [chunk 11](11-control-and-two-plants.md).

## Questions the code raised

All twelve were proposals. They were agreed on 23 December 2026 and are in the design. P1 changed the decision of 19 December, and P2 to P6 changed what the design proposed until then.

| \# | Question | In the sketch | The other way |
| --- | --- | --- | --- |
| P1 | Does D\* Lite work in 3D? | Yes. It shares its cells and moves with A\*, so 3D takes no extra code, and the repair tests pass there too | In the plane only, as had been decided on 19 December. One combination less to test and explain, for a use that nothing on the roadmap has yet |
| P2 | What does a search give back? | A `Result`: a plan, or a reason with the way toward the goal beside it. The seven endings that were decided on can all be told apart | One enum with a case for each ending, as the design proposes. Every ending is on one level, and a caller has to go through all of them to get a path |
| P3 | Where does the time limit live? | In `stop`, which `after(...)` builds. The budget itself counts nodes, so the crate needs no clock in a browser | In a field of the budget, as the design proposes. A little shorter to write |
| P4 | Who keeps a search for later? | A `Route` beside the planner. Each planner gives one, so a navigator calls all of them alike | The planner itself, through `&mut self` and an extra replanning trait, as the design proposes. One type less, and a planner can then serve only one robot |
| P5 | How does a planner take the world? | As `&dyn Occupancy`, so different planners fit in one list | As a type parameter, as the design proposes. A call is then a few nanoseconds faster, where a question to the simulator takes a microsecond or two |
| P6 | What makes a move free? | The whole line, and both cells beside a diagonal | The centre of the cell, as the design has it. Fewer questions, and paths through walls that are thinner than a cell |
| P7 | May planners use the clearance? | Yes, when the world knows it. About a fifth of the questions, for some 40 lines of code | No. One rule less that a new kind of map has to get right: its clearance must never be too large |
| P8 | Where does a path begin and end? | Exactly on the start and the goal, or within `tolerance` of it | On the centres of their cells, as most grid planners do. Simpler, and up to 7 cm off with cells of 10 cm |
| P9 | Must a request have bounds? | Yes | No, and a search ends by its budget. A goal behind walls in the open simulator world would then use up the whole budget every time |
| P10 | Is there a plain map of cells before `mapping`? | Yes, `CellMap` in `planning`. The drawn world at 0.4.0 and NumPy arrays at 0.6.0 need one | Only the occupancy grid of 0.9.0. The app and the bindings would each write their own until then |
| P11 | How does a NumPy array lie on the ground? | `[y, x]`, with row 0 at the lowest y, as in ROS maps and as Matplotlib shows it with `origin="lower"` | `[x, y]`, which reads like the coordinates. Every image and most maps would have to be turned first |
| P12 | May a path cross places that nobody has seen? | The map decides, through `is_free`. A planner never asks for the `Unknown` state | The request says so. Exploring wants to cross them and careful driving does not, so the map would need no second view of itself |

## What was checked

The 14 new tests pass, and so do the simulator's tests and all the earlier Python examples and checks.

**The best path.** `AStar` and `DStarLite` cost what a plain Dijkstra search finds, to rounding, on 500 small random maps in 2D and 3D, half of them with a price on some cells, in `f64` and `f32`. They also agree with SciPy's Dijkstra on 40 larger ones. All of them found no path where there was none.

**Repairs.** Robots drove over random maps while cells appeared, vanished and changed their price, and some calls ran out of budget. After each of about 10,500 such steps the repaired path cost what a new A\* search found. D\* Lite opened about a fifth of the nodes that A\* did in 2D, and a quarter in 3D. [Chunk 12](12-navigation.md) found a case that these runs had missed, in which it went on searching for ever, and that is mended.

**Theta\*.** Its paths were compared with the true shortest ones, which turn only at the corners of blocks. On maps 12 m across they were 3.0% longer with cells of 25 cm, 1.4% with 12.5 cm and 0.7% with 6 cm. A\* was 8.5%, 6.7% and 5.7% longer.

**Every ending** has a test, and so do a crack between two blocks that touch at their corners, a wall 1 cm thick, a blocked goal with a tolerance, and a `stop` that raises an error in Python.

**Every platform.** Paths, and the order in which nodes were opened, are identical on x86-64, on ARM (emulated) and in WebAssembly, in `f64` and in `f32`.

**Not checked.** The robot's width, which comes. The public benchmark maps that other planners are measured on. Places much larger than 30 by 20 m.

**Changed in earlier chunks while writing this.** `core` has `Bounds` and `Grid`. Three calls in the simulator needed Rust 1.93, while the workspace promises 1.89, and they are rewritten.
