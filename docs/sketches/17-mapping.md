# Sketch 17: Mapping

_One of the [API sketches](README.md): indicative code for the planned API, not the crates themselves._

A robot that keeps what it sees can plan. This chunk is `thunderjaw-mapping` (0.9.0): a map of the ground, a map of space, and a field that says how far everything is from the nearest thing in the way. All three answer planners through the `Occupancy` trait of [chunk 1](01-core-types.md).

In the simulator a robot now finds its way through places it has never seen. It has a lidar at 10 Hz, D\* Lite and the Navigator of [chunk 12](12-navigation.md), and it hopes that what nobody has seen is free. The places are 11 offices, warehouses and halls of [chunk 2](02-simulator-world-and-robots.md).

| What the robot knows | Arrives | Time | Way driven |
| --- | --- | --- | --- |
| The whole place | 11 of 11 | 35.6 s | 33.0 m |
| Nothing | 11 of 11 | 39.2 s | 34.4 m |
| Nothing, and each pose is off by 2 cm and 0.3° | 11 of 11 | 40.2 s | 34.7 m |
| Nothing, and each pose is off by 5 cm and 1° | 11 of 11 | 40.9 s | 34.9 m |
| Nothing, and 8 people walk about | 11 of 11 | 42.9 s | 34.7 m |

It touched nothing but people, who half look out for it here, and whom it does not track in this test. That happened 17 times, and 31 times where it knew the place but not the people.

## In use

```rust
let mut map = OccupancyGrid::new(MapSettings::default())?;
let mut field = DistanceField::new(&map.hopeful(), map.grid_over(&area), 1.0)?;

// After every scan:
let changed = map.add_scan(&scan, &(pose * eye))?;
field.update(&map.hopeful(), &changed);
let order = navigator.step(&mut trip, &pose, &Around::new(&field).changed(&changed), dt)?;
```

The scan says what changed, and the field and D\* Lite repair only that.

## Settings (mapping/settings.rs)

```rust
pub struct MapSettings<T: Float = f64> {
    pub cell: T,     // 0.05 m, the side of a cell
    // All of these are chances.
    pub hit: T,      // 0.7: that a cell is occupied if a beam ends in it
    pub miss: T,     // 0.4: that it is occupied although a beam went through it
    pub least: T,    // 0.12: no cell is ever thought less likely than this,
    pub most: T,     // 0.97: or more likely than this
    pub free: T,     // 0.45: below it a cell is free
    pub occupied: T, // 0.65: above it a cell is occupied, and in between nobody knows
    pub reach: T,    // 30 m: a longer beam clears up to here, and marks nothing
}
```

The chances are OctoMap's. We tried five other pairs of `hit` and `miss`, and none was better all round. With these, one beam is enough for a first opinion. A door that opens is free after 10 scans, however long it was shut, and one that shuts is seen after 4.

## The map (mapping/map.rs)

```rust
/// It begins with nothing and grows wherever a beam goes: space is cut into blocks of cells, and
/// only blocks that have been seen take memory. A cell nobody has seen is not free.
pub struct OccupancyMap<const D: usize, T: Float = f64> {
    settings: MapSettings<T>,
    numbers: HashMap<[i32; D], u32>, // of the blocks, by their place
    cells: Vec<i16>,                 // thousandths of log odds, block after block
    // ...
}
pub type OccupancyGrid<T = f64> = OccupancyMap<2, T>;
pub type VoxelMap<T = f64> = OccupancyMap<3, T>;

impl<const D: usize, T: Float> OccupancyMap<D, T> {
    pub fn new(settings: MapSettings<T>) -> Result<Self>;
    /// Takes in a cloud whose frame stands at this place.
    pub fn add_cloud(&mut self, cloud: &PointCloud<T>, map_to_cloud: &Transform3<T>) -> Result<Vec<Bounds<D, T>>>;
    /// Takes in beams that all start in one place: those that ended at something, and those that
    /// went on beyond the given points. It gives back boxes that hold every cell whose state changed.
    pub fn add(&mut self, from: Point<T, D>, hits: &[Point<T, D>], open: &[Point<T, D>]) -> Result<Vec<Bounds<D, T>>>;
    /// Writes down what is known from elsewhere, such as a floor plan.
    pub fn draw(&mut self, grid: &Grid<D, T>, state: impl FnMut([usize; D]) -> CellState) -> Vec<Bounds<D, T>>;

    pub fn chance(&self, point: &Point<T, D>) -> T;
    pub fn grid(&self) -> Grid<D, T>;                          // the cells of all blocks seen
    pub fn grid_over(&self, area: &Bounds<D, T>) -> Grid<D, T>; // the map's cells in a box
}

impl<T: Float> OccupancyGrid<T> {
    /// From a sensor that stands level. A beam that came back from nowhere clears its way.
    pub fn add_scan(&mut self, scan: &LaserScan<T>, map_to_sensor: &Transform3<T>) -> Result<Vec<Bounds<2, T>>>;
}
impl<T: Float> VoxelMap<T> {
    /// What stands between two heights, seen from above.
    pub fn flatten(&self, low: T, high: T) -> OccupancyGrid<T>;
}
```

Both maps are one type, so everything below holds for both. A cell takes two bytes, and a map holds the same numbers in f32 as in f64.

## Taking in a scan (mapping/update.rs)

```rust
// One scan, in short:
for end in hits { if brush.dab(cell_at(end), weights.hit) { ends.push(end) } } // one beam for each end cell
for end in ends {
    let short = end - toward(end) * (2.0 * cell);
    for (cell, _) in cells_between(from / cell, short / cell) { brush.dab(cell, weights.miss) }
}
// `dab` changes a cell once in each scan, so an end counts for more than all beams that went through.
```

Beams that come to a wall at a flat angle run along it through their last cells, and rub it out. So each beam stops clearing two cells before its end. OctoMap clears up to the end:

| Four places, a scan every 20 cm | Wall cells found | Wall cells said to be free |
| --- | --- | --- |
| Clear up to the end | 90.0 % | 428 |
| Stop two cells short | 93.8 % | 129 |
| Noise of 3 cm, up to the end | 85.5 % | 1,066 |
| Noise of 3 cm, two cells short | 91.4 % | 267 |

Two cells is also right for cells of 2.5 and 10 cm. No map had an occupied cell where nothing stands. After a drive among 20 walking people, 0 to 9 such cells were left.

| One update, on one thread | Cells of 5 cm | Cells of 10 cm |
| --- | --- | --- |
| A flat scan of 360 beams | 0.5 ms | 0.2 ms |
| A cloud of 16 rings, 5,500 points | 15 to 25 ms | 6 to 8 ms |
| A cloud of 64 rings, 64,000 points | 80 to 110 ms | 20 to 35 ms |

## Unknown space (mapping/answer.rs)

```rust
/// A map that takes every cell nobody has seen to be free, for planning a way into the unknown. It
/// borrows the map, or holds an `Arc` of it for a search on another thread.
pub struct Hopeful<M>(pub M);

impl<const D: usize, T: Float> OccupancyMap<D, T> { pub fn hopeful(&self) -> Hopeful<&Self>; }

impl<const D: usize, T: Float> Occupancy<D, T> for OccupancyMap<D, T> { /* unknown is in the way */ }
impl<const D: usize, T: Float, M: Deref<Target = OccupancyMap<D, T>>> Occupancy<D, T> for Hopeful<M> { /* unknown is free */ }
```

The design has a setting of the map for this. A view lets one map give both answers at the same time: a planner hopes, and a check of what is safe right now does not. `state` tells the three apart in both.

## The distance field (mapping/distance.rs)

```rust
/// How far each cell is from the nearest one that is in the way, worked out ahead.
pub struct DistanceField<const D: usize, T: Float = f64> {
    grid: Grid<D, T>,
    reach: T,       // m. Beyond this a distance is only known to be at least that
    far: Vec<T>,    // m, from the middle of a cell to the nearest side of one in the way
    near: Vec<u32>, // which one that is
}

impl<const D: usize, T: Float> DistanceField<D, T> {
    pub fn new(world: &dyn Occupancy<D, T>, grid: Grid<D, T>, reach: T) -> Result<Self>;
    /// The same as making it anew, if the world has changed in these boxes and nowhere else.
    pub fn update(&mut self, world: &dyn Occupancy<D, T>, changed: &[Bounds<D, T>]);
    pub fn distances(&self) -> &[T];
    /// The distance here, and which way it grows. For matching scans and pushing paths off walls.
    pub fn slope(&self, point: &Point<T, D>) -> Option<(T, Vector<T, D>)>;
}
impl<const D: usize, T: Float> Occupancy<D, T> for DistanceField<D, T> { /* ... */ }
```

The reason for it is `clearance`. A map has to search its cells for each answer, and the field has it ready:

|  | On the map | On the field |
| --- | --- | --- |
| One question about clearance | 24 µs | 0.4 µs |
| One way through an office with A\*, on average | 50 ms | 5 ms |
| The same with Theta\* | 770 ms | 14 ms |

A field of 30 m by 20 m takes 13 ms to make and 3 to 4 ms to update after a scan. The update runs the same code on windows around what changed, so there is no second method to get wrong. At every step of every test it equals a new field, number for number.

`clearance` gives the distance to the nearest of the cells that the cells around a place lead to. That is what the map says, but for 1 place in 50,000 or so, where it is at most a sixth of a cell too far. The usual reading of a field, blended between cells, was up to 21 mm too far with cells of 5 cm, which a planner may not trust. `slope` still blends, as scan matching needs that.

## Walking along a line (core/grid.rs)

```rust
/// Every cell of side 1 that a segment passes through, in order, with how far along it is entered.
/// The cells go on for ever, and cell 0 begins at the origin.
pub fn cells_between<const D: usize, T: Float>(from: Point<T, D>, to: Point<T, D>) -> CellsBetween<D, T>;
```

[Chunk 9](09-grid-planning.md) already had this walk inside a grid with edges, in core. It is now a function of its own, and `Grid::cells_along` calls it. So mapping needs no `raycast.rs`. Run the other way, `first_hit` predicts what a sensor would read.

## A lidar with rings on a flat floor

There are two ways to a flat map: `ToScan` from [chunk 16](16-point-clouds.md) and then `add_scan`, or a voxel map and then `flatten`. With 16 rings and cells of 5 cm:

| Wall cells found | `ToScan` | `flatten` |
| --- | --- | --- |
| Hall | 78 % | 95 % |
| Warehouse | 52 % | 83 % |
| Office | 74 % | 96 % |

A scan keeps one point for each direction and forgets the rest. `flatten` keeps them all, costs 20 to 65 ms, and needs a floor that is flat. On hills only `ToScan` works.

## From Python, using it

```text
from thunderjaw.mapping import DistanceField, MapSettings, OccupancyGrid, VoxelMap

grid = OccupancyGrid(MapSettings(cell=0.05))
hoped = grid.hopeful()                     # follows the map
field = DistanceField(hoped, reach=1.0, bounds=[(0, 0), (30, 20)])

new = grid.add_scan(scan, rover.pose * eye)
field.update(hoped, new)
rover.drive(navigator.step(trip, rover.pose, field, 0.02, changed=new))

states, box = grid.states()                # -1 where nobody looked, 0 free, 1 occupied
plt.imshow(states, origin="lower", extent=box.T.ravel())

AStar(cell=0.1).plan(Inflated(grid, 0.3), start, goal, bounds=area)   # on what it knows for sure
far, away = field.slope(places)

space = VoxelMap(MapSettings(cell=0.1))
space.add_cloud(cloud, drone.pose)
under = space.flatten(0.15, 0.8)           # a robot 0.8 m high fits under the table

drawn = OccupancyGrid(MapSettings(cell=0.1))
drawn.draw(plan)                           # an array of the same three numbers
```

## From Python, the bindings

Maps and fields go wherever a world goes: to every planner, `Navigator`, `Inflated` and `Smooth`. A navigator looks at its map at every step, and a search may still read the last one on another thread. So a map is shared, and is copied only if somebody changes it while somebody else still reads:

```rust
#[pyclass(frozen, module = "thunderjaw.mapping")]
struct OccupancyGrid(Mutex<Arc<tm::OccupancyGrid>>);

fn add_scan<'py>(&self, py: Python<'py>, scan: &LaserScan, pose: Placed) -> PyResult<Bound<'py, PyArray3<f64>>> {
    let changed = py.detach(|| Arc::make_mut(&mut lock(&self.0)).add_scan(&scan.0, &pose.0)).map_err(raise)?;
    Ok(boxes(py, &changed)) // K by 2 by 2, as `Route.replan` and `Navigator.step` take them
}
```

## Questions the code raised

| \# | Question | In the sketch | The other way |
| --- | --- | --- | --- |
| M1 | One type for both maps, or two? | One, with the number of axes as a parameter. The two names stay. | Two types in two files, as the design has it. The scan, the field's input and the answers to planners would be written twice. |
| M2 | How large is a 2D map? | As large as what has been seen. It grows in blocks of 32 by 32 cells, as the voxel map does. | A fixed array. Simpler, but someone has to know the size before the robot sets out. |
| M3 | What does a cell hold? | Log odds in thousandths, as a whole number of 16 bits. The map is then the same in f32 and f64. | A float, which takes two to four times the memory. |
| M4 | How often does a cell change in one scan? | Once, and a beam that ends there wins. | Once for each beam. With 1,440 beams it then finds 91 % of the wall cells instead of 94 %. |
| M5 | Where does a beam stop clearing? | Two cells before its end, as measured above. | At its end, as OctoMap does. |
| M6 | How does a planner treat the unknown? | As in the way, and `hopeful()` gives a view in which it is free. | A setting of the map, as in the design. A robot that needs both answers then keeps two maps. |
| M7 | What does a planner hear about a scan? | One box for each block that holds a changed cell, about 26 to 43 for a scan. D\* Lite then takes 1.4 to 3 ms. | One box around everything, with which it takes up to 1.7 times as long in offices and warehouses. |
| M8 | From where to where does the field measure? | From the middle of a cell to the nearest side of an occupied one, in whole numbers until the last step. | From middle to middle, as most do. Then half a cell has to be guessed for every planner. |
| M9 | When does the field learn to update itself? | Now, in 0.9.0. It is 20 lines, and it equals a new field exactly. | Before 1.0.0, as decided, with the method of Lau and others. That may be quicker, and is a second piece of code to trust. |
| M10 | Where does the walk along a line live? | In core, where planning has it from. | In a `raycast.rs` of mapping, as the design has it. Planning cannot reach that. |
| M11 | How large is a cell by default? | 5 cm. 33 of 33 robots arrived, and with 2.5 and 7.5 cm 11 of 11 each. | 10 cm, which is four times less work. 30 of 33 arrived. The two failures we looked at stood too close to a coarse wall cell for the Navigator to plan from there. |
| M12 | Are clouds thinned first? | No. One beam is walked for each cell that points end in, which does the same without losing any. | Thin them, as the design says. |
| M13 | How is a map kept? | It can be written and read with serde, in any format, and it goes on learning after that. Nothing for it in Python yet. | An image and a text file, as ROS has them. It loses how sure each cell was. |

M6, M9, M10 and M12 change what the design says, and M9 changes a decision of yours (A6). M1 changes the file list.

## What was checked

It all compiles, and 12 tests run on it, nearly all in both f64 and f32. With the earlier chunks that makes 335 Rust tests and 32 Python scripts, and all pass.

- **The field** equals SciPy's exact transform on a lattice twice as fine, with no difference at all, in 2D and 3D. It takes 10 to 35 ms where SciPy takes 45 to 480 ms, or about as long as this one if it measures from middle to middle.
- **One scan** gives the map that plain NumPy gives with very small steps, but for 4 of 16,155 cells whose corners the steps jump over.
- **Against OctoMap** (pyoctomap 2.0): 97 to 98 % of the voxels have the same chance, and all others lie in the last two cells of a beam, where OctoMap thinks they are freer. A cloud of 16 rings from one place takes 6 to 8 ms at 5 cm, and OctoMap takes 70 ms.
- **The gate of 0.9.0** passes: scans that follow each other in an office register to 5 mm or better, and the map from known poses finds 96 % of the wall cells.
- **Boxes**: no cell ever changed its state outside the boxes that a scan gave back.
- **x86-64, ARM and WebAssembly** give the same numbers, bit for bit, for a whole drive with both maps.

**Not checked.**

- Real lidars, and a floor that is not level under a flat lidar.
- Poses that the robot works out by itself. Those come.
- Points alone say nothing about beams that hit nothing, so a voxel map outdoors learns little about open sky. `add` takes such beams, but no cloud holds them.
- Glass and mirrors.

**Changed in earlier chunks while writing this.**

- `ToScan` ([chunk 16](16-point-clouds.md)) took some far walls for a slope and looked through them: 3 % of the beams in a hall. Noise puts a wall's upper points in front of its foot. It now looks for a foot beside each point, and 2 of 43,200 beams still pass. On hills it does as before.
- `Following::speed_after` ([chunk 11](11-control-and-two-plants.md)): a robot that stood a little beside the start of its path was told to creep, and never got going.
- `Navigator` ([chunk 12](12-navigation.md)): a way that began a little ahead of the robot now begins at the robot, for the same reason.
- `cells_between` in core, and `Grid::cells_along` returns `impl Iterator`. Tab 9 shows it. Its numbers are the same.
- In Python, `LaserScan` has `min_range` and `max_range`.

The source is in [`sketches/crates/thunderjaw-mapping`](../../sketches/crates/thunderjaw-mapping), with [`sketches/python/example_mapping.py`](../../sketches/python/example_mapping.py) and [`sketches/python/check_mapping.py`](../../sketches/python/check_mapping.py).
