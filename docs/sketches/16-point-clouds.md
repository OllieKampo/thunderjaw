# Sketch 16: Point clouds

_One of the [API sketches](README.md): indicative code for the planned API, not the crates themselves._

A lidar gives thousands of points and says nothing about them. This chunk is `thunderjaw-cloud` (0.9.0, with one function for 0.10.0): it thins and cleans a cloud, finds the floor and the things on it, and works out how far the robot has moved between two clouds.

On simulated lidars it finds a motion to 1 to 3 mm, even when a crowd has moved in between. On two real depth-camera clouds of a room it agrees with Open3D's best answer to 2 mm, and gets there from worse first guesses.

| One cloud, on one thread | 16 rings, 4,650 points | 64 rings, 56,563 points |
| --- | --- | --- |
| Build the index | 0.7 ms | 10 ms |
| Thin to 10 cm cubes | 0.3 ms | 5 ms |
| Normals | 9 ms | 165 ms |
| Stray points, by radius | 1.4 ms | 34 ms |
| Floor | 0.1 ms | 2 ms |
| Things on the floor | 1.3 ms | 71 ms |
| Align, with both clouds thinned first | 5 ms | 39 ms |

From raw cloud to motion takes about 14 ms with 16 rings and 95 ms with 64, as the normals are then worked out on the thinned cloud too.

## In use

```rust
let voxels = Voxels { size: 0.1 };
let mut before = CloudIndex::new(voxels.thin(&first)?)?;
Normals::default().add_to(&mut before)?;

// How far has the robot moved?
let now = voxels.thin(&steady(&second, &velocity)?)?;
let found = Icp::default().align(&now, &before, guess)?;
found.fixed_to_moving;          // a transform
found.covariance(0.03);         // how sure it is, if points are off by 3 cm

// What stands around?
let ground = PlaneFit::ground().find(&second, &mut rng)?.expect("a floor");
let above = CloudIndex::new(second.without(&ground.points))?;
let seen: Vec<Detection> = Clusters::default().find(&above)?.iter().map(|c| c.detection).collect();
tracker.step(&mut tracks, time, &seen)?;
```

The last line is [chunk 7](07-tracking.md)'s tracker as it was. With it, one lidar followed a walking person, off by 8 cm on average, and never gave them a second number.

## The cloud (core/data/sensing.rs)

```rust
pub struct PointCloud<T: Float = f64> {
    pub points: Vec<Point3<T>>,
    /// One metre long and facing the sensor, or zero where the points around do not tell.
    pub normals: Option<Vec<Vector3<T>>>,
    pub intensity: Option<Vec<T>>,
    pub ages: Option<Vec<T>>, // s before the cloud's own time
    /// Where the sensor was, in the cloud's frame. The origin, until the cloud changes frames.
    pub seen_from: Point3<T>,
}

impl<T: Float> PointCloud<T> {
    pub fn new(points: Vec<Point3<T>>) -> Self;
    pub fn to_parent(&self, parent_to_child: &Transform3<T>) -> Self;
    pub fn select(&self, points: &[u32]) -> Self;   // these points, with all that is known of them
    pub fn without(&self, points: &[u32]) -> Self;  // all the others
    pub fn append(&mut self, other: &Self);
}
```

`seen_from` is new. Normals need it to know which side is outside, and everything that grows with distance needs it too.

## Finding neighbours (cloud/index.rs)

```rust
/// A cloud whose points can be asked for by place.
pub struct CloudIndex<T: Float = f64> { cloud: PointCloud<T>, tree: Tree<3, T> } // never seen from outside

pub struct Near<T: Float = f64> { pub point: u32, pub distance: T }

impl<T: Float> CloudIndex<T> {
    pub fn new(cloud: PointCloud<T>) -> Result<Self>; // refuses NaN, and names the point
    pub fn cloud(&self) -> &PointCloud<T>;
    pub fn into_cloud(self) -> PointCloud<T>;
    pub fn nearest(&self, to: &Point3<T>, within: T) -> Option<Near<T>>;
    pub fn nearest_few(&self, to: &Point3<T>, count: usize, within: T) -> Vec<Near<T>>;
    pub fn within(&self, to: &Point3<T>, distance: T) -> Vec<Near<T>>;
}
```

The tree is a k-d tree of the crate's own, after Friedman, Bentley and Finkel (1977). It asks nothing of its number type but arithmetic. If it asked for a trait of its own, every function here that takes any `Float` would have to name that trait too.

## Thinning and cleaning (cloud/filter/)

```rust
pub struct Voxels<T: Float = f64> { pub size: T }                // 0.1 m
pub struct StatisticalOutliers<T: Float = f64> { pub neighbours: usize, pub spread: T } // 10 and 2
pub struct RadiusOutliers<T: Float = f64> {
    pub radius: T,    // 0.05 m
    pub per_metre: T, // 0.04 m more for every metre from the sensor
    pub least: usize, // 3 other points within it
}

impl<T: Float> Voxels<T> { pub fn thin(&self, cloud: &PointCloud<T>) -> Result<PointCloud<T>>; }
impl<T: Float> RadiusOutliers<T> { pub fn keep(&self, index: &CloudIndex<T>) -> Result<Vec<u32>>; }
```

A lidar's beams spread out, so its far points are lonely without being wrong. One limit for the whole cloud drops real points far away and lets stray ones stay near the sensor:

| 16 rings | Stray points that stay | Real points beyond 10 m that stay |
| --- | --- | --- |
| Statistical | 48 % | 83 % |
| Radius that grows | 3.5 % | 98 % |

## Normals (cloud/normals.rs)

```rust
pub struct Normals<T: Float = f64> {
    pub neighbours: usize, // 20
    pub reach: T,          // 1 m
    pub sure: T,           // 0.05 rad. A normal that is less sure is left out, as zero
    pub flat: bool,        // for the points of a flat scan
}

impl<T: Float> Normals<T> {
    pub fn estimate(&self, index: &CloudIndex<T>) -> Result<Vec<Vector3<T>>>;
    pub fn add_to(&self, index: &mut CloudIndex<T>) -> Result<()>;
}
```

The nearest points of a lidar point are often all on one ring, which is a line, and any surface through a line fits them. Taken as they come, 4 to 9 % of the normals are wrong by more than 20°. The spread of the points says how sure a normal is. With the unsure ones left out, under 1 % are wrong, and 82 to 92 % of the points keep theirs. With 1,024 beams to a ring only 63 % do, because the ring is then much denser than the rings are close.

## The floor and the things on it (cloud/segment/)

```rust
pub struct PlaneFit<T: Float = f64> { pub distance: T, pub tries: u32, pub facing: Option<Facing<T>> }
pub struct Facing<T: Float = f64> { pub direction: Vector3<T>, pub within: T } // either way, and rad
pub struct Plane<T: Float = f64> { pub normal: Vector3<T>, pub offset: T }
pub struct OnPlane<T: Float = f64> { pub plane: Plane<T>, pub points: Vec<u32> }

impl<T: Float> PlaneFit<T> {
    /// Only what a robot can stand on. In a room the largest plane is often a wall.
    pub fn ground() -> Self;
    pub fn find(&self, cloud: &PointCloud<T>, rng: &mut Rng) -> Result<Option<OnPlane<T>>>;
}

pub struct Clusters<T: Float = f64> { pub step: T, pub per_metre: T, pub least: usize }
pub struct Cluster<T: Float = f64> {
    pub points: Vec<u32>,
    pub bounds: Bounds<3, T>,
    pub detection: Detection<T>, // where the thing itself is, as a tracker takes it
}
```

With 16 rings the largest plane is the floor in 67 of 73 places in the halls of [chunk 2](02-simulator-world-and-robots.md), and the largest level plane is in 72.

A lidar sees only the near side of a thing, so the middle of its points is not the middle of the thing. For posts, people and crates the true middle lies about 0.4 to 0.5 widths further back. The detection puts it 0.45 widths back, and gives a deviation of 0.2 widths that way and 0.1 widths across:

| Off by, on average | 16 rings | 64 rings |
| --- | --- | --- |
| Post, 0.3 m wide | 0.04 m | 0.02 m |
| Person, 0.5 m | 0.04 m | 0.02 m |
| Crate, 0.5 m | 0.07 m | 0.07 m |
| Crate, 1 m | 0.14 m | 0.13 m |
| Shelf, 2 m by 0.5 m | 0.55 m | 0.52 m |

A long shelf seen from its end is the case it gets wrong, and there the covariance is too small as well. The design also has a largest size for a group. We left it out, because `bounds` says how large a thing is, and in metres.

## Laying one cloud onto another (cloud/register/)

```rust
pub enum Pairing { PointToPoint, PointToPlane }

pub struct Icp<T: Float = f64> {
    pub pairing: Pairing, // to planes
    pub reach: T,         // 1 m, about as wide as the first guess may be off
    pub close: T,         // 0.2 m, the same for the last steps
    pub steps: u32,       // 50 at most
    pub tolerance: T,     // 0.1 mm: it has settled when a step moves the points by less
    pub hold: T,          // 0.01: the share of the surfaces that has to face a direction
}

pub struct Registration<T: Float = f64> {
    pub fixed_to_moving: Transform3<T>,
    pub overlap: T,             // the share of the points that have a partner
    pub error: T,               // m
    pub grip: Matrix<T, 6, 6>,  // how firmly the surfaces hold the pose
    pub loose: u32,             // how many directions nothing holds
    pub steps: u32,
    pub close: bool,
    pub settled: bool,
}

/// What knows its nearest place to a point. A `CloudIndex` does.
pub trait Surface<T: Float = f64> { /* near, has_normals */ }

impl<T: Float> Icp<T> {
    pub fn align(&self, moving: &PointCloud<T>, fixed: &impl Surface<T>, guess: Transform3<T>) -> Result<Registration<T>>;
    /// One step, for whoever wants to watch.
    pub fn step(&self, moving: &PointCloud<T>, fixed: &impl Surface<T>, now: &mut Registration<T>) -> Result<()>;
}

impl<T: Float> Registration<T> {
    pub fn covariance(&self, deviation: T) -> Option<Matrix<T, 6, 6>>;
    pub fn flat_covariance(&self, deviation: T) -> Option<Matrix3<T>>; // x, y and the turn alone
}
```

It begins with a wide reach, so that a poor guess still finds its way, and ends with a narrow one, so that people who have walked on find no partner and pull no more. With a crowd that moved by 25 cm, the wide reach alone is off by 5 cm and both together by 1 to 3 mm.

An empty corridor looks the same all the way along. Plain ICP drifts there by up to 28 cm and says that all is well. This one leaves such a direction as the guess has it, and `loose` counts it.

`step` is what the Registration view in the app needs.

## Conversions (cloud/convert.rs)

```rust
pub fn scan_to_cloud<T: Float>(scan: &LaserScan<T>, sampling: &Sampling<T>) -> Result<PointCloud<T>>;
pub fn depth_to_cloud<T: Float>(image: &DepthImage<T>, sampling: &Sampling<T>) -> Result<PointCloud<T>>;

/// Undoes the bend that a sweep gets while its sensor moves.
pub fn steady<T: Float>(cloud: &PointCloud<T>, velocity: &Twist3<T>) -> Result<PointCloud<T>>;

/// Makes a flat scan of a cloud, as a lidar that sees only what stands up from the ground. 0.10.0
pub struct ToScan<T: Float = f64> {
    pub beams: u32,    // 360
    pub low: T,        // 0.15 m: lower things can be stepped over
    pub high: T,       // 0.8 m: under higher things there is room to walk
    pub steepest: T,   // 0.5 m up for each metre along that is still ground
    pub max_range: T,  // 20 m
}
```

A lidar takes about 0.1 s to turn once. Here the robot stood still for one cloud, and drove at 1 m/s and turned at 1 rad/s during the other:

| The motion found | Off by | Turned too far by |
| --- | --- | --- |
| Clouds as they are | 80 mm | 52 mrad |
| After `steady` | 1 mm | 1 mrad |
| After `steady`, with a speed that is 5 % wrong | 5 mm | 3 mrad |

`ToScan` walks outwards along each beam and lets the ground rise with it. On bumps of 1 m every 3 m it stops at bare ground in 0.5 to 1.5 % of the beams, which is what it does on a flat floor too. A fixed band above the robot's feet stops there in half of them. It misses under 1 % of the beams that hit a crate.

Flat scans use the same ICP, with `flat` set for the normals: 1 mm and 0.1 mrad off, in 2 ms with everything. That is Censi's point-to-line matching, which [chunk 18](18-slam.md) needs.

## From Python, using it

```text
from thunderjaw.cloud import CloudIndex, Clusters, Icp, Normals, PlaneFit, ToScan, Voxels, steady

ground = PlaneFit.ground().find(first, Rng(7))
above = CloudIndex(first.without(ground.points))
for thing in Clusters().find(above):
    print(thing.detection.position, len(thing.points))

thin = Voxels(0.1)
fixed = Normals().add_to(CloudIndex(thin.thin(first)))
moving = thin.thin(steady(second, linear=(0.8, 0, 0), angular=(0, 0, 0.3)))
found = Icp().align(moving, fixed, guess=Transform3.identity())
found.fixed_to_moving, found.overlap, found.loose

index = CloudIndex(cloud)
numbers, distances = index.nearest(places, 8, within=0.5)   # a row for each place, as SciPy gives
high = cloud.select(np.flatnonzero(cloud.points[:, 2] > 0.5))

mine = PointCloud(points, intensity=reflected)              # from a file, or a real sensor
scan = LaserScan(ranges, start_angle=-np.pi, angle_step=np.radians(1))
```

Point numbers are NumPy arrays, so what is not here is one line of NumPy away.

## From Python, the bindings

Only two things are new. Settings are all alike, so a macro makes their classes. An index is shared and never changes, so adding normals gives a new one:

```rust
#[pyclass(frozen, module = "thunderjaw.cloud")]
pub struct CloudIndex(pub Arc<tc::CloudIndex>);

fn add_to(&self, py: Python<'_>, index: &CloudIndex) -> PyResult<CloudIndex> {
    py.detach(|| {
        let mut index = (*index.0).clone();
        self.0.add_to(&mut index)?;
        Ok(CloudIndex(Arc::new(index)))
    }).map_err(raise)
}
```

Everything that takes longer than a moment lets other Python threads run meanwhile.

## Questions the code raised

| \# | Question | In the sketch | The other way |
| --- | --- | --- | --- |
| W1 | What does a filter give back? | The numbers of the points to keep. `select` and `without` make a cloud of them, so any list that goes with the cloud can be cut the same way. | A new cloud. One call less, but nobody learns which points went. |
| W2 | Who holds the cloud, once it has an index? | The index does. It can then never be asked about another cloud, and a cloud is arranged once for all the steps that need it. | The index beside the cloud. No moving in and out, and a wrong pair compiles. |
| W3 | Does a cloud know where its sensor was? | Yes, in a new field of core's type. [Chunk 17](17-mapping.md) needs it as well, to clear the space along each beam. | An argument for each function that needs it. |
| W4 | What if a normal cannot be told? | It is zero, and ICP passes over the point. | Always a normal, as in Open3D. Then 4 to 9 % are wrong, and nothing says which. |
| W5 | One radius for all points, or one that grows? | It grows with the distance, for stray points and for things. The statistical filter stays for clouds that are evenly dense. | One radius, which suits depth cameras and fails with lidars. |
| W6 | Which plane is the floor? | The largest one that is level to 0.2 rad. `PlaneFit::default()` still finds the largest of any kind. | The largest, which is something else in 1 of 12 places. |
| W7 | Where does a lidar detection's covariance come from? | From the width seen, as above. No setting for it yet. | From the spread of the points, which is a few centimetres when the middle is half a metre off. |
| W8 | How does ICP deal with things that moved? | Two reaches, a wide and a close one, and pairs that count for less the further apart they are. | One reach. It is either too narrow for the guess or too wide for the crowd. |
| W9 | What happens along a corridor? | The guess stays as it is in that direction, and the result says so. | The result drifts, as the design has it now, and the caller has to notice. |
| W10 | What does a pose graph get from ICP? | `grip`, which is the information matrix once it is divided by the noise. The squared errors are 0.8 to 1.2 of what the covariance says with thinned clouds, and up to 2 with whole ones. | Fixed numbers for every match, as many SLAM systems do. |
| W11 | Is the motion during a sweep undone? | Yes, by `steady`, from the velocity that the pose estimate already has. | No, as the design has it now: at walking speed the pose is then off by centimetres. |
| W12 | How does cloud to scan tell a hill from a wall? | It walks outwards, as proposed in the design, with 0.15 m, 0.8 m and a slope of 0.5. Steeper yards need a higher slope: with bumps of 2 m every 3 m, 9 to 12 % of the beams stop at ground. | A fitted ground surface. It copes with more, and costs more code and time. |
| W13 | Which solver finds the directions of a spread? | 25 lines of our own, after Jacobi. nalgebra's gives NaN in f32 for some matrices that are flat but for rounding, and flat scans are full of those. | nalgebra's with everything turned into f64 first. |
| W14 | One thread or several? | One, so every number is the same everywhere. 64 rings at 10 Hz then take a whole processor. | rayon behind a feature. Normals and neighbours would give the same numbers, and it is easy to add later. |

W9 and W11 change what the design says. W7 and W12 answer "To settle" lines of 0.9.0 and 0.10.0, and W3 adds a field to a type from 0.2.0.

## What was checked

It all compiles, and 31 tests run on it in f64 and f32. With the earlier chunks that makes 320 Rust tests and 30 Python scripts, and all pass.

- **The index** gives what a plain search over all points gives, for clouds of 0 to 5,000 points with walls and doubled points in them, and what SciPy gives for 56,000.
- **Against Open3D 0.20 and small_gicp 1.0**, on one processor and the same 56,166 points: every normal is the same, and the statistical filter keeps the same points. Thinning gives the averages that plain NumPy gives, and the groups are those of SciPy. Normals take as long as Open3D's (0.13 s), the floor and the groups less.
- **ICP against the same two**, 22,000 points each: off by 0.3 mm in 34 ms. Open3D is off by 0.4 mm in 82 ms with the close reach and by 1.4 mm with the wide one, small_gicp by 0.9 mm at best.
- **A real room** from Open3D's own example, seen by a depth camera: from the example's guess, 20 cm off, this ends within 2 mm of Open3D's best answer. With the guess another 30 cm and 0.4 rad worse it still does. We tried seven reaches from 5 cm to 1 m on the others: Open3D's point-to-plane found the way from there with none, and small_gicp with one, its own GICP method at 50 cm.
- **x86-64, ARM and WebAssembly** give the same numbers, bit for bit, for all of it.
- **The index against kiddo:** 1.4 to 1.9 times as fast on simulated lidar clouds, and level on random points.

**Not checked.**

- A real lidar. All lidar clouds here come from the simulator, whose surfaces are clean and whose noise is even.
- People who walk close together, who may come out as one thing.
- A robot that leans while it sweeps, on hills.

**Changed in earlier chunks while writing this.**

- `PointCloud` in core has `seen_from`, `new`, `to_parent`, `select`, `without` and `append`. Tab 1 shows the field.
- In Python, `Lidar3` takes its rings, beams, range, noise and sweep, and a `PointCloud`, `LaserScan` or `DepthImage` can be made from your own data.
- A cloud in a log now holds one more field. The fingerprints of logs and sensor readings are new, and a log with clouds from before this chunk no longer loads.

**Changed on 27 December.** The disjoint set that forms the groups is the crate's own, where it came from another crate before. Every number stayed the same.

The source is in [`sketches/crates/thunderjaw-cloud`](../../sketches/crates/thunderjaw-cloud), with [`sketches/python/example_cloud.py`](../../sketches/python/example_cloud.py) and [`sketches/python/check_cloud.py`](../../sketches/python/check_cloud.py).
