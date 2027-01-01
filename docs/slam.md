# thunderjaw-slam

Release 0.10.0. The crate solves two problems. Localisation asks where the robot is on a map it already has. SLAM builds the map and finds the robot's pose in it at the same time. Each part below is usable alone, and `Slam2d` joins them.

Decided (24 December 2026). The crate takes in odometry, IMU readings, flat scans and clouds as they come, and flattens and straightens each scan itself, by a `Rig` that says where the sensors sit. The choices for each part are given below.

| Part | Module | Question it answers |
| --- | --- | --- |
| Monte Carlo localisation | `localize.rs`, `place.rs` | Where am I on this map? |
| Scan matching | `search.rs`, `pace.rs` | How far did I move between these two scans? |
| Pose graph | `graph/` | What poses have I visited, and what do I know about how they relate? |
| Gauss-Newton and Levenberg-Marquardt | `solve/` | Which set of poses agrees best with everything I measured? |
| Loop closure | `loop_closure.rs` | Have I been here before? |
| 2D pipeline | `slam2d.rs` | All of the above, run together |

## Modules

The pipeline in `slam2d.rs` joins the parts; each part is usable alone. Decided (24 December 2026): the sparse Cholesky under the pose graph is the crate's own, so `nalgebra-sparse` and the `LinearSolver` trait are gone, and the graph takes poses in the plane and in space.

```text
localize.rs      Localizer: Monte Carlo localisation on a known map
place.rs         Place: a known map made ready for finding a robot on it
search.rs        Search and Picture: the correlative matcher, which needs no first guess
pace.rs          wheels and walls blended by how sure each is
rig.rs           Rig: where the sensors sit, and a flat, level scan from what they say
travel.rs        how the robot moved during a scan, from its wheels and gyroscope
graph/
├── mod.rs       Graph: poses, edges, information matrices
├── pose.rs      poses in the plane and in space
└── residual.rs  edge residuals and Jacobians
solve/
├── mod.rs       Solve: Gauss-Newton and Levenberg-Marquardt
└── cholesky.rs  the crate's own sparse Cholesky, in blocks of whole poses
loop_closure.rs  candidate search and verification
slam2d.rs        Slam2d and Survey: front end, graph, back end and map together
```

## Monte Carlo localisation (`localize.rs`)

The particle filter from `thunderjaw-filters`, with a pose as the state and the map as the measurement model.

- **How it works.** Each particle is a guess at the robot's pose. Odometry moves every particle, with noise. Each particle is then weighted by how well the lidar scan would fit the map if the robot were there: for a sample of beams, the end point is looked up in the distance field, and end points that land on or near an obstacle score well. Resampling concentrates particles on the poses that fit.
- **Three ways to start.** Around a known pose, it tracks the robot. With no pose at all, it searches its first scan on the whole map with the correlative matcher, which finds the robot after about 1 m of driving (decided 24 December 2026). Or the particles are spread across all free space, and the cloud of guesses can be watched collapsing onto the answer, as Lost robot shows. That took 12 m of driving on average.
- **Parameters.** Number of particles, beams used per scan, sensor and motion noise.
- **When the robot is lost.** Decided (24 December 2026): when five scans in a row do not fit, the whole map is searched again, so the filter recovers if the robot is moved without its knowledge. This takes the place of random particles.
- **Limits.** It needs a map. In a building with identical corridors it stays undecided until something unique comes into view.
- **Follows.** Dellaert, Fox, Burgard and Thrun, "Monte Carlo localization for mobile robots" (1999); Thrun, Burgard and Fox (2005), chapter 8.

## Scan matching (`search.rs`, `pace.rs`)

Recovers the robot's motion from the lidar alone, far more accurately than wheel odometry.

- **Scan to scan.** Aligns one scan to the previous one. This is the point-to-plane ICP from `thunderjaw-cloud` run on a flat cloud with flat normals, where each plane is a line through neighbouring scan points: Censi's point-to-line metric. Trial code shows it working to 1 mm on simulated scans.
- **Scan to the last scans.** Decided (24 December 2026): the pipeline lays each scan onto the last 20 kept scans, taken together, with the same ICP. Over drives of 69 m without loops that was 1 to 4 cm off. Laying it onto the map's distance field, as first proposed, was 2 to 154 cm off, because a map blurs its walls to a cell and keeps the mistakes it was drawn with.

**Wheels and walls.** Decided (24 December 2026): a small Kalman filter weighs the wheels and the matched walls by how sure each is, in each direction by itself. Believing the walls alone let a crowd that walks along drag the map by 40 cm.

- **Correlative, with no first guess.** Decided (19 December 2026). Finds the pose in a search window that fits a lookup grid best. It looks at coarse squares of poses first, and leaves out those that cannot hold the best one, so it finds exactly what trying every pose finds. Loop closure uses it to verify candidates when the graph's estimate has drifted. Decided (24 December 2026): it also runs on every scan of a robot without wheels, and over the whole map to find a lost robot.
- **Takes and gives.** Takes a first guess, usually from odometry. Gives a relative transform and its uncertainty, which becomes an edge in the pose graph.
- **Limits.** ICP refines a guess. The correlative form needs none, but its cost grows with the size of the window: 1 to 2 ms for 1 m, and about a second for a whole floor, which belongs on a thread of its own. A long featureless corridor leaves motion along it undetermined.
- **Follows.** Censi, "An ICP variant using a point-to-line metric" (2008); Olson, "Real-time correlative scan matching" (2009) for the window search; Hess and others (2016) for leaving out squares of poses.

## Pose graph (`graph/`)

The memory of SLAM: every place the robot has been, and every measurement that ties two places together.

$$\min_{x}\;\sum_{(i,j)}e_{ij}(x)^{\top}\,\Omega_{ij}\,e_{ij}(x)$$

- **How it works.** A node is the robot's pose at the moment a scan was kept. An edge is a measurement of one node's pose relative to another, with a weight Ω that says how certain it is. The error e of an edge is the gap between what it measured and what the current node poses imply. The best poses are those that make the weighted sum of squared errors smallest.
- **Two kinds of edge.** Scan-matching edges link consecutive nodes. Loop-closure edges link nodes far apart in time that turn out to be the same place.
- **Where the map is.** The map is not in the graph. Each node keeps its scan, and after a loop the occupancy grid is redrawn from all scans at their corrected poses. Decided (24 December 2026): this happens behind the shown map, 50 scans at a time, and the two are swapped when it is done. There are no submaps. The same code also solves graphs of poses in space, which 3D SLAM will need.
- **Follows.** Lu and Milios (1997); Grisetti, Kümmerle, Stachniss and Burgard, "A tutorial on graph-based SLAM" (2010).

## Gauss-Newton and Levenberg-Marquardt (`solve/`)

The optimisers that minimise the sum above.

- **Gauss-Newton.** Approximate every edge's error as a straight line near the current poses. That turns the problem into one large linear system, which is solved for a correction to all poses at once. Apply it and repeat until the correction is negligible.
- **Levenberg-Marquardt.** The same, with a damping term added. When a step makes things worse the damping is raised, which shortens the step and turns it toward plain downhill. When a step helps, the damping is lowered. It is slower but succeeds from worse starting points.
- **Why it is fast enough.** Each edge touches only two poses, so the linear system is mostly zeros. A sparse Cholesky factorisation in blocks of whole poses exploits that. Decided (24 December 2026): it is the crate's own, about 150 lines in `cholesky.rs`, in place of `nalgebra-sparse` behind a trait. On a graph of 10,000 poses one step takes 63 to 82 ms, against 160 to 210 ms in GTSAM, with the same answer.
- **Edges that may be wrong.** Loop-closure edges use a robust cost (Cauchy's) that limits the pull of any one edge, so a single false closure bends the map less (decided 24 December 2026).
- **Limits.** Both find the nearest minimum, not the best one. The whole graph is solved again each time, so cost grows as the map does.
- **Follows.** Grisetti and others (2010); Levenberg (1944); Marquardt (1963).

## Loop closure (`loop_closure.rs`)

Recognises a place seen before, which is the only thing that removes accumulated drift.

- **How it works.** For each new node, find earlier nodes that are close in estimated position but far back along the path. For each such candidate, match the two scans with the correlative matcher, then refine the match with ICP. If the match is strong, add an edge between the nodes and optimise the graph. The error built up around the loop is then spread back along it and the map snaps into shape.
- **Parameters.** The minimum path distance between the two nodes, the match score required, and a search window that grows with the way driven since the last loop. Decided (24 December 2026): the window is half a metre plus 3 % of that way, and a loop is refused when the scan fits a second place nearly as well. With a fixed window of 5 m about one loop in ten led to the wrong aisle; with these rules none of 850 did.
- **Limits.** If drift has carried the estimate outside the search radius, the closure is missed. Two different places that look alike can produce a false closure, which damages the map badly, so the thresholds are strict. Recognising a place by its appearance with no position estimate is not planned.
- **Follows.** Hess, Kohler, Rapp and Andor, "Real-time loop closure in 2D LIDAR SLAM" (2016).

## The 2D pipeline (`Slam2d`)

Each new scan passes through these steps:

1. The scan is straightened and levelled, and the wheels and the gyroscope give a first guess at the motion since the last one.
2. Scan matching against the last 20 kept scans refines the guess, and the wheels and the walls each have a say, by how sure they are.
3. Once the robot has moved far enough, a node and an edge are added to the graph.
4. Loop closure looks for earlier nodes at the same place and adds an edge for each one verified.
5. When a closure is added, the graph is optimised.
6. The occupancy grid is redrawn from the corrected poses, a part with each scan, behind the one that is shown.
- **Takes and gives.** Takes `Odometry`, `ImuSample`, `LaserScan` and `PointCloud`, each with its time. Gives the current pose, the occupancy grid with the boxes that changed, and the graph for drawing. Decided (1 January 2027): a program can also read every kept scan beside its pose and the edges, in Rust and in Python, and cannot change them. The map can then be used as a graph of places, each with what was seen there. A beam that came back from nowhere frees 5 m only, since glass and black things send no light back (decided 24 December 2026).
- **Proposed.** The 0.10.0 gate compares the estimated path with the simulator's true path, as the root-mean-square position error, against the same figure for odometry alone.
- **Limits.** It assumes a 2D lidar over flat ground. For a walking robot, each scan is levelled with the IMU attitude before matching (gap G9); a robot with a 3D lidar on uneven ground gives it a scan made by cloud to scan instead (decided 21 December 2026). It assumes a static world, though moving obstacles exist in the simulator from 0.9.0 (gap G3). The frontier Explorer in `thunderjaw-nav` drives the robot (gap G2). All three were decided on 19 December 2026.

## Later

3D lidar SLAM, lidar-inertial odometry, and `faer` in place of the crate's own sparse solver if maps outgrow it are deferred until after 1.0.0, as the milestones lists.

So are robots that hand each other pieces of their graphs and join them (decided 1 January 2027). That needs the scans of one robot matched with those of another, and so does working out where two robots stand to each other, which was put after 1.0.0 on 25 December 2026. The two are built together. Until then a program can join graphs itself, from the kept scans, the matcher and `Solve`.
