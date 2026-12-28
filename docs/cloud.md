# thunderjaw-cloud

Release 0.9.0. The crate is a set of functions over the `PointCloud` type from `core`. A typical pipeline runs them roughly in the order of this table.

| Function | Module | Gives | Typical use |
| --- | --- | --- | --- |
| Scan and depth conversion | `convert.rs` | A point cloud from a laser scan or a depth image | Bringing 2D lidar and depth cameras into the rest of the crate |
| Nearest-neighbour index | `index.rs` | The k nearest points, or all points within a radius | Underneath every other function |
| Voxel downsampling | `filter/voxel.rs` | A thinner cloud of even density | The first step, to cut the cost of all later ones |
| Outlier removal | `filter/outlier.rs` | The cloud without stray points | Cleaning sensor noise |
| Normal estimation | `normals.rs` | A surface direction at each point | Needed by point-to-plane ICP |
| RANSAC plane fitting | `segment/plane.rs` | A plane and the points on it | Finding and removing the ground |
| Euclidean clustering | `segment/cluster.rs` | Groups of points that belong together | Separating objects once the ground is gone |
| ICP | `register/icp.rs` | The transform that aligns one cloud to another | Scan-to-scan motion, and fusing scans |

**Decided (24 December 2026).** Filters and fits answer with the numbers of the points they keep, and `PointCloud` has `select` and `without` to apply them. `CloudIndex` owns its cloud. A `PointCloud` remembers where the sensor was. The crate has its own small solver for symmetric 3 by 3 and 6 by 6 matrices, because nalgebra's gave NaN in f32 on flat scans. It runs on one thread for now. The choices for each function are given below.

## Modules

Functions over the `PointCloud` type from `core`. The crate adds processing, not a second container. Decided (24 December 2026): PointCloud in core keeps where the sensor was, beside its points, normals, intensities and ages, because normals, stray points, clusters and maps all need to know. Settings are plain structs with a method that does the work, such as Voxels, RadiusOutliers, Normals, PlaneFit, Clusters, Icp and ToScan.

```text
index.rs         CloudIndex: a cloud, with nearest and radius queries over it
tree.rs          the k-d tree underneath, which nothing outside the crate sees (decided 27 December 2026)
filter/
├── voxel.rs     voxel downsampling
└── outlier.rs   statistical and radius outlier removal
normals.rs       normal estimation from local neighbourhoods, in space or on a flat scan
segment/
├── plane.rs     RANSAC plane fitting
├── cluster.rs   Euclidean clustering
└── groups.rs    the disjoint set underneath (decided 27 December 2026)
register/
├── icp.rs       point-to-point and point-to-plane ICP
└── result.rs    Registration: transform, fitness, how firmly the surfaces hold it, iterations
eigen.rs         eigenvalues of small symmetric matrices, by Jacobi's method
convert.rs       LaserScan and depth image to PointCloud, and undoing the bend of a sweep (0.9.0); PointCloud to LaserScan from a band above the ground (0.10.0)
```

## Scan and depth conversion (`convert.rs`)

Release 0.9.0. **Decided (19 December 2026):** scan-to-cloud and depth-to-cloud functions in `cloud`, so that sensor data reaches the cloud functions and the maps without user code (gap G16 on the algorithms page). The details below are proposals.

- **How it works.** Scan to cloud turns each beam of a `LaserScan` into a point at its range and angle, skipping beams with no return. Depth to cloud casts each pixel of a `DepthImage` back through the camera's intrinsics to a point at its depth. Both give points in the sensor's frame, and the frame tree moves them into the robot's.
- **Takes and gives.** Takes a `LaserScan` or a `DepthImage`. Gives a `PointCloud`.
- **Parameters.** Range limits, and for depth images a pixel stride that thins the cloud as it is made.
- **Limits.** Both treat what they are given as taken at one instant. A real sweep takes time and bends while the sensor moves. A function called steady undoes that from the sensor's velocity and the age of each point (decided 24 December 2026). It assumes that the velocity stays the same during the sweep.
- **Cloud to scan (0.10.0).** Decided (21 December 2026): a function in `cloud` keeps the points of a 3D lidar cloud that lie in a band above the ground under the robot and gives them as a 2D `LaserScan`, so a walking robot on uneven ground can use 2D SLAM; Errand's quadruped carries a 3D lidar for this. How it works (decided 24 December 2026): the cloud is levelled with the IMU attitude, then each beam direction is walked outward. Points count as ground while they rise by less than 0.5 m for each metre along. The nearest point between 0.15 m and 0.8 m above the ground next to it gives that beam's range. All three numbers are settings.

## Nearest-neighbour index (`CloudIndex`)

- **How it works.** A k-d tree of the crate's own, built once per cloud (decided 27 December 2026). The tree splits space on one axis at a time, so a query visits a number of nodes that grows with the logarithm of the cloud's size.
- **Limits.** The tree is immutable, so a changed cloud needs a new tree. The index owns its cloud, so the two cannot come apart.
- **Follows.** Friedman, Bentley and Finkel, "An algorithm for finding best matches in logarithmic expected time" (1977).

## Voxel downsampling (`filter/voxel.rs`)

- **How it works.** Space is cut into cubes of a set size, and all points in a cube are replaced by their average.
- **Why it matters.** A lidar cloud is dense near the sensor and sparse far away. Downsampling evens that out and can cut the point count by ten times or more.
- **Parameters.** The cube size, which is also the finest detail that survives.

## Outlier removal (`filter/outlier.rs`)

- **Statistical.** For each point, take the average distance to its k nearest neighbours. Points whose average is far above the cloud's typical value are removed.
- **Radius.** A point with fewer than a set number of neighbours inside a radius is removed. The radius grows with the distance from the sensor (decided 24 December 2026), as the points of a lidar spread out.
- **Limits.** The statistical filter thins out the sparse far end of a lidar cloud, so its threshold has to suit the sensor. The radius filter keeps the far end if its radius grows as fast as the points spread.
- **Follows.** Rusu and others, "Towards 3D point cloud based object maps for household environments" (2008).

## Normal estimation (`normals.rs`)

- **How it works.** For each point, gather its neighbours and find the direction in which they are spread least. That direction is the surface normal. Its sign is then flipped to face the sensor. Where the neighbours do not settle a direction to within 0.05 rad, the normal is zero and ICP leaves the point out (decided 24 December 2026). A flat scan can have normals too, each across the line through its neighbours.
- **Parameters.** The neighbourhood size, 20 points within 1 m: too small is noisy, too large rounds off corners. How sure a normal has to be.
- **Follows.** Hoppe and others, "Surface reconstruction from unorganized points" (1992).

## RANSAC plane fitting (`segment/plane.rs`)

Finds the largest plane in a cloud even when most points are not on it.

- **How it works.** Pick three points at random and form the plane through them. Count how many points lie within a set distance of it. Repeat, keep the plane with the most support, and refit it to all its supporting points.
- **Parameters.** The distance threshold and the number of tries, with a seeded generator.
- **What it is for.** The ground is the largest plane within 0.2 rad of level (decided 24 December 2026), because in a room a wall can be larger. Removing it leaves the obstacles. Running again on the remainder finds walls.
- **Limits.** It finds one plane per run, and it assumes the ground is flat.
- **Follows.** Fischler and Bolles (1981).

## Euclidean clustering (`segment/cluster.rs`)

Groups points that are close to one another.

- **How it works.** Join every point with the points within a distance of it, so a group is every point that can be reached in steps no longer than that distance. The distance grows with range. A small disjoint set of the crate's own keeps track of which points belong together (decided 27 December 2026). Groups that are too small are dropped.
- **What it enables.** With the ground removed, each cluster is one object. Each gives a `Detection`, which connects lidar to the tracker. A lidar sees only the near side of a thing, so the detection lies 0.45 of the seen width behind the points, with a deviation of 0.2 widths that way and 0.1 across (decided 24 December 2026).
- **Limits.** Two objects closer than the distance merge into one, so people who walk side by side can count as one.
- **Follows.** Rusu, *Semantic 3D Object Maps for Everyday Manipulation in Human Living Environments* (2009); Tarjan, "Efficiency of a good but not linear set union algorithm" (1975) for the disjoint set.

## ICP (`register/icp.rs`)

Iterative closest point: slides one cloud onto another.

Each iteration runs four steps:

1. For each point of the moving cloud, find the nearest point of the fixed cloud.
2. Drop pairs that are too far apart to be the same surface, and let pairs count for less the further apart they are. The first steps look 1 m far, and once the clouds lie well the last ones look 0.2 m far.
3. Find the rigid transform that brings the remaining pairs closest together.
4. Apply it, and stop when the change is small.
- **Point-to-point.** Step 3 minimises the distance between paired points. It has a closed-form solution.
- **Point-to-plane.** Step 3 minimises each moving point's distance to the surface at its partner, using the partner's normal. Flat surfaces are then free to slide along each other, which converges in fewer iterations on walls and floors.
- **Takes and gives.** Takes two clouds and a first guess. Gives a `Registration`: the transform, how well the clouds fit, the iterations used, how firmly the surfaces hold the pose in each direction, and how many directions nothing holds. The firmness gives a covariance, which is the weight of an edge in the pose graph (decided 24 December 2026).
- **Parameters.** The wide and the close pairing distance, the iteration limit, the stopping tolerance, and the share of the surfaces that has to face a direction to hold it.
- **Limits.** It refines a guess and does not find one. From a poor start it settles on a wrong alignment and reports it with confidence. In a long corridor or on open ground, the geometry does not pin down motion along the corridor. The result then keeps what the first guess says about that direction, and says that nothing holds it (decided 24 December 2026). A few shelves that all look alike can still hold it in the wrong place.
- **Follows.** Besl and McKay (1992); Chen and Medioni (1992); Arun, Huang and Blostein (1987) for the closed form; Rusinkiewicz and Levoy, "Efficient variants of the ICP algorithm" (2001).

## Later

Generalised ICP, NDT, and PLY and PCD file support are deferred until after 1.0.0, as the milestones lists.
