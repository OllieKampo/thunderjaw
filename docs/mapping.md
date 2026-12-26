# thunderjaw-mapping

Release 0.9.0. A map is the robot's belief about which space is free. Every map type implements `Occupancy`, so a planner runs on a map exactly as it runs on the simulator's true world.

| Map | Type | Stores | Built from | Answers |
| --- | --- | --- | --- | --- |
| Occupancy grid | `OccupancyGrid` | A 2D grid of cells, each with the odds that it is occupied | Laser scans taken from known poses | Is this point or segment free, in the plane |
| Voxel map | `VoxelMap` | The same in 3D, stored only where something has been seen | Point clouds taken from known poses | Is this point or segment free, in space |
| Distance field | `DistanceField` | For each cell, the distance to the nearest obstacle | An existing map | How much clearance a point has |

Decided (24 December 2026). `OccupancyGrid` and `VoxelMap` are the same type in two and in three dimensions, `OccupancyMap`, so one routine updates both. Cells are 5 cm wide unless set otherwise. A map can be saved and loaded with serde. The choices for each part are given below.

## Modules

Every map type implements `Occupancy`, so a planner runs on a map exactly as it runs on the simulator's world. Decided (24 December 2026): the grid and the voxel map are one type, OccupancyMap, with the names OccupancyGrid in the plane and VoxelMap in space. The walk along a beam lives in core. Saving uses serde, behind a feature.

```text
map.rs           OccupancyMap: log-odds cells in blocks; OccupancyGrid in 2D, VoxelMap in 3D
settings.rs      MapSettings: cell size, increments, bounds, thresholds, reach
update.rs        integrating a LaserScan or PointCloud from a known pose; one box for each changed block
answer.rs        the Occupancy trait for maps, and Hopeful, a view in which unknown space is free
distance.rs      DistanceField: full rebuild, and an update around each change with the same result
saved.rs         saving and loading a map, behind the serde feature
```

## Occupancy grid (`OccupancyGrid`)

$$l_{t} = l_{t - 1} + \log\frac{p(\text{occupied} \mid z_{t})}{1 - p(\text{occupied} \mid z_{t})}$$

- **How it works.** Each cell holds a log-odds value l, with zero meaning unknown. A lidar beam says two things: the cells it passed through are probably free, and the cell where it stopped is probably occupied. Each passed cell has a fixed amount subtracted, and the end cell has a fixed amount added. The value is a whole number of thousandths in 16 bits, so f32 and f64 build the same map. A cell changes once in a scan, and an end wins over a pass. A beam stops clearing two cells before its end, so a wall seen at a shallow angle is not rubbed out by its own beams.
- **Why log-odds.** Combining evidence becomes addition, and the value never reaches the dead ends of probability zero or one.
- **Clamping.** Values are held between two bounds, so a cell that has been seen as occupied a thousand times can still be cleared after a few contrary beams. This is what lets the map follow a world that changes.
- **Parameters.** Cell size, the two increments, the two bounds, the thresholds that call a cell free or occupied, and the longest reach of a beam. The map has no fixed size: it grows in blocks, in the plane as in space.
- **Unknown space.** A cell no beam has touched is neither free nor occupied. As proposed, a setting says whether `is_free` treats unknown cells as blocked, which is safe, or as free, which is needed to plan into unexplored space. Decided (22 December 2026): the Occupancy trait also has a query that answers free, occupied or unknown, so the Explorer asks for unknown cells directly, and queries for the distance to the nearest obstacle and for a cost. Decided (24 December 2026): the setting is replaced by a view. The plain free-or-not query always treats an unknown cell as blocked, and hopeful() gives the same map with unknown cells free, so one map serves a careful and an exploring planner at the same time.
- **Limits.** Each cell is treated as independent of its neighbours. The pose of every scan is assumed exact, so pose error smears walls. Correcting that is the job of SLAM.
- **Follows.** Moravec and Elfes (1985); Elfes (1989); Thrun, Burgard and Fox (2005), chapter 9.

## Ray traversal (`cells_between`)

- **How it works.** Given a start and an end, it steps from cell to cell along the line and visits every cell the line touches, in order, with no gaps. The same routine works in 2D and 3D. It lives in thunderjaw-core beside Grid, because the planners walk cells with it too, so there is no raycast.rs.
- **What it is for.** Map updates walk each beam with it. Run the other way, it can predict the range a sensor would read from a given pose in the map. Monte Carlo localisation does not use that: it scores beam end points in the distance field, which is cheaper.
- **Follows.** Amanatides and Woo, "A fast voxel traversal algorithm for ray tracing" (1987).

## Voxel map (`VoxelMap`)

- **How it works.** Space is divided into blocks of voxels. A block is allocated only when a beam first touches it, and blocks are found through a hash of their position. Each voxel holds a log-odds value updated as in the grid.
- **Takes and gives.** Takes a `PointCloud` and the pose it was taken from, and walks one ray per point.
- **Proposed.** A function that flattens a height band of the voxel map into an occupancy grid, so a ground robot with a 3D lidar can use the 2D planners. For 2D SLAM, the decided cloud-to-scan function in cloud does this job from the raw cloud.
- **Limits.** One ray per point is costly for a 3D lidar. Clouds are not thinned first, because that costs more than it saves: points that end in the same cell share one ray. All voxels are one size; octree storage is deferred until after 1.0.0.
- **Follows.** Nießner and others, "Real-time 3D reconstruction at scale using voxel hashing" (2013); Hornung and others, "OctoMap" (2013).

## Scan integration (`update.rs`)

- **How it works.** A scan or cloud is moved into the map's frame using its pose, and each beam is traversed. The answer is a list of boxes, one for each block that changed, which tells the distance field and a planner what to look at again. In 0.9.0 the pose is the simulator's true pose. From 0.10.0 it comes from SLAM.

## Distance field (`DistanceField`)

- **How it works.** A distance transform sweeps the map twice along each axis and leaves in every cell the exact straight-line distance from its middle to the nearest side of an occupied cell. It counts in whole numbers, so the answer is exact. The cost grows in proportion to the number of cells.
- **What it is for.** Three uses. A planner asks for clearance, so a robot with a radius can keep off the walls. Scan matching and localisation score a scan by how far its points land from the nearest obstacle, which gives a smooth cost to optimise. A path can be pushed away from obstacles along the field's slope.
- **Limits.** A full rebuild touches every cell, which can be slow when a lidar changes a large map often. Decided (19 December 2026): the full rebuild ships in 0.9.0 as the reference, and an incremental update that recomputes only cells near a change follows before 1.0.0, checked against the rebuild cell for cell. Changed (24 December 2026): the update ships in 0.9.0 as well, because it is the same code run on a window around each change, and it equals the rebuild cell for cell.
- **Follows.** Felzenszwalb and Huttenlocher, "Distance transforms of sampled functions" (2012); Lau, Sprunk and Burgard, "Efficient grid-based spatial representations for robot navigation in dynamic environments" (2013), for a faster incremental update, should the window prove too slow on large maps.

## Later

Elevation maps for legged robots and octree storage are deferred until after 1.0.0. Graph-based maps are a proposed later addition, as the overview records.
