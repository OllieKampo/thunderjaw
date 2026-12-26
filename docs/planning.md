# thunderjaw-planning

Release 0.4.0. Six planners answer the same question, a collision-free path from start to goal, and return the same `Plan`: the path and the statistics of the search that found it.

| Planner | Family | Path it returns | When the world changes | Suits |
| --- | --- | --- | --- | --- |
| A\* | Grid search | Shortest on the grid, limited to 45-degree headings | Searches again from scratch | A known, static map |
| Theta\* | Grid search, any angle | Close to the true shortest path, at any heading | Searches again from scratch | Open spaces, where grid paths zigzag |
| D\* Lite | Grid search, incremental | The same path as A\* | Repairs only the part of the search that changed | A robot finding obstacles as it drives |
| RRT | Sampling, tree | A valid path, jagged and not short | Grows a new tree | A fast first answer in continuous space |
| RRT\* | Sampling, tree | Approaches the shortest path as samples grow | Grows a new tree | Quality, when there is time to keep sampling |
| PRM | Sampling, roadmap | Shortest along the roadmap | Roadmap must be rebuilt | Many queries in one static world |

## Modules

Every planner implements `Planner` and reports the same statistics, which is what lets the Planning workspace compare them side by side.

**Decided (23 December 2026):** the planner interface, the plain map of cells and the three grid planners take the shape described on this page. On the same day, so do the three sampling planners, inflation, smoothing and the speed profile. The choices are on the planning, control and nav pages.

```text
plan.rs          Planner, Route, Request, Budget, Plan, NoPlan and its reasons, SearchStats (nodes opened, questions asked), Step
cell_map.rs      CellMap: a plain map of free and blocked cells, drawn or from an array
grid/            all three in 2D and 3D
├── lattice.rs      the cells and the moves between them, as all three see them
├── forward.rs      the search that A* and Theta* share
├── astar.rs
├── theta_star.rs
└── dstar_lite.rs   repairs its path as the map changes
sample/          all three in 2D and 3D
├── rrt.rs
├── rrt_star.rs     grows from the goal, and goes on improving while the robot drives
└── prm.rs          Prm builds a Roadmap, which is a planner itself
near.rs          the nearest of a growing set of points; stays inside the crate
smooth.rs        Smooth: looks for the path that is quickest to drive, with a curve at each turn
inflate.rs      Inflated: grows the obstacles of any Occupancy by the robot's radius, and can wish for more room
profile.rs      SpeedLimits: speed profile along a path, limited by acceleration and curvature
local/
└── dwa.rs       DynamicWindow: picks velocities that follow the path and stay clear of sensed obstacles and of tracked ones moved ahead at their velocity (0.9.0)
```

## What every planner shares

- **Decided (23 December 2026):** the planner interface and the three grid planners take the shape described on this page.

**Decided (23 December 2026):** the three sampling planners, inflation, smoothing and the speed profile take the shape described on this page.

**One trait.** `Planner::plan` takes a request, anything that implements `Occupancy`, and a budget. The request holds a start, a goal, a tolerance and the bounds that no path leaves. A planner therefore runs unchanged on the simulator's true world, on an occupancy grid and on a voxel map, and different planners fit in one list.

**One outcome.** A search gives a plan, or a reason why there is none, with the way toward the goal beside it where the search began at the start. The reasons are no path, a blocked start, a blocked goal, a spent budget, a stopped search and a cell size that does not fit the bounds.

**One budget.** The budget counts nodes, so a run repeats exactly, and holds a `stop` that is asked now and then. A time limit is one such `stop`.

**A route.** A planner holds settings only. What it keeps from one search to the next is a `Route` beside it, which takes the boxes that have changed. A planner that keeps nothing plans again from the beginning, so the Navigator treats all planners alike.

- **Grid planners need a grid.** `Occupancy` answers questions about points and segments, so A\*, Theta\* and D\* Lite take a cell size. A move between two cells is free only if its whole line is free, and a diagonal one also needs both cells beside it. A path begins exactly on the start and ends exactly on the goal, or within the tolerance. Where a world knows its clearance, the planners use it to ask fewer questions, so a map's clearance must never be too large. Whether a path may cross unknown cells is up to the map, through `is_free`.

**2D and 3D.** Decided (19 December 2026): A\* and Theta\* work over 2D and 3D grids alike, so they plan on the voxel map and for the quadrotor. Changed (23 December 2026): D\* Lite works in 3D as well, where it takes no extra code. The 3D form is used from 0.5.0 (moved from 0.4.0, decided 21 December 2026) on a 3D grid over the simulator's true world, which is how the quadrotor flies the Drone slalom, and on the voxel map from 0.9.0.

**A plain map.** `CellMap` holds free and blocked cells, for the drawn world of the Planning workspace and for NumPy arrays, until the occupancy grid arrives at 0.9.0. How space is cut into cells is `Grid` in `core`, which the maps use as well.

- **Sampling planners need a generator.** RRT, RRT\* and PRM draw from a seeded generator, so a seed repeats a search exactly.
- **Statistics (**`SearchStats`**).** Nodes opened and questions put to the world, reported the same way by all six. The path length is on the plan. Time is measured by whoever calls, so the same search gives the same numbers anywhere. A search can also be watched node by node, so the Planning workspace can replay it.
- **Limits.** Planners find positions, not headings or speeds, and treat the robot as a point. From 0.4.0 a wrapper around any Occupancy grows obstacles by the robot's radius, so the point's path keeps the robot off the walls (gap G5). It works nothing out ahead, so a change in the world costs it nothing. It can also ask for room beyond the radius, which is a wish that gives way in a narrow door. A differential-drive or omni robot can follow any such path. An Ackermann robot may not be able to, because nothing bounds the path's curvature. Planners that respect turning limits (Hybrid A\*, state lattices) are deferred until after 1.0.0.

## A\* (`grid/astar.rs`)

The reference shortest-path search.

- **How it works.** The search keeps a queue of cells ordered by cost so far plus an estimate of the cost remaining. It repeatedly takes the cheapest cell and looks at its neighbours. When the estimate never overstates the true remaining cost, the first path to reach the goal is the shortest.
- **Proposed.** Eight neighbours per cell, with diagonal moves costing the square root of two and not allowed to cut an obstacle's corner. The estimate is the octile distance. In 3D a cell has 26 neighbours, with moves costing 1, the square root of two or the square root of three, and the estimate is the 3D form of the octile distance.
- **Parameters.** Cell size, and a weight on the estimate. A weight above one finds a path faster and gives up the guarantee that it is shortest.
- **Limits.** The path follows grid directions, so it can be up to about 8 percent longer than the true shortest path and has needless turns. Memory grows with the area searched.
- **Follows.** Hart, Nilsson and Raphael (1968).

## Theta\* (`grid/theta_star.rs`)

A\* that is allowed to cut straight across cells.

- **How it works.** In A\* a cell's parent is always a neighbour. In Theta\*, when a cell is reached, the search checks whether it can see its parent's parent in a straight line. If it can, it links to that cell directly and skips the corner.
- **Takes and gives.** Uses `is_segment_free` for the line-of-sight test. Gives a path whose turns sit only at obstacle corners.
- **Limits.** One line-of-sight test per link makes it slower than A\*. The path is close to the true shortest but not guaranteed to be it.
- **Follows.** Nash, Daniel, Koenig and Felner, "Theta\*: any-angle path planning on grids" (2007).

## D\* Lite (`grid/dstar_lite.rs`)

A search that remembers its work, for a robot whose map keeps changing.

- **How it works.** The search runs backward from the goal to the robot and keeps two cost values per cell. When a cell becomes blocked or free, only cells whose values no longer agree are put back in the queue, and the search resumes from there. As the robot moves, a running offset keeps the queue valid without re-sorting it.
- **Takes and gives.** Its `Route` takes the robot's place and the boxes that changed since the last call. A change close to the goal, or a new goal, begins a new search. A search whose budget ran out carries on at the next call. A change that is not reported goes unnoticed.
- **What it enables.** Driving toward a goal through a world that is discovered on the way, replanning at each new obstacle for a fraction of the cost of a fresh search.
- **Limits.** The path has the same grid shape as A\*. In 0.4.0 the only changing map is one a person draws on. Its real use starts in 0.9.0, when a lidar updates an occupancy grid.
- **Follows.** Koenig and Likhachev, "D\* Lite" (2002).

## RRT (`sample/rrt.rs`)

A tree that grows outward from the start until it touches the goal.

- **How it works.** Pick a random point. Find the tree node nearest to it, with a small point index of Thunderjaw's own that grows with the search. Step from that node toward the point by a fixed distance, and keep the new node if the segment is free. A small share of the samples are the goal itself, which pulls the tree toward it.
- **Parameters.** Step size, goal bias, goal tolerance, and a limit on the samples. When the samples run out, the outcome is a spent budget and never "no path", because a random search cannot know that there is none. The same holds for RRT\* and PRM.
- **Limits.** It finds a path if one exists and it runs long enough, but the path wanders and must be smoothed. Narrow gaps are hard to hit by chance.
- **Follows.** LaValle (1998); LaValle and Kuffner (2001).

## RRT\* (`sample/rrt_star.rs`)

RRT that keeps improving its tree.

- **How it works.** The tree grows from the goal. Each new node does two extra things. It picks as its parent the nearby node that gives the cheapest route to the goal, not simply the nearest. It then checks whether any nearby node would be cheaper if routed through the new node, and rewires those that would. How many neighbours it looks at follows from the size of the tree. Once it has a path, it samples only where a shorter one can lie.
- **What it gives.** The path cost falls toward the optimum as samples are added, and the search can be stopped at any time for the best path so far, through the budget and stop signal that every planner takes (decided 22 December 2026). A path that was cut short says so. Because the tree grows from the goal, its route keeps improving the path while the robot drives, and a change in the world removes only the branches that it blocks.
- **Limits.** Each sample costs more than in RRT, and the approach to the optimum is slow in large spaces.
- **Follows.** Karaman and Frazzoli, "Sampling-based algorithms for optimal motion planning" (2011); Gammell, Srinivasa and Barfoot, "Informed RRT\*" (2014), for where it samples.

## PRM (`sample/prm.rs`)

A road network built once and searched many times.

- **How it works.** The build phase scatters random free points and links each to its nearest neighbours wherever the segment between them is free. A query connects the start and the goal to the network and runs a shortest-path search over it.
- **Parameters.** Number of samples. The number of neighbours follows from it.
- **What it enables.** Many robots or many goals in one world share one roadmap. A roadmap that has been built is itself a planner. A roadmap is also a graph of places and links, the same shape as the graph-based maps proposed for `thunderjaw-mapping`.
- **Limits.** When the world changes, its route closes the links that are blocked and opens those that are free again, but it builds no new ones. Path quality depends on how densely the space was sampled, and a narrow door can be missed.
- **Follows.** Kavraki, Švestka, Latombe and Overmars (1996).

## Path smoothing (`smooth.rs`)

Turns a planner's raw path into the one that a robot drives quickest, which is not always the shortest.

- **How it works.** It changes the path at random, a little at a time: it cuts a stretch short, moves a turn, makes one turn out of two, or drops one. It keeps a change if the path is still free and the robot would arrive sooner within its speed limits.
- **Curves.** Each turn gets the largest free curve that fits, whose bend grows from nothing and fades to nothing, so the heading changes gradually. A turn with no room for a curve stays sharp. A smoother that only takes shortcuts and then fits curves makes paths that are shorter and no quicker, because a shortest path touches the corners and leaves no room inside its turns.
- **Takes and gives.** Takes a plan, the robot's speed limits and an `Occupancy`. Gives a `Path` of poses, each with a heading along the curve.
- **Limits.** The result carries no speeds, which the speed profile below adds. It does not guarantee a car's smallest turning circle, and it hardly ever moves a path into another corridor.
- **Follows.** Geraerts and Overmars, "Creating high-quality paths for motion planning" (2007).

## Speed profile (`profile.rs`)

Gives every place on a path the fastest speed that the robot can have there, for the trackers to follow. It was decided on 19 December 2026 that it joins `planning` in 0.4.0 (gap G6).

- **How it works.** Each turn gets a speed from the circle that fits it, by the robot's limits on sideways acceleration and turn rate. One pass backward makes sure that the robot can always slow down in time, and one pass forward that it can speed up as fast as asked. A sharp turn is driven on a circle that leaves the corner by 2 cm at most, so the robot does not have to stop.
- **Parameters.** Top speed, speeding up, slowing down, sideways acceleration, turn rate, how far a sharp turn may be missed, and the spacing between speeds. Smoothing uses the same limits.

## Later

Hybrid A\*, state lattices and other local planners are deferred until after 1.0.0, as the milestones lists. One local planner comes earlier, below.

## Dynamic window (`local/dwa.rs`)

Release 0.9.0. **Decided (19 December 2026):** one local planner comes forward to sit beside moving obstacles (gap G4 on the algorithms page). The details below were decided on 23 December 2026.

- **How it works.** Each step it tries about 340 ways to go on. Each one turns to a direction and then goes straight at one speed, within what the robot can speed up, slow down and turn. It rolls each one forward for 2.5 s, among obstacles that stand still and tracked ones moved ahead at their velocity, and takes the quickest from which the robot can still come to a stop in time. A way that passes close to something costs a little more time.
- **Takes and gives.** Takes the robot's state and limits, the path from the global planner, recent obstacle points from lidar or the map, and tracked obstacles with their velocities, which the Navigator passes on from the tracker. Gives a velocity command.
- **Parameters.** How far it looks ahead and in which steps, how many directions and speeds it tries, the room it would like to keep and what that is worth, the size of a tracked thing, and what the robot can do: back away, slide, climb, and its smallest circle.
- **Limits.** It looks only a short way ahead, so it can stall in a dead end, which is when the Navigator replans globally. Decided (21 December 2026): tracked obstacles come with their velocities, and the planner predicts each at constant velocity over its horizon. An obstacle with no track is treated as still within one step, and a person who turns sharply breaks the forecast. Added on 23 December 2026: the robot must also be able to stop if a tracked person stops anywhere on their way. Raw points within 0.6 m of a track belong to it, and every track is taken to be 0.4 m in radius.
- **Follows.** Fox, Burgard and Thrun, "The dynamic window approach to collision avoidance" (1997), but with a turn and a straight line in place of one velocity held, and with time in place of three weights.
