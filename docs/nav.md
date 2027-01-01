# thunderjaw-nav

Release 0.4.0. **Decided (19 December 2026):** navigation gets its own small crate above `filters`, `planning` and `control`, so that no app wires the loop itself, and SLAM plugs in at 0.10.0 (gap G1 on the algorithms page).

**Decided (23 December 2026):** the Navigator, PoseFusion and the dynamic window planner take the shape described on this page, and the sections below describe it.

## Modules

The crate, its place above filters, planning and control, and its release (0.4.0) were decided on 19 December 2026. The Navigator and PoseFusion take the shape decided on 23 December 2026. Tracks come as core's TrackedObject, so nav does not need the tracking crate. The choices are on the planning, control and nav pages.

```text
goal.rs          Goal: a pose or a point, with arrival tolerances
trip.rs          Trip: what changes on the way; its State is Searching, Driving, Blocked, Turning, Arrived or Failed
navigator.rs     Navigator: settings only; goal in, command out, for any number of trips
search.rs        Search and Found: a search that can run on any thread while the robot drives
localize.rs      PoseFusion over wheels, IMU and GPS, with late readings; a pose can also be handed in, such as from SLAM at 0.10.0
localize/        its two motions, on the level and in space
explore.rs       Explorer (0.10.0, decided): finds where the map ends and sends the nearest reachable frontier to the Navigator
pilot.rs         Pilot and Shift: carries out any order, from a person, a script or link (0.11.0)
aside.rs         one robot goes back when two meet at a narrow door (0.11.0)
parked.rs        keeps the way of a robot clear of others that stand still (0.11.0)
share.rs         FrontierBoard (0.11.0, decided): robots post their claims, poses, ways and a coarse map on one board, so each Explorer skips what is taken or seen; link carries the posts between processes, and from one robot to another they go through the simulator's radio if a scenario has one. How much a robot shares is a setting (decided 1 January 2027). Each robot's pose also reaches the others as a track for the dynamic window planner (decided 22 and 25 December 2026)
```

## Navigator (`navigator.rs`)

The loop every workspace and demo would otherwise write: plan to the goal, follow the path on the latest pose, replan when something changes.

- **How it works.** The Navigator holds settings only. What changes on the way is in a `Trip`, so one Navigator can take many robots. A trip is Searching, Driving, Blocked, Turning, Arrived or Failed, with the reason. The Navigator asks the planner for a path on the current map and feeds a tracker the latest pose at each step. It looks for another way when its path is blocked or the robot is 30 cm off it. While the map only changes elsewhere it looks once a second at most, and takes a new way only if that is a tenth quicker. When nothing leads on it drives up to what blocks it and waits. It gives up after 10 s in one place, or at once when the planner says that there is no path. The planner's typed outcome tells it which, and tells a spent budget, a blocked start or a blocked goal from no path (decided 22 December 2026).
- **Takes and gives.** Takes a `Goal`, a pose each step (from `PoseFusion`, from SLAM after 0.10.0, or ground truth in tests) and anything that implements `Occupancy`, and from 0.9.0 raw points and tracks as well. Gives the tracker's command, and the trip tells its state, path, progress and the reason for any failure. A search can run inside the step, or on any other thread while the robot drives on. The Navigator starts no threads itself.
- **Parameters.** Which planner and which tracker, the robot's radius and the room it keeps beyond that (about three times what the pose is usually off by), the off-path distance, how long it waits before it gives up, how often it looks for a better way, and how long a search may take beside the driving. The arrival tolerances belong to the goal.
- **Limits.** It chooses no goals of its own: from 0.10.0 the Explorer does that. Before 0.9.0 it avoids new obstacles only by replanning. From 0.9.0 the dynamic window planner steers when somebody or something will be near the path in the next 2.5 s, and the tracker does at all other times. How `link`, a script or a person sends it a goal is the job of the Pilot, described under the Explorer (decided 25 December 2026).
- **Follows.** The usual split between a global planner and a local tracker in mobile-robot navigation stacks, rather than one paper.

## PoseFusion (`localize.rs`)

The pose source before SLAM exists. It lands in 0.4.0 and may follow in 0.4.x.

- **How it works.** One type with two motions. On a level floor it is an extended Kalman filter from `thunderjaw-filters` over a planar pose, which predicts from the wheels, with a gyro if there is one. For anything that flies it is the error-state form over a 3D pose, which predicts from the IMU, and wheels help if there are any. GPS corrects both. A late reading is put in its place, up to half a second back, and what came after it is worked out again. A fix that is too far off to be believed is refused, unless no fix has been taken for 20 s.
- **Takes and gives.** Takes a first fix with a heading, then odometry, IMU and GPS readings in any order. Gives a pose, a twist and their covariance for any moment. The covariance is [along the robot's own axes](conventions.md#rotations-and-motion), not the world's. The IMU form wants to see the robot stand still for half a second first.
- **Parameters.** Which motion it follows and the noise of its sensors, where the antenna and the IMU sit, how the GPS wanders if it does, the share of fixes to let through, and how late a reading may come.
- **Limits.** It drifts without GPS or another absolute fix, until SLAM takes over at 0.10.0. A GPS whose error lasts longer than a reading makes it far too sure of itself, unless it is told how the GPS wanders. For that it takes the [models of the filters crate](filters.md#a-gps-that-wanders) (decided 1 January 2027). The wheel form takes the floor to be level.
- **Follows.** Thrun, Burgard and Fox, *Probabilistic Robotics* (2005).

## Explorer (`explore.rs`)

Release 0.10.0. **Decided (19 December 2026):** frontier exploration lives in `thunderjaw-nav` and makes the 0.10.0 gate autonomous (gap G2 on the algorithms page). The details below are proposals.

- **How it works.** A frontier is a run of free cells next to unknown ones, with an unknown square of 0.5 m behind it, in an opening of at least 1 m. So the slits between a lidar's beams, cracks in a wall and the inside of a wall do not count. The Explorer sends the nearest reachable frontier to the Navigator as a goal. It chooses again every second, and as soon as the frontier has been seen from afar. Frontiers shorter than 0.3 m come last, and only if much unknown space lies behind them, because from across a room a door shows through a few beams only. It stops when it can reach no frontier any more.
- **Takes and gives.** Takes the occupancy grid (from SLAM at 0.10.0) and the robot's pose. Gives goals to the Navigator and reports when the map is complete.
- **Parameters.** The shortest frontier, how much unknown space lies behind one, how wide an opening is (0.8 m in the Fleet demo; whether it should follow from the robot's width is tried when 0.10.0 starts, decided 25 December 2026), how much further a robot drives to look where no other is going, and how often it chooses. There is no limit on distance or time: the program sends a stop.
- **Limits.** Nearest-first is simple but wanders more than planners that weigh how much each frontier would reveal. It is 2D only, on the occupancy grid. Until 0.11.0, robots explore alone. Decided (19 December 2026): from 0.11.0 Explorers on several robots claim frontiers on one shared board (FrontierBoard, in nav; link carries it between processes), so each skips frontiers another robot has taken (question D4 on the demos page). Decided (25 December 2026): on that board they also tell each other their pose, the next 5 m of their way, and what they have seen, as a coarse map in squares of 10 cm. With claims alone three robots were hardly faster than one, and some never finished. A claim counts until the robot's next post, or until nothing has been heard from it for 10 s. Since 1 January 2027 a pose counts for less, and how a team copes with lost messages is [below](#what-robots-tell-each-other-sharers).
- **Follows.** Yamauchi, "A frontier-based approach for autonomous exploration" (1997).

**Decided (25 December 2026):** what counts as a frontier and what robots tell each other, as above and [below](#what-robots-tell-each-other-sharers). A `Pilot` in `nav` carries out every order a robot is given, whether it comes from a person, a script or `link`: a speed, a place, a pose, exploring or a stop. When two robots meet at a door too narrow for both, one goes back to the nearest place out of the other's way and lets it through. In trial code one robot saw all of an unknown office in 97 s and three together in 46 s.

## What robots tell each other (`share.rs`)

Release 0.11.0. A robot posts a few times a second, and the others keep what they heard on a `FrontierBoard`. **Decided (1 January 2027):** the points below, so that a team still works when messages get lost in the simulator's [radio](sim.md#radio-between-robots-radiors).

- **How much is shared** is a setting with three levels: where a robot is and the next metres of its way, that and what it claims, or those and its map. The size of the map's squares is a setting too. Squares of 5 cm, the map's own, are the full map, and bigger ones take less data.
- **A board for each robot.** Robots that share one board hear each other perfectly, so with a radio each has its own.
- **What was lost is sent again.** A post carries only the parts of the map that changed. Each robot therefore says what it has heard so far, and a part is sent again until the other one has it. A robot that comes back into range catches up in this way. In the trial code a part was sent once.
- **Old news.** A robot steers by where another one said it was for 1 second, a first value that the lab can tune. After that it goes by its own lidar alone. A claim still counts for 10 seconds. In the trial code a silent robot was taken to drive straight on for all of those 10 seconds.
- **When maps disagree,** a robot goes by its own map. Where that knows nothing, a wall that any robot saw counts for more than free floor that others saw.
- **Not worth a look.** Some places stay unknown for ever, such as the inside of a wall. They get a mark of their own, so that no other robot drives there and none takes them for a wall. The trial code posted them as walls.

Three robots explored three offices and four halls in the trial code, one run each, knowing their true poses. All had seen the whole place after 48 s on average with a perfect radio. With a radio of 8 m that walls block it took them 86 s, and 58 s when lost parts were sent again. With a radio that needs line of sight at any distance it took 80 s, and 54 s by the rules above. When 70 % of the posts got lost, robots ran into each other in one of the seven places, and in none when a pose counted for 1 second. Two robots' maps disagreed on 1.6 % of the squares that both had seen, in eight offices with sensor faults on. In 92 % of those, something stood there or within 12 cm.

Settled when 0.11.0 opens: how a robot says what it has heard, whether it passes on what it heard from a third one, and which sizes of squares are worth offering. A door of 1 m can close on a map with coarse squares.
