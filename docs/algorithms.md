# Algorithms

This page and the crate pages describe every algorithm and model planned up to 1.0.0: what it does, how it works, what it takes and gives, its limits, and the reference it follows. This page is the summary across crates, and each crate's page holds the detail.

## How to read these pages

| Pages | Releases |
| --- | --- |
| [core](core.md), [sim](sim.md), [link](link.md) | 0.1.0, 0.2.0, 0.11.0, with sensors added through 0.9.0 |
| [filters](filters.md), [tracking](tracking.md) | 0.3.0 |
| [planning](planning.md), [control](control.md), [nav](nav.md) | 0.4.0 |
| [dynamics](dynamics.md), [gym](gym.md) | 0.5.0 to 0.8.0 |
| [cloud](cloud.md), [mapping](mapping.md), [slam](slam.md) | 0.9.0, 0.10.0 |

- **What is planned and what is proposed.** The list of algorithms and the release each lands in come from the milestones and the crate pages. The variant, the parameters and the reference named for each algorithm are proposals, to be settled as each crate is built. Nothing on these pages is marked Decided unless it carries a date.
- **What each entry holds.** The type or module that implements it, its release, what it does, how it works, what it takes and gives in the shared types, its main parameters, its limits, and the paper or textbook it follows.
- **Release numbers follow the milestones.** "Later" means after 1.0.0, as listed there.
- **Choices with real alternatives are collected.** Where two reasonable variants lead to different results, the entry names the proposed one and the choice is listed under Algorithm choices on this page.
- **References are named from memory.** Each is checked against the source when its crate is built, because the module docs must cite it.

## The loop the algorithms form

```mermaid
flowchart LR
    sense["1. Sense<br/>sim sensors, with noise<br/>scans, clouds, IMU, detections"] --> perceive["2. Perceive<br/>cloud, tracking<br/>clean clouds, objects, tracks"]
    perceive --> estimate["3. Estimate and map<br/>filters, mapping, slam<br/>a pose and a map of free space"]
    estimate --> plan["4. Plan<br/>planning<br/>a collision-free path"]
    plan --> control["5. Control<br/>control, or a trained policy<br/>velocity or joint commands"]
    control --> act["6. Act<br/>sim robots, dynamics<br/>true motion in the world"]
    act --> sense
    training["Training<br/>gym trains the policy"] -.-> control
    outside["Outside system<br/>goals and commands, via link"] -.-> plan
```

The top row turns sensor data into a pose and a map, and the bottom row turns those into motion that the sensors then see. In each box the grey line names the crates and the line under it names what the stage hands on. The two dashed boxes feed the loop from outside it. Every hand-off is a type from `thunderjaw-core`, which is why any stage can be swapped or run alone.

## What each release adds

The loop first closes at 0.4.0, a robot first walks at 0.7.0, and from 0.10.0 a robot can run with no ground truth anywhere in the loop.

| Release | Algorithms and models that land | What can be built once it ships |
| --- | --- | --- |
| 0.1.0 | Transforms, frames and the frame tree, integer time, seeded noise; the shared velocity command | A Rust program that knows where each of a robot's frames is from any other, with noise that repeats from a seed |
| 0.2.0 | World and ray casting, fixed-step clock; differential-drive, Ackermann and omni robots; wheel odometry, IMU, GPS and 2D lidar; scenarios with scripts and pass conditions, recording and replay; collision stops; one command type for the shell's controls | A robot driven by script through a world, with noisy sensors, the same every run |
| 0.3.0 | Kalman, extended and unscented Kalman filters, particle filter, error-state EKF, low-pass and complementary filters, with a 3D attitude form; three target motion models, gating, nearest-neighbour and global-nearest-neighbour association, Hungarian assignment, track management; moving targets, the detection sensor and the beacon sensor; lab's experiment runner, seed sweeps, grid and random search | A robot that knows where it is from fused sensors, and a 3D attitude from an IMU. Many targets followed through misses, false alarms and crossings |
| 0.4.0 | A\*, Theta\*, D\* Lite, RRT, RRT\*, PRM, path smoothing; PID, LQR, pure pursuit, Stanley; obstacle inflation, speed profiles; the Navigator; pendulum and cart-pole; the seeded world generator; CMA-ES and Gaussian-process Bayesian optimisation in lab | A robot that plans through a known world and drives the path on its own pose estimate. A balanced cart-pole |
| 0.5.0 | Spatial algebra, recursive Newton-Euler, composite rigid body and articulated body algorithms, integrator, joint damping and rotor inertia, MJCF and URDF loading; the rigid-body quadrotor and A\* and Theta\* on 3D grids, moved from 0.4.0 (decided 21 December 2026); a radar and a turning camera (decided 1 January 2027) | A jointed robot that swings and falls correctly, with no ground yet. A quadrotor flying a 3D path over a grid of the true world. A station that tracks several drones |
| 0.6.0 | Collision detection against ground, walls and boxes, contact solver, actuator model, height-field terrain, joint range limits, leg inverse kinematics; joint encoders and foot contact; pushes in scenario scripts | A legged robot that stands, falls and lands on realistic motors, and holds poses set by inverse kinematics |
| 0.7.0 | Lockstep robot interface, log replay, disturbances, gait measures, leg odometry; successive halving in lab | A quadruped walking under a policy trained elsewhere, pushed and measured |
| 0.8.0 | Environments, batched stepping, randomisation, the velocity-tracking task | A walking policy trained in Thunderjaw |
| 0.9.0 | 3D lidar and depth camera; moving obstacles, with person-shaped movers; nearest-neighbour index, voxel downsampling, outlier removal, normals, RANSAC planes, clustering, ICP, scan-to-cloud and depth-to-cloud conversion; occupancy grid, voxel map, ray traversal, distance field; dynamic window local planner, fed tracked obstacles with velocities; Pareto search in lab | A map built from lidar at known poses, and planning on that map. Objects picked out of a point cloud |
| 0.10.0 | Monte Carlo localisation, IMU-levelled scans, scan matching, pose graph, Gauss-Newton and Levenberg-Marquardt, loop closure, the 2D pipeline; SLAM as the Navigator's pose and map source; the frontier Explorer | A robot that maps a place it has never seen and navigates it using only its own sensors |
| 0.11.0 | Commands, telemetry, sessions, outside clock control; shared frontiers between Explorers; a radio between robots that loses messages, also by the data sheet of a real one | Several robots commanded by an outside program, and a team that explores while it cannot always hear each other |
| 1.0.0 | None | The same set, frozen and documented |

## What the planned set can build

The value of one set of types is that algorithms chain. Each row is a capability that comes from joining parts already planned, with the first release at which every part exists. The last column names anything missing, and the Gaps section covers each.

| Capability | Chain | From | Held back by |
| --- | --- | --- | --- |
| A fused pose estimate | Wheel odometry, IMU and GPS into an EKF or UKF | 0.3.0 | Nothing. The error-state EKF (G8) and the 3D attitude filter carry rotations from 0.3.0 |
| Tracking many targets | Detection sensor, gating, global nearest neighbour, track management | 0.3.0 | Nothing |
| Driving to a goal in a known world | True world, A\* or Theta\*, smoothing, pure pursuit, with the pose from the EKF | 0.4.0 | Nothing: obstacle inflation (G5) and speed profiles (G6) arrive in the same release |
| Balancing an unstable system | Cart-pole state, Kalman filter, LQR | 0.4.0 | Nothing |
| Walking under a learned policy, with pushes and rough ground | Dynamics, contact, actuators, the quadruped's own loop | 0.7.0 | Nothing in Thunderjaw; the policy comes from MuJoCo |
| Training a walking policy | Batched environments, randomisation, velocity task, RSL-RL | 0.8.0 | Nothing; the learner is RSL-RL's |
| Building a map and planning on it | Lidar, occupancy grid, any planner | 0.9.0 | Poses come from ground truth until 0.10.0 |
| Replanning as obstacles are found | Lidar, occupancy grid, D\* Lite, pure pursuit | 0.9.0 | Nothing: obstacle inflation arrives in 0.4.0 (G5) |
| Tracking objects seen by lidar | 3D lidar, ground removal by RANSAC, clustering, tracker | 0.9.0 | None: moving obstacles arrive in the same release (G3) |
| Finding itself on a known map | Monte Carlo localisation from a uniform start | 0.10.0 | Nothing |
| Navigating with no ground truth | SLAM for pose and map, planner and path tracker, joined by the Navigator | 0.10.0 | None: the Navigator (G1) and the Explorer (G2) are both planned |
| A walking robot that navigates | Planner, pure pursuit, a velocity command into the gait policy, dynamics | 0.8.0 with true pose, 0.10.0 with SLAM | Scans are levelled with the IMU attitude from 0.10.0 (G9). Leg odometry gives the motion guess from 0.7.0 (decided 21 December 2026) |
| Flying a path in 3D | A 3D grid of the true world, then the voxel map; A\*, Theta\*, RRT or RRT\*, rigid-body quadrotor | 0.5.0 on the true world, 0.9.0 on the voxel map | Nothing |
| Tracking drones with a radar and a camera | Radar, turning camera, a tracker that takes readings of any kind, rigid-body quadrotor | 0.5.0 | Nothing: the sensors and the turning head arrive in the same release, or later in 0.5.x |
| Several robots under outside command | Link sessions, clock control, the capabilities above on each robot | 0.11.0 | Goal commands go to the Navigator, but how `link` carries them is not yet designed |
| The same from Python | The Python track, one step per release | 0.5.0 to 0.11.0 | Nothing |
| The algorithms on real data | Recorded logs through the same types; `filters` and `control` built `no_std` for firmware | 0.3.0 onward | Nothing |

## Gaps

Writing out each algorithm showed seventeen places where the planned set stops short of what a demo or a gate needs. All seventeen were decided on 19 December 2026; the details inside each decision are proposals. They are ordered by how much they limit what can be shown.

| \# | Gap | What it blocks | Proposal | Size |
| --- | --- | --- | --- | --- |
| G1 | Nothing joins estimator, planner and tracker into one navigation component. Each workspace wires its own | Goal commands through `link`, every multi-robot demo, and reuse between workspaces | Decided (19 December 2026): a `Navigator` in its own crate, `thunderjaw-nav`, above `filters`, `planning` and `control`, from 0.4.0. SLAM plugs in at 0.10.0 | Medium |
| G2 | No exploration. Nothing decides where to go in an unknown world | The 0.10.0 gate needs a scripted or hand-driven robot, and "maps a place it has never seen" is not autonomous | Decided (19 December 2026): a frontier Explorer in `thunderjaw-nav` in 0.10.0 sends the nearest reachable edge between known-free and unknown space to the Navigator, so the 0.10.0 gate is autonomous | Small |
| G3 | Nothing that moves is visible to lidar, and moving obstacles are deferred until after 1.0.0 | Tracking from lidar, and any scene with people or traffic | Decided (19 December 2026): moving obstacles come forward to 0.9.0, as shapes on scripted paths that rays and collisions see | Medium |
| G4 | No reactive avoidance. Local planners are deferred until after 1.0.0 | A robot can only stop and replan globally when something appears in its way | Decided (19 December 2026): a dynamic window local planner in `planning` in 0.9.0, used by the Navigator between global replans | Medium |
| G5 | Planners treat the robot as a point | Paths that scrape walls, in every planning demo | Decided (19 December 2026), 0.4.0: a wrapper around any `Occupancy` that grows obstacles by the robot's radius, using the distance field where there is one | Small |
| G6 | A `Path` has no speeds or times | Trackers run at one set speed; nothing slows for a bend or stops smoothly at the goal | Decided (19 December 2026), 0.4.0: a speed profile along the path, limited by acceleration and by curvature | Small |
| G7 | A scenario holds a starting state but no script, events or pass conditions | Demos and gates that need a push at four seconds or a goal reached within a time | Decided (19 December 2026): a script section in the scenario file from 0.2.0, with timed commands and pass conditions; disturbances join as their physics arrives, such as pushes in 0.6.0 | Medium |
| G8 | Filter states are flat vectors, so a 3D orientation does not fit | Attitude and 3D pose estimation for the quadrotor and the quadruped | Decided (19 December 2026): an error-state form of the EKF in `filters` in 0.3.0, for states that contain a rotation | Medium |
| G9 | 2D SLAM assumes a level lidar on flat ground | SLAM on the walking quadruped, whose body pitches and rolls | Decided (19 December 2026), 0.10.0: level each scan with the IMU attitude before matching. Slicing a 3D lidar's voxel map stays a later option | Small to medium |
| G10 | Joint range limits, joint damping and rotor inertia are not named for `dynamics` | Matching MuJoCo on the quadruped's model, which the 0.5.0 and 0.6.0 gates require | Decided (19 December 2026): damping and rotor inertia in 0.5.0, range limits in 0.6.0 | Small, but on the critical path |
| G11 | A range-bearing measurement model is planned, but no sensor produces range and bearing | The classic landmark localisation demo, and a use for the particle filter before 0.10.0 | Decided (19 December 2026), 0.3.0: a beacon sensor in `sim` giving range and bearing to known landmarks, with noise | Small |
| G12 | What a kinematic robot does on hitting an obstacle is unspecified | Every demo where a controller can fail | Decided (19 December 2026), 0.2.0: the robot stops and the step reports a collision | Small |
| G13 | The gym has one task, and it needs the whole dynamics stack | The training loop cannot be tried until 0.8.0 | Decided (19 December 2026), 0.7.0: cart-pole and pendulum as gym tasks, which need only the 0.4.0 plants. Decided (21 December 2026): the gym crate starts unpublished in 0.7.0 for them and is first published at 0.8.0 | Small |
| G14 | No inverse kinematics and no model-based leg control | Before a policy exists, nothing can make the legged robot move on purpose | Decided (19 December 2026): leg inverse kinematics in `dynamics` in 0.6.0, for placing feet and scripting poses; model-based leg control stays after 1.0.0 | Medium |
| G15 | No frame tree | Robots with several sensors must pass each mounting transform by hand | Decided (19 December 2026), 0.1.0: a small tree in `core` that returns the transform between any two named frames | Small |
| G16 | No conversions between sensor types | A `LaserScan` cannot be handed to `cloud`, nor a depth image to `mapping`, without user code | Decided (19 December 2026), 0.9.0: scan-to-cloud and depth-to-cloud functions in `cloud` | Small |
| G17 | The learning algorithm is RSL-RL's PPO, not Thunderjaw's | Nothing practical. It is a question of scope against the rule that Thunderjaw builds its own autonomy features | Decided (19 December 2026): RSL-RL's PPO serves the 0.8.0 gate, and Thunderjaw writes its own PPO after 1.0.0 | None to large |

## Algorithm choices

Nine choices came up at the level of a single algorithm, and All nine were decided on 19 December 2026. They are separate from the overview's decisions. The contact model, which matters most to these pages, was decided on 21 December 2026: velocity level with friction at 0.6.0, and soft contact on MuJoCo's model before 1.0.0.

| \# | Choice | Decision | Decided by |
| --- | --- | --- | --- |
| A9 | Learning algorithm | RSL-RL's PPO serves the 0.8.0 gate. Thunderjaw writes its own PPO after 1.0.0, on a borrowed neural-network crate | 19 December 2026 |
| A1 | Quadrotor model | One rigid body with thrust and body torques, with a velocity-command mode on top | 19 December 2026 |
| A2 | Grid planners in 3D | A\* and Theta\* work over 2D and 3D grids. D\* Lite stayed 2D until 23 December 2026, when it was decided that it works in 3D too | 19 December 2026 |
| A3 | A scan matcher that needs no good guess | Include a correlative matcher that scores every pose in a window. Loop closure uses it to verify candidates | 19 December 2026 |
| A7 | Complementary filter forms | Add a 3D attitude form on the rotation group beside the scalar form, in 0.3.0 | 19 December 2026 |
| A5 | Dynamics integrator | Semi-implicit Euler, matching MuJoCo's default | 19 December 2026 |
| A8 | Random generator | ChaCha8, fixed by name, for every seeded stream | 19 December 2026 |
| A4 | Assignment solver for global nearest neighbour | Three solvers behind one interface. Hungarian in 0.3.0; Jonker-Volgenant and auction before 1.0.0, tested against it for identical answers | 19 December 2026 |
| A6 | Distance field updates | Both: full rebuild in 0.9.0 as the reference, then an incremental update before 1.0.0, checked against it cell for cell | 19 December 2026 |

## Demo seeds

These are proposals to start the demo planning from, not a plan. Each is a scene that shows an algorithm doing something a viewer can see without reading a number. The gaps the seeds needed were all decided on 19 December 2026.

| Demo | What a viewer sees | Chain | Earliest | Also needs |
| --- | --- | --- | --- | --- |
| Crossing targets | Two rows of walkers pass through each other among false alarms. Nearest neighbour swaps identities while global nearest neighbour holds most of them, with a swap counter on each (the scene changed on 1 January 2027, when single crossings were [measured](tracking.md#when-the-solver-matters)) | Detection sensor, both associators | 0.3.0 | Nothing |
| Planner race | Six planners search one drawn world at once, each search animated, with nodes opened and path length counting up | All six planners | 0.4.0 | Nothing |
| Balance | A cart-pole held upright by LQR from noisy sensors, then shoved. PID on the same plant keeps the pole up, but its cart runs away | Kalman filter, LQR, PID | 0.4.0 | Nothing |
| Shove test | A quadruped trots under a trained policy. The viewer pushes it, turns the floor to ice and adds a payload, and watches it recover or fall | Dynamics, contact, actuators, disturbances | 0.7.0 | Nothing |
| Roadblock | A robot heads for a goal across a warehouse it has not seen. Its lidar reveals a blocked aisle and the path repairs itself mid-drive | Lidar, occupancy grid, D\* Lite, pure pursuit | 0.9.0 | Nothing; obstacle inflation (G5, 0.4.0) keeps the path off the walls |
| Lost robot | A robot wakes somewhere in a known building. Thousands of pose guesses fill every room, then collapse onto the truth as it drives | Monte Carlo localisation | 0.10.0 | Nothing |
| Closing the loop | A robot drives a long loop. Its map visibly bends with drift, then snaps straight the moment it recognises where it started | The 2D SLAM pipeline | 0.10.0 | Nothing |
| Explorer | A robot dropped in an unknown building maps all of it with no one driving | SLAM, planner, tracker, exploration | 0.10.0 | None |
| Crowd | A robot threads through moving people, tracking each from lidar and steering around them | Clustering, tracker, local planner | 0.9.0 | None |
| Errand | The walking quadruped maps a space with its 3D lidar, flattened to a 2D scan (decided 21 December 2026), and walks to a goal across uneven ground: SLAM, a planner and a learned gait in one loop | SLAM, planning, control, dynamics and a policy trained in the gym; all but tracking and `link` | 0.10.0 | G9 |
| Fleet | An outside script sends three robots to explore a site together, and their maps fill in side by side | Link, and Explorer on each robot | 0.11.0 | None |

These seeds are worked into a plan of headline and supporting demos on Showcase demos.

Errand is the capstone: it is the one scene that needs every part of Thunderjaw working together.
