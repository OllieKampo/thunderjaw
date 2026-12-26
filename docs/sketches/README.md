# API sketches

Indicative Rust and Python for every part of the planned Thunderjaw API, one page per chunk, so there is a concrete picture of what has to be built. The [design](../README.md) stays the source of truth.

The sketches were written before the crates, between 22 and 25 December 2026. Their code was compiled and tested as a trial workspace of its own, which is kept in [`sketches/`](../../sketches/README.md), outside the Cargo workspace and its checks. A page shows the parts that say something and not whole files. Each choice that the code raised was settled when its chunk was agreed, and it is recorded in the design and in the [decisions](../../planning/README.md).

## The chunks

The chunks follow release order, so each one mostly builds on code already sketched. The desktop app's own code is left out, because it is not part of the published API.

| \# | Chunk | What gets sketched | Lands in |
| --- | --- | --- | --- |
| 1 | [Core types](01-core-types.md) | Number trait, transforms, frame tree, time, seeded noise, shared data types, `Occupancy` | 0.1.0 |
| 2 | [Simulator: world and robots](02-simulator-world-and-robots.md) | World, clock, step order, wheeled robots, quadrotor, targets, movers, world generator | 0.2.0 on |
| 3 | [Simulator: sensors](03-simulator-sensors.md) | `Sensor` trait, all ten sensors, fault layer | 0.2.0 on |
| 4 | [Simulator: scenarios](04-simulator-scenarios.md) | Scenario files, scripts, pass conditions, recording, replay, headless runner, MCAP export | 0.2.0 on |
| 5 | [Kalman filters](05-kalman-filters.md) | Model traits, ready-made models, Kalman, EKF, UKF, run-time-sized forms | 0.3.0 on |
| 6 | [Other filters](06-other-filters.md) | Error-state EKF, particle, low-pass, complementary, 3D attitude | 0.3.0 |
| 7 | [Tracking](07-tracking.md) | Target models, gating, association, assignment, track management | 0.3.0 |
| 8 | [Lab](08-lab.md) | Experiments, runner, sweeps, acceptance checks, six optimisers | 0.3.0 on |
| 9 | [Grid planning](09-grid-planning.md) | `Planner`, budget and outcome, A\*, Theta\*, D\* Lite | 0.4.0 on |
| 10 | [Sampling planning and path shaping](10-sampling-planning-and-path-shaping.md) | RRT, RRT\*, PRM, smoothing, inflation, speed profile | 0.4.0 |
| 11 | [Control and two plants to balance](11-control-and-two-plants.md) | PID, LQR, pure pursuit, Stanley, with the pendulum and cart-pole | 0.4.0 |
| 12 | [Navigation](12-navigation.md) | Navigator, `PoseFusion`, dynamic window planner | 0.4.0 on |
| 13 | [Dynamics without contact](13-dynamics-without-contact.md) | Spatial algebra, robot model, MJCF and URDF loading, the three dynamics algorithms, integrator | 0.5.0 |
| 14 | [Contact and actuators](14-contact-and-actuators.md) | Contact detection, both solvers, joint limits, actuators, terrain, inverse kinematics, leg odometry | 0.6.0 on |
| 15 | [Gym and gait testing](15-gym-and-gait-testing.md) | Environments, batching, randomisation, tasks, RSL-RL adapter, lockstep loop, gait measures | 0.7.0 on |
| 16 | [Point clouds](16-point-clouds.md) | Index, downsampling, outliers, normals, planes, clusters, ICP, conversions | 0.9.0 on |
| 17 | [Mapping](17-mapping.md) | Occupancy grid, voxel map, ray traversal, distance field | 0.9.0 on |
| 18 | [SLAM](18-slam.md) | Localisation, scan matching, pose graph, solvers, loop closure, 2D pipeline | 0.10.0 |
| 19 | [Exploring and outside command](19-exploring-and-outside-command.md) | Explorer, shared frontiers, `link` server and Python client | 0.10.0 on |
| 20 | [Everything together](20-everything-together.md) | Umbrella crate, then Planner race, Errand and Fleet as whole programs | All |

## How to read a chunk

- **It is a sketch.** Names, signatures and algorithm variants are proposals unless the design marks them as decided. Small errors are expected, and where a sketch and the design differ, the design is right.
- **Bodies are shown where they say something.** The main loop of each algorithm is written out. `/* ... */` marks a routine body, and a comment stands in for methods that repeat a pattern.
- **Each page ends with the questions its code raised**, and with what was checked. The answers that were agreed went into the design, and the sketch was then brought in line.
- **The numbers were measured on the trial code.** Timings, error sizes and pass rates say what the sketches did. The crates are held to the gates of their own releases.
- **The quadruped in these pages is a stand-in.** It is a model with 12 joints that weighs 2.8 kg. The real quadruped's policy and robot loop are private, and no sketch uses them.
