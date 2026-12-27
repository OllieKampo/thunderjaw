# Overview

## Summary

Thunderjaw is a Cargo workspace of Rust crates that implement the core robotics stack from scratch (estimation, point-cloud processing, mapping, SLAM, planning, control and simulation), plus a Tauri desktop app that runs each one as an interactive simulation. The crates are published for other Rust projects to use, a Python package offers the same features to people who work in Python, the app is a free download, and a simulated robot can take commands from an outside system.

It has four kinds of user:

- Rust developers who want one of these algorithms as a small, well-documented dependency.
- Python developers who want the same algorithms and the simulator without writing Rust.
- People learning the algorithms, who can watch them run in an app and change the parameters.
- Robot projects that need a simulator to test against before hardware is involved. The first is a quadruped, whose gait is trained and tested here.

A statement marked Decided is the developer's decision and carries its date, and the full list is in [`planning/decisions/`](../planning/README.md#the-records). Everything else is a proposal. Proposals inside decided items are settled when work on their release starts, and each release lists them under To settle in its [milestone](../planning/README.md). No design choice is open.

## Goals and non-goals

Thunderjaw's value is the closed loop: algorithms, a simulator that feeds them, and a command interface, all on one set of types.

**Decided (14 December 2026).** Thunderjaw builds everything in robotics, autonomy and sensing from scratch, in one consistent way. It does not matter whether other crates or packages already do the same thing. Using other crates for fundamentals is fine, and writing Thunderjaw's own version of one later is never ruled out.

### Goals

1. **One set of types, end to end.** The same pose, scan, map and path types flow from simulator to estimator to planner to controller, so crates compose without glue code.
2. **Each crate stands alone.** A crate depends on the foundation crate and the crates below it, and is usable without the simulator or the app.
3. **From scratch and readable.** Every robotics algorithm is implemented in the workspace. Fundamentals such as linear algebra, array handling, serialisation and I/O come from established crates. Each algorithm's rustdoc names the paper or textbook it follows and states its assumptions.
4. **Deterministic and headless.** The same seed, scenario and commands give the same result. Every simulation runs without a window and faster than real time. Decided (22 December 2026): the promise has three tiers. The same binary on the same machine always repeats itself. The same source and pinned toolchain give the same result on x86-64, aarch64 and wasm32, and CI checks it. Across Rust versions, dependency versions or float types nothing is promised. Decided (26 December 2026): the second tier covers every crate that computes, which is all but `link`, and [the core page](core.md#the-same-result-on-every-platform) says how it is kept. How each random draw is made is [on the same page](core.md#seeded-noise-rng-gaussian) (decided 27 December 2026). How the CI check is fixed is a proposal, settled when 0.2.0 starts.
5. **Good enough to train a gait.** The simulator has rigid-body dynamics with contact and an actuator model, runs many copies of a world in parallel and exposes them to Python, so the quadruped's walking policy can be trained and tested in it.
6. **Commandable.** A simulated robot presents an interface that an outside system can drive, which can treat it like real hardware.
7. **Shown running.** Each crate has an app view where its algorithm runs live against the simulator, with parameters to change. Decided (21 December 2026): the gym is shown through the Lab view, which plots its training runs from 0.8.0, and the Walking view, which plays the trained policy.
8. **Usable from Python.** Most features are reachable from a Python package, including building scenarios and adding assets to the simulation, as long as this does not lower the quality of Thunderjaw as a whole. Decided (14 December 2026); the detail is in [Python](python.md).
9. **Portable.** The foundation, filter and control crates build `no_std`, so the same code can run on the quadruped. The algorithm crates build for `wasm32`, so demos can run in a browser. Decided (21 December 2026): both targets stay as drafted, and CI checks the no_std crates on a Cortex-M4F target and the algorithm crates on wasm32. Keeping multi-threaded code behind a feature, so the browser gets a single-threaded build, is a proposal.

### Non-goals

- **Middleware.** No ROS replacement, no message bus, no hardware drivers.
- **A general physics or game engine.** Dynamics cover articulated robots on terrain. Arbitrary shape-on-shape collision, soft bodies and fluids are out, and rendering is for understanding, not realism.
- **GPU physics.** Parallel environments run across CPU cores.
- **Camera vision.** Feature detection and visual SLAM are out. Lidar and depth point clouds are in.

**Decided (22 December 2026).** What Thunderjaw exchanges with other tools is stated in one place. Robot models come in as MJCF and URDF. Run logs stay in Thunderjaw's own format and can be exported to MCAP, behind a feature, so that tools such as Foxglove and PlotJuggler can open a run. The training API follows RSL-RL's. ROS 2 is out of scope before 1.0.0. Thunderjaw is a set of libraries that can be used inside a runtime, and is not a runtime itself. A live feed to Rerun or Foxglove was considered and left out. A proposal, on the 0.4.0 To settle line: the export ships with 0.4.0 in `thunderjaw-sim` on the `mcap` crate (0.26.0, MIT, checked on 22 December 2026), and the README's wording. Its message types are Foxglove's, from their crate (0.34.0, MIT), with JSON for the rest (decided 22 December 2026).

### Where it sits among existing crates

[rust_robotics](https://github.com/rsasaki0109/rust_robotics) already covers much of the algorithm list: planning, localization, control, mapping and SLAM crates behind one umbrella crate, with a browser and native playground. Narrower crates exist too, such as [mapping-rs](https://github.com/EmilyMatt/mapping-rs) and [slamwich](https://github.com/ecto/slamwich) for SLAM.

For dynamics, the [featherstone](https://docs.rs/featherstone) crate implements the articulated-body algorithms with a contact solver. Thunderjaw does not depend on it. It works in f32 only, so MuJoCo is the one reference (decided 24 December 2026).

**Decided (14 December 2026).** Overlap with these crates does not decide what Thunderjaw contains. Thunderjaw builds its own version of everything in robotics, autonomy and sensing, and no crate is cut or deferred because another project covers the same ground. Existing crates are references to test against and baselines to benchmark against.

Thunderjaw still differs from them in three ways:

- A 3D robot simulator with simulated sensors is part of the workspace, so every algorithm is tested in a closed loop.
- Simulated robots take commands from outside planning systems.
- Tracking and point-cloud processing are crates in their own right, and the app is an installable desktop tool.

The same holds on the Python side. Existing Python packages for filtering, point clouds or planning are no reason to leave an area out of Thunderjaw's Python package.

## Architecture

The algorithm crates and the simulator never depend on each other. Both rest on `thunderjaw-core`, and they meet only in the app or in a user's own program.

```mermaid
flowchart TD
    training["Training<br/>PyTorch"] --> gym["gym<br/>batched environments"]
    outside["Outside system<br/>sends goals"] --> link["link<br/>commands in"]
    app["Tauri app<br/>Estimation, Planning, Mapping, Simulator"] --> link
    app --> algorithms
    python["Python package<br/>binds every crate"] --> algorithms
    gym --> sim["sim<br/>world, robots, sensors, clock"]
    link -.-> sim
    lab["lab<br/>tuning"] -.-> sim
    sim --> dynamics["dynamics<br/>joints and contact"]
    subgraph algorithms["Algorithm crates"]
        slam --> cloud
        slam --> mapping
        slam --> filters
        tracking --> filters
        nav --> filters
        nav --> planning
        nav --> control
    end
    algorithms --> core["core<br/>transforms, frames, time, seeded noise"]
    sim --> core
    dynamics --> core
    link --> core
    lab --> core
```

Crate names drop the `thunderjaw-` prefix. An arrow reads as uses, and a dashed one is behind a feature. Every algorithm crate uses core and none uses the simulator. Not drawn: the umbrella crate, and nav's use of mapping from 0.10.0.

The simulator produces poses and sensor data in core types, and an algorithm crate consumes the same types without knowing where they came from. A crate therefore runs on real sensor data unchanged, and stays usable alone.

The Python package sits beside the app. A binding crate under `python/` uses every published crate, and none of them knows it exists.

### Shared conventions

These are the main ones, enforced in `thunderjaw-core`. The full list for frames, units and numbers is on the [conventions page](conventions.md).

- **Frames.** Right-handed, x forward, y left, z up. Every transform names its source and target frame.
- **Units.** SI throughout: metres, seconds, radians.
- **Numbers.** `f64` by default. Decided (21 December 2026, over a proposal of making only the no_std crates generic): every crate is generic over f32 and f64, so batched training and firmware on a Cortex-M4F microcontroller, whose FPU does only f32, can run in f32. The one exception is the lab, whose settings and scores are f64 only (decided 23 December 2026). Decided (26 December 2026): the trait is Thunderjaw's own `Float`, and only f32 and f64 implement it. An algorithm stays in one type throughout, and a value changes type only through an explicit cast, at the edges listed on the [core page](core.md#numbers-float). The gym's batched arrays are always `f32`, as training libraries expect.
- **Time.** Simulation time is a count of nanoseconds. No crate reads the wall clock.
- **Randomness.** Every noise source takes a seeded generator from the caller. There is no global state. The generator is ChaCha8, fixed by name, decided on 19 December 2026.
- **Errors.** Bad input returns a `Result` with the crate's error type and never panics.
- **Features.** `serde` support sits behind a feature in every crate, and `std` is a default feature in the `no_std` crates.
- **Dependencies.** Fundamentals come from established crates: `nalgebra` for matrices and decompositions, `parry3d` for geometry queries and mjcf-rs for MJCF files. URDF is read directly (decided 24 December 2026). Point clouds use two of aloy's crates, one for nearest-point search and one for clustering (decided 24 December 2026). Since version 0.26, parry3d works in glam types through glamx, as does the mjcf-rs MJCF reader. Decided (21 December 2026): Thunderjaw uses the current versions, one small module in sim and the MJCF loader in dynamics convert to and from nalgebra, and nalgebra stays the type everywhere else. Behind a strict check of our own, mjcf-rs reads eight public robots as MuJoCo does. The quadruped's own model file is still to come. Decided (22 December 2026): nalgebra is the one crate below 1.0 whose types appear in Thunderjaw's public functions, at 1.0.0 too, and the rule is written down: a breaking nalgebra release means a breaking Thunderjaw release. This bends the Rust API guideline that a stable crate has only stable public dependencies, and the README says so. A proposal, settled before 0.4.0 publishes the first signatures: parry3d, glam and the random number crates never appear in a public signature. Decided (21 December 2026): from 0.5.0 Thunderjaw reads the subset of MJCF the quadruped's model uses, so Thunderjaw and MuJoCo load the same file, and URDF second, through urdf-rs. A proposal, settled when 0.5.0 starts: if mjcf-rs does not cover that subset, a small reader of Thunderjaw's own covers it. Network I/O happens only in `thunderjaw-link` and the app, so the algorithm and simulation crates stay synchronous and deterministic. The link runs on the standard library's threads. An async client behind an optional tokio feature may join when an outside system needs it, and the app may use tokio (decided 25 December 2026).

## Crates

The workspace holds fifteen published crates: one foundation, eight algorithm crates, three simulation crates, one interface crate, one experiment crate and an umbrella. Each first version is small enough to finish and wide enough to drive an app view.

Module layouts are on each crate's page, and the shared types are on the [core page](core.md).

What each algorithm does and how it works is on its crate's page, and what the set can build together is in [Algorithms](algorithms.md).

A sixteenth crate under `python/` holds the Python bindings. It is not published to crates.io, and it is covered in [Python](python.md). A seventeenth, demos, holds the headline demos as whole programs and is not published either (decided 25 December 2026).

| Crate | Covers | By 1.0.0, with the release each part lands in | After 1.0.0 |
| --- | --- | --- | --- |
| `thunderjaw-core` | Shared types | Vectors, rotations, 2D and 3D rigid transforms, frames and the frame tree, timestamps, seeded random numbers and Gaussian noise, the shared velocity command, and the data types and traits that cross crate boundaries (0.1.0); the command type that the app, scenario scripts and link share (0.2.0), and the telemetry types (0.11.0) | Spatial hashing, units |
| `thunderjaw-filters` | State estimation | Kalman, extended, error-state and unscented Kalman filters, particle filter, low-pass and complementary filters, with a 3D attitude form of the complementary filter (0.3.0); run-time-sized forms for Python (0.6.0) | Square-root and information forms, smoothers |
| `thunderjaw-tracking` | Multi-target tracking | Constant-velocity, constant-acceleration and coordinated-turn models, gating, nearest-neighbour and global-nearest-neighbour association, the Hungarian assignment solver, track start and deletion (0.3.0); Jonker-Volgenant and auction solvers (before 1.0.0, release not chosen) | Interacting multiple models, JPDA |
| `thunderjaw-cloud` | Point-cloud processing | Voxel downsampling, outlier removal, normals, RANSAC plane fitting, Euclidean clustering, ICP (point-to-point and point-to-plane), scan and depth image to cloud, undoing the bend of a sweep (0.9.0), 3D cloud to 2D scan from a band above the ground (0.10.0) | Generalised ICP, NDT, PLY and PCD files |
| `thunderjaw-mapping` | Maps | 2D occupancy grid with log-odds updates and ray casting, 3D voxel occupancy, distance field with full rebuilds and updates around each change (0.9.0) | Elevation maps for legged robots, octree storage, graph-based maps |
| `thunderjaw-slam` | Localisation and SLAM | Localisation on a known map from any start, 2D lidar scan matching weighed against the wheels and including a correlative matcher, IMU-levelled scans, pose graph with a Gauss-Newton and Levenberg-Marquardt solver, loop closure (0.10.0) | 3D lidar SLAM, lidar-inertial odometry |
| `thunderjaw-planning` | Path planning | Grid search (A\*, Theta\* and D\* Lite) on 2D grids, sampling (RRT, RRT\*, PRM), path smoothing, obstacle inflation, speed profiles (0.4.0); grid search on 3D grids (0.5.0); a dynamic window local planner (0.9.0) | Hybrid A\*, state lattices, further local planners |
| `thunderjaw-control` | Control | PID, LQR, pure pursuit and Stanley path tracking (0.4.0) | Model predictive control |
| `thunderjaw-nav` | Navigation | A Navigator that joins a pose estimate, a planner and a path tracker to reach a goal, and replans when the path is blocked (0.4.0); tracked obstacles with velocities passed to the dynamic window planner (0.9.0); SLAM as the pose and map source, and a frontier Explorer (0.10.0); shared frontiers between robots, and other robots' poses passed to the dynamic window planner as tracks (0.11.0) | Nothing planned yet |
| `thunderjaw-sim` | Simulation | World and collision geometry, fixed-step clock, kinematic robots (differential drive, Ackermann, omni) that stop on collision, sensors with noise (wheel odometry, IMU, GPS, 2D lidar by ray casting), scenario files with scripts, an optional sensor fault layer, recording and replay (0.2.0); moving targets, a detection sensor and a beacon sensor (0.3.0); classic plants (pendulum, cart-pole) and the seeded world generator (0.4.0); a rigid-body quadrotor and dynamic robots stepped by `thunderjaw-dynamics` (0.5.0); terrain (0.6.0); 3D lidar, depth camera and moving obstacles on scripted paths, person-shaped where they stand for people, each with a reactivity setting from scripted to giving way (0.9.0) | Nothing planned yet |
| `thunderjaw-dynamics` | Rigid-body dynamics | Articulated bodies on a floating base, models loaded from a subset of MJCF and URDF, joint damping and rotor inertia (0.5.0); foot and body contact solved at velocity level with friction on flat ground, height-field terrain, walls and boxes, a second contact solver with soft contact on MuJoCo's model, motors with torque-speed limit and command delay, joint friction and range limits, leg inverse kinematics (0.6.0); leg odometry (0.7.0) | Contact between robots and between a robot's own parts, closed kinematic loops, model-based leg control |
| `thunderjaw-gym` | Training environments | Cart-pole and pendulum tasks (0.7.0); many copies of a world stepped in parallel across CPU cores, resets, randomised mass, friction, motor strength and delay, batched observations and actions, a small runner for a trained policy, bound into the Python package by the crate under python/ (0.8.0) | More robots and tasks, Thunderjaw's own PPO |
| `thunderjaw-link` | External control | Command and telemetry interface for simulated robots, covered on the [link page](link.md); it depends on core alone, with the simulator server behind a feature; its protocol is Thunderjaw's own schema, with MAVLink as an optional bridge (0.11.0) | Fleet-level commands |
| `thunderjaw-lab` | Benchmarking and tuning | Experiment runner over seeded trials, seed sweeps, grid and random search (0.3.0); CMA-ES and Gaussian-process Bayesian optimisation (0.4.0); successive halving (0.7.0); Pareto multi-objective search (0.9.0) | A process protocol so programs in any language can be scored |
| `thunderjaw` | Umbrella | Re-exports of core (0.1.0); feature-gated re-exports of every crate (0.4.0) |  |

The first plan named filters, tracking, point clouds, mapping, SLAM, path planning and 3D robot simulation. The foundation crate, the control crate, the split of simulation into three crates, the interface crate and the umbrella were added by this design.

Graph-based maps are a proposed later addition to `thunderjaw-mapping`, raised on 14 December 2026. Such a map holds places as nodes and traversable links as edges, and a planner searches it directly.

**Decided (18 December 2026).** Thunderjaw will also hold a general tool for experimental benchmarking of algorithms and optimisation of their parameters. It exists so that algorithms, in Thunderjaw and elsewhere, are designed and improved deterministically. Its crate, releases and reach were decided the next day, below.

**Decided (19 December 2026).** The tool is its own crate, `thunderjaw-lab`, which depends only on `thunderjaw-core`, so aloy and other projects can use it without the simulator. Simulator scenarios plug in behind a feature. It starts in 0.3.0 with an experiment runner, seed sweeps, and grid and random search, first used to tune filter noise. It is published with 0.4.0 and grows each release with what that release's demo tuning needs: CMA-ES and Gaussian-process Bayesian optimisation in 0.4.0, successive halving in 0.7.0, and Pareto multi-objective search in 0.9.0. The two in the middle changed places on 23 December 2026. Python drives it from step 2 of the Python track (0.6.0), and an objective can be a Python function. Rust projects such as aloy reach it through an objective trait, and a process protocol for programs in any language follows after 1.0.0. The name `thunderjaw-lab` is a proposal. Its modules are on the [lab page](lab.md). Decided (24 December 2026): whether its general part moves to aloy is decided at aloy's eighth milestone, and until then it stays in Thunderjaw.

**Decided (19 December 2026).** A small crate, `thunderjaw-nav`, holds a Navigator that joins a pose estimate, a planner and a path tracker to reach a goal. It sits above filters, planning and control, ships in 0.4.0 with the first public release, and takes SLAM as its pose and map source at 0.10.0. This closes gap G1 on the algorithms page. Its modules and states were agreed on 23 December 2026.

**Decided (19 December 2026).** `thunderjaw-nav` gains a frontier Explorer in 0.10.0. It picks the nearest reachable edge between known-free and unknown space and sends it to the Navigator, so the 0.10.0 gate robot explores and maps an unknown world on its own. This closes gap G2 on the algorithms page.

**Decided (19 December 2026).** Moving obstacles come forward from after 1.0.0 to 0.9.0: shapes that follow scripted paths and that lidar rays, depth cameras and collisions all see. This closes gap G3 on the algorithms page.

**Decided (22 December 2026).** Each mover has a reactivity setting from 0, where it follows its script as before, to 1, where it gives way to a robot by a simple rule. Crowd is reported at both ends and at a stated density of people, and a collision counts against the robot only when the robot is at fault. A proposal, settled when 0.9.0 starts: the rule for giving way, the density, how fault is decided (for instance, whether the robot was moving), and recording time stopped and time to goal against an empty hall.

**Decided (22 December 2026).** In Fleet the robots keep out of each other's way by seeing each other. Each robot shows up in the others' lidar and collision checks, shares its pose as a track, and its local planner, the dynamic window planner, steers round the others. This reuses the 0.9.0 parts. Fleet's pass condition also gains a time limit that every robot must finish within, so robots that stand still do not pass. Reserving stretches of path in space and time was the other option and is not taken. Decided (25 December 2026): the poses travel on the shared board beside the frontier claims, a few times a second, and tests let robots meet head-on in a corridor and at a narrow door. The time limit's value is measured when Fleet is built.

**Decided (19 December 2026).** `thunderjaw-dynamics` gains joint damping and rotor inertia in 0.5.0, so the joint-swing gate matches MuJoCo with the full joint model, and joint range limits in 0.6.0, solved with contacts. This closes gap G10 on the algorithms page.

**Decided (19 December 2026).** A dynamic window local planner joins `thunderjaw-planning` in 0.9.0, beside moving obstacles, and the Navigator uses it to steer around obstacles between global replans. Other local planners stay after 1.0.0. This closes gap G4 on the algorithms page.

**Decided (19 December 2026).** Scenario files gain a script section in 0.2.0, when they first appear: timed commands and pass conditions, so that each gate is a scenario that checks itself. Each kind of disturbance joins when its physics exists, such as pushes in 0.6.0. This closes gap G7 on the algorithms page.

**Decided (19 December 2026).** `thunderjaw-filters` gains an error-state extended Kalman filter in 0.3.0 for states that contain a 3D rotation, so that the Navigator's 3D pose fusion has attitude with covariance from 0.4.0, and the quadrotor from 0.5.0. This closes gap G8 on the algorithms page.

**Decided (19 December 2026).** `thunderjaw-dynamics` gains inverse kinematics on the articulated model in 0.6.0, so scenarios can place feet and script poses such as crouch or stand without a policy. Model-based leg control and hand-built gaits stay after 1.0.0. This closes gap G14 on the algorithms page.

Five boundaries are worth stating:

- **Nearest-point search in point clouds comes from aloy.** Decided (24 December 2026), in place of `kiddo`: `thunderjaw-cloud` uses the point index planned for aloy's geometry package, built once per scan, and groups points into clusters with aloy's disjoint set. A trial version of the index answered queries on a lidar cloud about twice as fast as `kiddo`. A proposal: `kiddo` stays behind `CloudIndex` if aloy's index is not released by 0.9.0, or is slower there. `thunderjaw-planning` has a small index of its own that grows with the search (decided 23 December 2026), because aloy's is built once and not changed, and `kiddo` returns an error when many points share one coordinate and would show its number traits in our signatures. Neither crate depends on the other, and `thunderjaw-core` stays small.
- **The sparse solve is Thunderjaw's own.** Gauss-Newton and Levenberg-Marquardt are written in `thunderjaw-slam`, and so is the sparse Cholesky underneath, about 150 lines (decided 24 December 2026). It was measured against `nalgebra-sparse`, which was slower and cannot choose the order of the unknowns. `faer` can still replace it when maps grow large.
- **Dynamics are written here; geometry is borrowed.** `thunderjaw-dynamics` implements the articulated-body algorithms, the contact solvers and the motors. Geometry queries (height fields, ray casting, shape tests) come from parry3d, which only thunderjaw-sim uses: dynamics asks what a robot touches through a trait that sim's World answers (decided 24 December 2026).
- `thunderjaw-sim` **holds two kinds of robot in one world.** A kinematic robot moves by its motion model with no forces, which is enough for estimation, mapping, SLAM, planning and high-level command. A dynamic robot is stepped by `thunderjaw-dynamics` and is what gait training and testing use. Both share the same sensors, clock and scenario files.
- **Kinematic robots come first.** The navigation crates need only them, so the dynamics work never blocks the rest.

## Thunderjaw and aloy

[aloy](https://github.com/OllieKampo/aloy) and Thunderjaw follow opposite rules. Decided (14 December 2026): aloy is light and general-purpose, and leaves out anything a popular package already does well. Thunderjaw builds everything in robotics, autonomy and sensing itself. All control and planning work stays in Thunderjaw, aloy keeps its general-purpose graph search, and overlap between the two is accepted.

Decided (24 December 2026): the two share two parts that have no robotics in them, a nearest-point index and a disjoint set, which Thunderjaw's point clouds take from aloy from 0.9.0. Thunderjaw also takes the pattern for its Python bindings from aloy. The rule for any later part is a proposal: a crate may use an aloy crate for a part with no robotics in it if it is at least as fast as what it replaces, never shows in a public signature, and no release waits for it.

## The quadruped

The simulator's first walking robot is a real quadruped. Thunderjaw gives it filter and control code that builds `no_std`, SLAM and path planning for its later stage, and a second simulator to train and test its walking policy in. It gives Thunderjaw its MuJoCo model and fitted actuator model, and a real robot to check the simulator against. What of it is public is in [Repository](repository.md#what-is-public).

The quadruped never waits on Thunderjaw. Its first walking policy trains in MuJoCo. Thunderjaw joins as a second simulator once it passes the checks in [Training and testing a gait](gait.md).

## Build order

The simulator comes first, because every other crate needs it for data, tests and an app view. The first full public release is 0.4.0, when a robot can estimate its state, plan a path and follow it. Before it, only `core` and the umbrella crate are published, from 0.1.0 (decided 26 December 2026). The table below sums up each release; the milestones hold the full lists and are the source for timing (decided 20 December 2026). The gait work in 0.5.0 to 0.8.0 needs only 0.1.0 and 0.2.0, so work on it may start once 0.2.0 is done and run alongside 0.3.0 and 0.4.0, but releases still ship in number order (decided 20 December 2026).

The releases that carry this order to version 1.0.0 are set out in the [milestones](../planning/README.md).

| Release | Builds | Done when |
| --- | --- | --- |
| 0.1.0 Foundations | Workspace, `core` with the frame tree and the shared velocity command, written conventions, CI, the app shell, `core` and the umbrella crate on crates.io | The shell opens and draws an empty world; `core` passes its transform and frame tests |
| 0.2.0 Simulator spine | `sim` with kinematic robots, a world, the clock, odometry, IMU, GPS and 2D lidar sensors, scenario scripts, the headless runner, recording and replay | A differential-drive robot drives a scripted route headless and in the shell, and the two logs match |
| 0.3.0 Estimation | `filters`, `tracking`, `lab`, the Estimation workspace | A filter localises the 0.2.0 robot from noisy sensors within a stated error, and several targets are tracked through crossings |
| 0.4.0 Planning and control, first public release | `planning`, `control`, `nav`, the world generator, the Planning workspace, the umbrella crate's features, the Planner race in the browser | The robot plans a path through a drawn world and follows it, H1 Planner race passes its scenario, and the browser Planner race loads and runs |
| 0.5.0 Articulated dynamics | `dynamics`, the quadrotor, 3D grid search and the Planning workspace's 3D view, dynamic robots in `sim` | Free fall, a pendulum and a joint swing on the quadruped's model stay within a tight tolerance of MuJoCo (contact-free gates, decided 22 December 2026) |
| 0.6.0 Contact and actuators | Contact with ground, walls and boxes, terrain, actuators, joint limits, leg inverse kinematics | The quadruped's MuJoCo model loads and stands, and the drop and standing tests pass physical bands such as rest height and settling time (contact gates, decided 22 December 2026) |
| 0.7.0 Gait testing | The quadruped's robot loop linked to the simulator, the walking view of the Simulator workspace, the gym crate started unpublished with the cart-pole and pendulum tasks, leg odometry | A policy trained in MuJoCo trots at 0.5 m/s in Thunderjaw under the quadruped's own Rust loop |
| 0.8.0 Gait training | `gym`, bound into the Python package | A policy trained in Thunderjaw trots at 0.5 m/s in MuJoCo, and training speed is measured and recorded |
| 0.9.0 Point clouds and mapping | `cloud`, `mapping`, 3D lidar and depth camera, moving obstacles, the dynamic window planner, the first half of the Mapping workspace | Simulated lidar scans register against each other and build an occupancy map from known poses |
| 0.10.0 SLAM | `slam`, the frontier Explorer, the rest of the Mapping workspace | The robot explores and maps an unknown world on its own, closes a loop and ends with less error than odometry alone |
| 0.11.0 Command | `link`, shared frontiers, the rest of the Simulator workspace | An outside process commands two robots through a scenario, headless |
| 1.0.0 Stable | No new features: API review, documentation, published benchmarks | Every published crate is at 1.0.0 and every earlier gate still passes |

0.11.0 ships after 0.10.0, like every other release, because shared frontiers and the Fleet demo need the 0.10.0 Explorer. Work on `link` may start any time after 0.2.0, and it can be used from the repository before it is published (decided 21 December 2026).

Dynamics, across 0.5.0 and 0.6.0, is the largest single piece of work and the least certain. Testing comes before training because it needs only one environment and no Python, and it proves the dynamics against a policy that is already known to walk.

Python bindings are not a release of their own. It was decided on 14 December 2026 that they start once 0.4.0 is public and ride the later releases as a track, without holding any Rust release back. The steps are set out as the Python track in [Python](python.md#the-python-track).

## Open questions

No design choice is open. The last two, the contact model and the model format, were settled on 21 December 2026. Proposals inside decisions are settled under To settle in each release's milestone.

One question is left for later: whether outside systems need general map tools that combine data from several autonomous systems, and if they do, whether those tools live in `thunderjaw-mapping` or elsewhere. No option is picked.

Two dependency checks passed on 21 December 2026 (compile only, Rust 1.97, wasm32-unknown-unknown target): that `kiddo` builds for `wasm32`, that `parry3d` has a current `f64` build (kiddo 6.4.0 and parry3d-f64 0.31.1). One is half done: mjcf-rs 0.36.1, which also builds, reads eight public robots as MuJoCo does (23 December 2026), and the quadruped's own model file is still to come. aloy's point index, which takes kiddo's place, is checked for 0.9.0, once it is written.

Two more checks belong to the first Python step: that maturin builds a wheel and a source distribution from a binding crate that sits inside the Cargo workspace and depends on its sibling crates by path, and that the shared data types can be viewed by NumPy without a copy as they are laid out in `thunderjaw-core`.

Choices at the level of a single algorithm, and seventeen gaps in the planned set, are listed in [Algorithms](algorithms.md) with the answer to each.
