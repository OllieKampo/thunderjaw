# API sketches: the trial code

The full source behind the [API sketches](../docs/sketches/README.md), whose pages show
trimmed excerpts of it. It was written between 22 and 25 December 2026 to try the planned API,
one chunk at a time: each chunk added its crate under `crates/` and its bindings under
`python/src/`, so later chunks were type-checked against earlier ones.

**This code is frozen, and it is not the crates.** It is indicative, it was not planned, reviewed
or held to the checks that the repository asks of real code, and nothing here is published or
changed. The real crates are written release by release in [`crates/`](../crates/), and take
from this code only what a branch's plan, tests and review let through.

This folder is a Cargo workspace of its own. The repository's workspace, `just check` and CI
leave it out, so run every command below from inside this folder.

- `cargo test --release --workspace --all-features` checks the Rust, with the MCAP export, robots of links
  and both features of the link.
- `cargo run -p thunderjaw-sim -- scenarios/route.toml --log route.tjlog` runs a scenario without a
  screen, and `cargo run -p thunderjaw-sim -- --again route.tjlog` runs its log again.
- `cargo run --release -p thunderjaw-lab --features sim -- tune scenarios/route_tuning.toml scenarios/route.toml`
  tunes a scenario, and `-- accept scenarios/route.toml --at-most 3 --of 100` checks it on 100 seeds.
- `cargo run --release -p thunderjaw-demos --bin thunderjaw-demo -- scenarios/errand.toml` plays a headline
  demo, and `planner_race.toml` and `fleet.toml` likewise. Add `--faults`, `--seed 12` or `--log errand.tjlog`.
  `-- accept scenarios/errand.toml --at-most 3 --of 100 --from 3000 --faults` checks it in fresh places, and
  `-- tune` works as above. `cargo run --release -p thunderjaw-demos --example draw -- <folder>` writes the
  data behind the pictures on the sketch pages.
- `cd python && maturin develop` in a virtual environment with numpy, then `python example_core.py`,
  and `example_sim.py`, `example_sensors.py`, `example_filters.py`, `example_other_filters.py`,
  `example_tracking.py`, `example_planning.py`, `example_shaping.py`, `example_control.py`, `example_nav.py`,
  `example_dynamics.py`, `example_contact.py`, `example_gym.py`, `example_cloud.py`, `example_mapping.py`, `example_slam.py`,
  `example_exploring.py`, `example_link.py` (it starts itself a second time, as the program that drives),
  `example_demos.py`,
  `example_scenario.py` and `example_lab.py` likewise. The last two write their files to the current folder.
  `check_scenario.py` runs it in a temporary folder, with checks. `check_filters.py` compares the
  Kalman filters with plain NumPy and times them, and `check_other_filters.py` checks the rest.
  `check_tracking.py` compares the assignment solvers with SciPy, which it needs, and `check_lab.py` the
  lab's statistics. It also tries what an objective written in Python can do wrong.
  `check_planning.py` compares the grid planners with SciPy's Dijkstra, and `check_shaping.py` checks
  roadmaps, smoothing and speeds against NumPy and SciPy. `check_control.py` holds the controllers
  and the two plants against SciPy, Gymnasium and MuJoCo, which it needs. `check_nav.py` compares pose
  fusion with a least squares over all readings, and tries transforms of other libraries.
  `check_dynamics.py` runs the same robot in MuJoCo 4.2.0, which it needs. With `--write` it keeps
  MuJoCo's runs in `crates/thunderjaw-dynamics/tests/reference`, where a Rust test follows them. `check_contact.py` compares both contact solvers with textbook
  answers for sliding, rolling and stopping. `check_gym.py` compares the cart-pole with Gymnasium's, and
  tries the gym on several threads. `check_walk.py` lets the trained quadruped walk here and in MuJoCo.
  `check_cloud.py` compares clouds with SciPy, Open3D and small_gicp, which it needs. Give it the folder
  of Open3D's `DemoICPPointClouds.zip` to try two real clouds as well. `check_mapping.py` compares maps
  with NumPy, SciPy and OctoMap, for which it needs `pyoctomap`. `check_slam.py` holds pose graphs
  against GTSAM, which it needs. `check_exploring.py` compares frontiers and the way to them with SciPy.
  `check_link.py` plays a ground station with `pymavlink`, which it needs, and commands two robots.
- `python/stubs.sh` writes the type stubs in `python/thunderjaw/_core` anew and compares them with the built
  library. It needs mypy.
- `python train_quadruped.py runs/walk` trains it anew. It needs `rsl-rl-lib` and PyTorch, and about 20
  minutes on 4 cores. `python race_gym.py` counts steps a second beside MuJoCo's. Let nothing else run.
- `cargo run -p thunderjaw-sim-check --bin fingerprint` prints one number for a long run. Build it for
  another target to check that both give the same number, and add `tuned` for the lab's
  searches alone, `shaped` for the sampling planners and the smoothing, `held` for the controllers,
  `navigated` for the navigator and pose fusion, `moved` for robots of links, `touched` for robots
  that touch hills and boxes, `trained` for the gym's tasks and a policy in its loop, `scanned` for point clouds,
  `mapped` for a robot that maps a hall, `surveyed` for one that does so without knowing its pose, or
  `explored` for two that explore an office and then change places. `raced`, `fetched` and `shared`
  play the first part of the three demos. Several names run several. `--bin timing` times each sensor, `--bin logs` the recorder,
  `--bin filters` each Kalman filter, `--bin filters_two` the others and `--bin tracking` the tracker.
- `cargo test --release -p thunderjaw-filters --test error_definitions -- --ignored --nocapture` runs
  the comparison behind the error-state filter's way of measuring an error.
- `cargo test --release -p thunderjaw-tracking --test experiments -- --ignored --nocapture` runs the
  comparisons behind the tracker's choices: the recipe as first planned against the new one, and
  each motion model on targets that turn, stop and wander.
- `cargo test --release -p thunderjaw-lab --test compare -- --ignored --nocapture` compares the searches
  on known problems, and `--features sim --test tuning` tunes the tracker and the pose filter.
- `cargo test --release -p thunderjaw-planning --test race -- --ignored --nocapture` races all six
  planners in generated places, smooths what they find, and times D* Lite's repairs against a new search.
- `cargo test --release -p thunderjaw-control --test drive -- --ignored --nocapture` drives and flies
  the planners' paths with both trackers, and `--test speed` times the controllers.
- `cargo test --release -p thunderjaw-nav -- --ignored --nocapture` measures the navigator among crates
  that turn up on its way, pose fusion with faulty sensors, the dynamic window among people,
  how one, two and three robots explore, and how they meet at a door. It takes half an hour. Add `--test
  drive`, `--test localize`, `--test crowd` (with `PEOPLE=10` for that many), `--test explore` or `--test
  meet` for one of them. In `explore`, `claims` and `poses` are robots that tell each other less.
- `cargo test --release -p thunderjaw-link --all-features --test drive -- --ignored --nocapture speed` times the link.
- `cargo test --release -p thunderjaw-dynamics --test speed -- --ignored --nocapture` measures what a step
  costs, how long it may be, how well energy is kept, and what a second look in every step would save.
  `cargo test --release -p thunderjaw-sim --features dynamics --test ground -- --ignored --nocapture` does it for contact with a world.
- `cargo test --release -p thunderjaw-gym --test speed -- --ignored --nocapture` counts steps a second.
- `cargo test --release -p thunderjaw-demos --test race table -- --ignored --nocapture` races the planners in many
  offices, `--test fleet table` compares one, two and three robots (`RACES=16` for so many offices), and
  `--test errand answers` measures what the trained gait makes of an order. `watch` in the last two shows one run.
- `cargo test --release -p thunderjaw-cloud --test experiments -- --ignored --nocapture` runs the
  comparisons behind each choice for point clouds, and times each part.
- `cargo test --release -p thunderjaw-mapping -- --ignored --nocapture` does it for maps. Add `--test
  experiments` for flat maps, `--test space` for voxels, or `--test drive` for robots that find their
  way through places they have never seen, twelve at a time. `FIRST=12` takes the next twelve places.
- `cargo test --release -p thunderjaw-slam --test survey -- --ignored --nocapture lacking` drives without
  wheels, without an IMU, among people and with a poor lidar. `--test locate` puts robots down
  anywhere, `--test navigate` lets the navigator drive on SLAM alone, and `--test front` compares what
  a scan can be laid onto. `--test benchmarks` needs `GRAPHS`, a folder with the graphs that come with
  GTSAM, and `--test real` needs `BAGS`, Cartographer's public recordings turned into plain numbers by
  `python tools/bag2bin.py`.
- `cargo test -p thunderjaw-mapping --features serde` also writes a map to a file and reads it back.
- `cargo build --release -p thunderjaw-control --target thumbv7em-none-eabihf --no-default-features`
  builds the controllers for a Cortex-M4F. Add `--features alloc` for the trackers.
