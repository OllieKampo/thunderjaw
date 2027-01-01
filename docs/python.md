# Python

Thunderjaw ships a Python package, `thunderjaw`, so that people who work in Python can use the algorithms and the simulator without writing Rust. It is a layer of bindings over the Rust crates, built with PyO3 and maturin, and it holds no algorithms of its own.

## Decided

These were decided on 14 December 2026:

- **Most features are reachable from Python.** The condition is that this does not lower the quality of Thunderjaw as a whole. Building scenarios and adding assets to the simulation are included.
- **The bindings sit apart from the crates.** They live in their own crates under `python/`. No published crate depends on PyO3, so the crates keep their `no_std` and `wasm32` builds.
- **The package has one pattern throughout.** Imports read `thunderjaw.<area>`, the compiled module is private and named `_core`, large arrays reach NumPy without a copy, type stubs ship in the wheel, and every type is safe on free-threaded Python.

The rest of this section is a proposal. The five choices it raised were settled on the same day, and each is marked where it appears and listed in the [decisions](../planning/README.md#the-records).

## The quality rule

"Does not lower the quality" is turned into five checks, so that it can fail in CI and not only in review:

1. **No Python in a published crate.** No published crate has a `pyo3` or `numpy` dependency or a Python feature. CI reads each crate's dependency tree to check.
2. **No Rust API bent for Python.** A Rust API changes for the bindings only when the change is also better for Rust users.
3. **No algorithms in the bindings.** The binding crate converts types and errors and releases the interpreter. The Python code holds re-exports, stubs and thin helpers.
4. **Same result in both languages.** One seed, scenario and command list give the same log from Python as from Rust.
5. **Rust releases do not wait.** A release ships when its Rust gate passes. Bindings that are late follow in a patch release. The one exception is 0.8.0, whose gate is training from Python. Decided (14 December 2026).

A feature that cannot be bound inside these rules stays Rust-only, and the package's documentation lists it.

## What each module offers

**Decided (14 December 2026).** The package is one distribution with one compiled module, `thunderjaw._core`, and one sub-package per area, the gym included. A distribution per area would suit packages that share nothing, but Thunderjaw's areas pass each other the same transforms, clouds and paths, and PyO3 classes are not shared between separately compiled modules.

Decided (27 December 2026). A function that takes a transform takes one of Thunderjaw's own, and the earlier plan to take another library's as well is dropped. A transform can be built from a 4×4 matrix and gives its own, which carries it to and from other libraries. A matrix that is not a rotation and a shift is refused with a `ValueError`.

As proposed, the training dependencies of the RSL-RL adapter are an optional extra of that one distribution.

| Module | From Python you can | Shared with NumPy |
| --- | --- | --- |
| `thunderjaw.core` | Build transforms, stamped values, times and seeded generators, and hold the shared data types | Point clouds, laser scans and paths as read-only views; transforms as matrices |
| `thunderjaw.sim` | Build a scenario in code, load and save scenario files, step or run headless, read sensors and ground truth, record and replay | Lidar ranges, depth images, terrain height fields |
| `thunderjaw.filters` | Run every filter at any state size, with the ready-made models or your own, over one measurement or an array of them. The filters crate gains forms sized at run time for this, as decided on 14 December 2026 | Means and covariances |
| `thunderjaw.tracking` | Run a tracker over each step's detections and read the tracks | Detections and track states |
| `thunderjaw.planning` | Plan on a simulator world, a map or an occupancy array, and read the search statistics | Occupancy arrays, paths |
| `thunderjaw.control` | Use PID, LQR and the path trackers | Gains and state vectors |
| `thunderjaw.nav` | Set a goal or start exploring, step the Navigator and read its status | Goals, poses and paths |
| `thunderjaw.dynamics` | Load MJCF and URDF models, build a model in code, set actuators, run forward and inverse dynamics | Joint states, the mass matrix |
| `thunderjaw.gym` | Step batched environments, define a task over batched arrays, train through the RSL-RL adapter | Batched observations, actions and rewards, in `f32` |
| `thunderjaw.cloud` | Call every processing and registration function | N×3 point arrays |
| `thunderjaw.mapping` | Build, update and query the map types | Grid and voxel snapshots |
| `thunderjaw.slam` | Run localisation, scan matching, the pose graph and the full pipeline, and read the kept scans (decided 1 January 2027) | Poses, graph edges and kept scans |
| `thunderjaw.link` | Start the command server on a simulation; from 0.11.0, also connect to one as a client, command its robots and read their status (decided 21 December 2026), and send messages from robot to robot (decided 1 January 2027) | None |
| `thunderjaw.lab` | Define and run experiments over scenarios, Rust objectives or Python functions, and read every trial's results | Trial parameters and scores |

Three things stay Rust-only: `no_std` use, the quadruped's robot loop linked as a library, and per-environment callbacks inside batched training.

## Scenarios and assets from Python

An asset can be added from Python at three levels, and the levels differ in what they cost.

| Level | What is added | How | Where it runs |
| --- | --- | --- | --- |
| 1\. Arrange | Shapes, terrain, robots and sensors of kinds the simulator already has | A `Scenario` built in code is the same value a scenario file describes, and it saves to that file | Everywhere: Python, the app and the headless runner |
| 2\. New data | A robot model from an MJCF or URDF file or built body by body, terrain from a height array, actuator parameters | Registered on the scenario and saved beside its file | Everywhere, because the asset is data |
| 3\. New behaviour | A sensor, a kinematic robot, a controller or a filter model written as a Python class | The class follows a small protocol, and the simulator calls it on each step | In a Python process only |

Levels 1 and 2 keep every goal of this design. Level 3 has three costs: a call into Python on every step, scenarios that the app and the headless runner cannot load, and determinism that holds only if the class draws its noise from the generator it is handed. Level 3 is never used inside batched training. It was allowed on those terms on 14 December 2026.

## How the bindings are built

The bindings follow these rules:

- **Python sees concrete types.** Where a Rust API is generic, the binding crate picks the instances it exposes, such as a planner in 2D and in 3D.
- **Immutable values give views, and mutable objects give copies.** A point cloud or a path is frozen in Python, so NumPy can view its memory safely. A map that is still being updated hands out a snapshot.
- **Batch over chatter.** A call that tends to run in a loop has a bulk form, such as running a simulation for many steps or a filter over an array of measurements.
- **Release the interpreter.** Planning, registration, graph optimisation and simulation runs detach from the interpreter, so other threads keep working.
- **Safe without the GIL.** Binding classes take `&self` and lock inside Rust. Each docstring says whether the type can be shared across threads.
- **Errors map to built-ins.** Each crate's error type becomes a subclass of a built-in exception such as `ValueError`.
- **The wheel documents itself.** Every public name has a docstring with a runnable example, and complete `.pyi` stubs ship beside it, written from the Rust code, one file per area (decided 25 December 2026), and checked against the compiled module.
- **Names match the Rust names.** `Ekf` is `Ekf` in both languages, with the same units, frames and seeded generators.

| Concern | Proposal |
| --- | --- |
| Build | [maturin](https://crates.io/crates/maturin) 1.16 as the build backend, with [PyO3](https://crates.io/crates/pyo3) 0.30 and the [numpy](https://crates.io/crates/numpy) crate 0.30 |
| Python | 3.12 and later, with free-threaded builds a first-class target |
| Wheels | Three kinds per platform: abi3 for GIL builds from 3.12, cp314t for free-threaded 3.14, and abi3t built on 3.15 |
| NumPy | NumPy 2 is a required dependency, because arrays are the natural form of clouds, maps and batches |
| Environment | uv, with the Python checks added to the workspace's one check command |
| Checks | pytest, doctests, mypy in strict mode, stubtest against the compiled module, the full suite on free-threaded interpreters, and the parity test of rule 4 |

Versions were checked on crates.io on 14 December 2026: PyO3 0.30.1 (14 October 2026), numpy 0.30.0 (15 October 2026) and maturin 1.16.0 (29 October 2026). The numpy crate 0.30 requires PyO3 0.30, supports abi3t and converts to nalgebra up to 0.35, as its [changelog](https://github.com/PyO3/rust-numpy/blob/main/CHANGELOG.md) records.

## The binding crate

The binding crate and the Python package live together under `python/`, and nothing in them is an algorithm. This section is a proposal. The decisions behind it are on the overview.

```text
python/
├── pyproject.toml       distribution thunderjaw; maturin backend; module-name thunderjaw._core
├── Cargo.toml           crate thunderjaw-python: a cdylib and workspace member, never published
├── src/
│   ├── lib.rs           the _core module, which registers every area
│   ├── convert.rs       NumPy views, transforms to and from matrices, errors to exceptions
│   ├── core.rs          one file per area: wrapper classes around the Rust types
│   ├── sim.rs
│   └── ...
├── thunderjaw/          the Python package
│   ├── __init__.py      the version, and nothing else
│   ├── _core/           type stubs, one file per area, written from the Rust code and checked by stubtest (decided 25 December 2026)
│   ├── py.typed
│   ├── core/            __init__.py re-exports the area's names from _core
│   ├── sim/
│   ├── gym/             also holds rsl_rl.py, the training adapter
│   └── ...              one sub-package per area
├── tests/               pytest: per-area tests, parity tests against Rust, free-threaded stress tests
└── benches/             call overhead and zero-copy benchmarks
```

- **Out of the default build.** The crate is a workspace member, so it shares dependency versions and lints, but it is left out of `default-members`. A plain `cargo build` or `cargo test` never needs a Python interpreter.
- **One wrapper per Rust type.** A binding class owns the Rust value and exposes its methods. It adds no behaviour.
- **Generics are bound at fixed types.** Each planner is one Python class that takes any world: the simulator's world, a map type, or an occupancy array from NumPy as a `CellMap`. The number of coordinates in the start chooses between 2D and 3D.
- **Traits become base classes.** `Tracker`, `MotionModel`, `MeasurementModel` and `Sensor` each have a Python base class. A subclass is wrapped in a Rust adapter that calls back into Python on each step.
- **Views are tied to their owner.** A NumPy view holds a reference to the frozen object it came from, so the memory outlives the array.

The sketch below shows the three levels of adding to a simulation from Python. Names and signatures are a starting point.

```python
import numpy as np
from thunderjaw import sim

# Level 1: arrange parts the simulator already has.
scenario = sim.Scenario(seed=7, duration=10.0)
scenario.add_box(size=(4.0, 0.2, 1.0), at=sim.At(x=2.0, y=1.0, z=0.5))
rover = scenario.add_robot("rover", sim.DiffDrive(wheel_base=0.3))
rover.mount("lidar", sim.Lidar2(beams=360), hz=10, at=sim.At(z=0.3))

# Level 2: add an asset that is data.
scenario.set_terrain(np.load("hill.npy"), cell=0.1)
scenario.save("rover.toml")    # the app and the headless runner can load this file

# Level 3: add behaviour written in Python. It runs in this process only.
class Sonar(sim.Sensor):
    def sense(self, scene, noise):
        return scene.cast_ray((1.0, 0.0, 0.0), max_range=4.0) + noise.gaussian(0.0, 0.02)

run = sim.Run(scenario)
sonar = run.robot("rover").mount("sonar", Sonar(), hz=10)
lidar = run.sensor("rover/lidar")

report = run.advance(seconds=10.0)                    # releases the interpreter while it runs
ranges = report.readings_of(lidar)[-1].value.ranges   # a NumPy view, not a copy
```

## The Python track

The Python package grows beside phases 2 to 4, one step per release. It was decided on 14 December 2026 that most features are reachable from Python, that the work starts in the first release after 0.4.0, and that it rides the existing releases without gating them. What each step holds and the gate it must pass are a proposal.

| Step | Ships with | Python gains | Gate |
| --- | --- | --- | --- |
| 1\. Packaging and core | 0.5.0 | The binding crate and the maturin build under `python/`; `thunderjaw.core` with NumPy views; stubs written from the Rust code, one file per area (decided 25 December 2026), and their checks; all three wheel kinds built in CI | The wheel installs and imports on GIL and free-threaded interpreters, a point cloud reaches NumPy without a copy, and `stubtest` passes |
| 2\. Navigation and scenarios | 0.6.0 | `sim`, `filters`, `tracking`, `planning`, `control` and `nav`; scenarios built, saved and run from Python; controllers and filter models written as Python classes, on the run-time-sized filters that the filters crate gains in this release; experiments run from Python through thunderjaw.lab, with objectives written as Python functions; the first release on PyPI | The 0.4.0 gate scenario is built and run from a Python script, and its log matches the Rust run with the same seed |
| 3\. Models and terrain | 0.7.0 | `dynamics`; robot models loaded or built in code; terrain from height arrays; sensors and kinematic robots written as Python classes | The quadruped's model loads and stands from Python, and the run matches the Rust one |
| 4\. Training | 0.8.0 | `gym`, with the RSL-RL adapter | The 0.8.0 gate, which already trains from Python |
| 5\. Perception | 0.9.0 and 0.10.0 | `cloud` and `mapping`, then `slam`, each in the release that publishes its crate | Each release's gate scenario runs from Python with a matching result |
| 6\. Command | 0.11.0 | The command server started on a simulation from Python | An outside process commands a simulation that a Python script started |
| 7\. Review | 1.0.0 | Every area is bound, or listed as Rust-only with the reason. The package itself stays below 1.0.0 | Every earlier Python gate still passes on each change |

- **0.4.0 stays Rust only.** The first public release is not slowed, and steps 1 and 2 are the catch-up for the eight crates it publishes.
- **No Rust release waits for its step.** A step that is late ships in a patch release. Step 4 is the exception, because the 0.8.0 gate is a policy trained from Python.
- **The catch-up falls beside the dynamics releases.** 0.5.0 and 0.6.0 are the hardest releases in the plan, which is the reason the steps do not gate them.
