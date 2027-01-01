# Roadmap: the simulator without a window

**Status:** In progress

**Goal:** G1 to G13, G18 and G19 of [0.2.0](../milestones/0.2.md), and the headless half of its gate

A scenario file runs from the command line, gives a pass or a fail, and leaves a log that repeats on every system. It takes eight branches because the world, the robots, the sensors and the files each need their own tests before the next one stands on them.

## Scope

- **In:** what `thunderjaw-core` still lacks for it, and every part of the [sim page](../../docs/sim.md) that is marked 0.2.0.
- **Out:**
  - The app, which has a [roadmap of its own](app.md).
  - Wheel slip, GPS drift and the lidar's sweep, which wait for the filters (0.3.0) and the clouds (0.9.0).
  - Goals and waypoints in a script (0.4.0), and the world generator (0.4.0).
  - Terrain and contact (0.6.0), and moving obstacles (0.9.0).
  - Publishing `thunderjaw-sim`, which joins crates.io at 0.4.0.

The [trial code](../../sketches/crates/thunderjaw-sim) has tried these shapes. Each branch takes from it what holds, and adds the errors, the docs and the tests. The phases that were left on 1 January 2027 build on these parts of the API sketches:

- **Phase 6:** [a scenario file](../../docs/sketches/04-simulator-scenarios.md#a-scenario-file), [its type](../../docs/sketches/04-simulator-scenarios.md#the-scenario-type-scenariors), [pass conditions](../../docs/sketches/04-simulator-scenarios.md#pass-conditions-checkrs) and [one run](../../docs/sketches/04-simulator-scenarios.md#one-run-runrs).
- **Phase 7:** [the runner](../../docs/sketches/04-simulator-scenarios.md#the-headless-runner-binrunrs), [the log](../../docs/sketches/04-simulator-scenarios.md#the-log-recordrs) and [reading it back](../../docs/sketches/04-simulator-scenarios.md#reading-a-log-back).
- **Phase 8:** [how two platforms compare a run](../../docs/sketches/02-simulator-world-and-robots.md#questions-the-code-raised), question S10, and [the program that did it](../../sketches/tools/sim-check/src/bin/fingerprint.rs).

Phases 2 to 5 left the sketches in four places without saying so. The plan of phase 7 settles whether each stays:

- `Simulation::run`, which takes [many steps and gives one report](../../docs/sketches/02-simulator-world-and-robots.md#one-step-simulationrs), is missing.
- `Error::Outside`, which carries [an error of a user's own robot or sensor](../../docs/sketches/02-simulator-world-and-robots.md#from-python-how-a-robot-written-in-python-is-bound), is missing.
- `Report::faults_on` is missing. [Running a log again](../../docs/sketches/04-simulator-scenarios.md#reading-a-log-back) needs it, since the switch can change during a run.
- `Lidar2::width` became `field_of_view`, and `Imu::gyro` became `gyroscope`. Scenario files use these words.

## Phases

| Phase | Done when | Branch | PR | Status |
| --- | --- | --- | --- | --- |
| 1. What `core` still lacks: `Command`, the test kit for `Occupancy`, random streams that go by name | The kit passes `core`'s own test worlds and catches each of a set of maps that are wrong on purpose. A seed and a name give the stored draws on every system CI checks, and one more stream changes no other. A `Command` comes back unchanged from `cast` and `serde`. | `claude/project-thread-wxeo5x` | [#20](https://github.com/OllieKampo/thunderjaw/pull/20) | Done |
| 2. World: solids over `parry3d`, asked in 2D and in 3D | The world passes the kit in `f32` and `f64`. A ray meets each shape where its closed form says. Stored hits come out the same on every system CI checks, WebAssembly included. | `claude/project-thread-wxeo5x` | [#22](https://github.com/OllieKampo/thunderjaw/pull/22) | Done |
| 3. Clock and robots: the fixed step, three ways to drive, collisions | Each robot follows its closed-form path. Driven into a wall, each stops and reports one collision. The same orders give the same fingerprint after every step. | `claude/project-thread-wxeo5x` | [#24](https://github.com/OllieKampo/thunderjaw/pull/24) | Done |
| 4. Sensors: wheel odometry, IMU, GPS, 2D lidar | Without noise, each gives its closed-form reading. With noise, many readings have the mean and the spread that were set. One more sensor changes no reading of another. | `claude/project-thread-wxeo5x` | [#25](https://github.com/OllieKampo/thunderjaw/pull/25) | Done |
| 5. Faults: late and lost readings | Readings come as late as was set, never overtake each other, and go missing at the rate that was set. Switched off, a run is the same as one without faults. | `claude/project-thread-wxeo5x` | [#26](https://github.com/OllieKampo/thunderjaw/pull/26) | Done |
| 6. Scenario files, scripts and pass conditions | A scenario comes back unchanged from its file. Each mistake that the sim page lists is refused with its place. The gate's scenario passes, and fails once a wall stands across its route. | `claude/project-thread-wxeo5x` | [#29](https://github.com/OllieKampo/thunderjaw/pull/29) | Done |
| 7. Logs and the runner | One command runs a scenario, writes its log and answers pass or fail. The log runs again to the same end. A log that was cut off is said to be one. Two logs that differ are told apart at the right step. | `claude/project-thread-wxeo5x` | | In progress |
| 8. The cross-platform check | G5's check holds in CI. | | | Planned |

Two parts are less certain than the rest. The trial code gave the same bits through `parry3d` on Linux and in WebAssembly, but was never tried on Windows or macOS, and every sensor and collision rests on it: phase 2. The order in which the parts of a step act decides what a log means, and changing it later would change every stored number: phase 3.

From phase 2 on, each branch brings stored results of its own, so phase 8 only adds the two whole runs.
