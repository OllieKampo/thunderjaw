# Plan: `claude/project-thread-wxeo5x`

**Status:** Agreed 2027-01-01

**Part of:** [the simulator without a window](../../roadmaps/sim.md), phase 8: G5 of [0.2.0](../../milestones/0.2.md)

## Objective

CI plays two whole scenarios on every system and holds each to the numbers stored in the repository. So a run that differs between two systems is found with the change that caused it, and the log it leaves says at which step it parts. It is the last branch of this roadmap.

## Scope

- **In:**
  - A scenario with every robot, sensor, fault and shape there is.
  - The test that plays it and the gate's route, as the [core page](../../../docs/core.md#the-same-result-on-every-platform) describes it. It follows [question S10](../../../docs/sketches/02-simulator-world-and-robots.md#questions-the-code-raised) and [the program that tried it](../../../sketches/tools/sim-check/src/bin/fingerprint.rs).
  - The tests of `core` and `sim` in WebAssembly, by one command and in CI.
- **Out:** the gate's comparison of a run in the window with one without (the app's roadmap), runs of the filters and of other crates (0.3.0 on), a real browser (the demos, 0.4.0).

## Acceptance criteria

1. **Everything.** `scenarios/everything.toml` has each of the three robots with each of the four sensors, every shape, readings that are late, out of step and lost, an outage of the GPS, and each robot running into something. A test counts all of it, so a kind that is missing is found. It passes its own pass conditions in `f32` and `f64`.
2. **Stored numbers.** Each of the two scenarios gives its three stored numbers, in `f32` and `f64`: for where the robots are, what they ran into and what the sensors read.
3. **Everywhere.** This holds on Linux on Intel and on ARM, on Windows and in WebAssembly for each change, and on macOS, which has run once for this branch.
4. **A difference is found.** With the platform's own sine in the lidar, planted by hand, the test fails. The log that it leaves, run again by `thunderjaw-run --again` without the fault, parts at the first scan.
5. **CI keeps the log** of a run that gave other numbers, on each of these systems. Tried once with a wrong number on this branch.
6. **WebAssembly.** `just wasm` runs every test of `core` and `sim` there, but those that need threads, files or a caught panic. These say so, seven of about 400 as tried. If Node is missing, it says what to install.
7. `just check`, `just oldest` and `just package` pass, and the two runs add at most 5 s to the tests.

## Approach

1. **The scenario.** A closed room of 8 by 6 m, 12 s, with the script of each robot and a comment on what each part is for. The test that counts is in `tests/whole_runs.rs`.
2. **The test** (`tests/whole_runs.rs`). It plays each scenario with a log in memory and folds every step into the three numbers, with the functions that `same_bits.rs` has, which move to `tests/common`. If they differ, it prints them as a table to copy, with what to do. It writes the log to `target/tmp` and names the command that runs it again.
3. **WebAssembly.** `just wasm` calls `tools/wasm.py`, which looks for Node and runs `cargo test --release --target wasm32-wasip1` with the checks for overflow on, since a `usize` has 32 bits there. `tools/wasi.mjs` starts each test in Node's WASI and opens the folder for what tests leave to it. `rust-toolchain.toml` gets the target. Each test that cannot run there is ignored with its reason.
4. **CI.** A job `WebAssembly` in `ci.yml`. The jobs that run the tests keep the logs in `target/tmp` when they fail, in `macos.yml` too. That one is started by hand for this branch, as its comment asks.
5. **Records.** The core and sim pages, the `wasm32` column in `docs/repository.md`, the README, G5, the roadmap, the changelog.

## Commit points

- [x] `test(sim): hold two whole runs to stored numbers`: steps 1, 2
- [x] `ci: run the tests in WebAssembly and keep the log of a run that differs`: steps 3, 4
- [x] `docs: record the check on every platform`: step 5

## Checks

- The numbers from x86-64 here against those from WebAssembly here, and those of ARM, Windows and macOS from CI.
- Faults planted one at a time: a robot, a sensor, a fault or a shape left out of the scenario, and the platform's maths.
- `tools/tests` for what `wasm.py` says without Node or with one that is too old.

## Next step

Start `macos.yml` for this branch as it stands, run all checks, and go on with the `finish-branch` skill.

## In progress

Nothing.

## Decisions

- 2027-01-01, tried outside the repository with a first draft of the scenario: both runs, in `f32` and `f64`, gave the same numbers on x86-64 and in WebAssembly. They take 3.1 s without `--release`. The platform's sine in the lidar changed the number of the readings in all four.
- 2027-01-01, by the developer, with the plan: all tests of `core` and `sim` run in WebAssembly, not only the stored numbers. That took 106 s on four cores, 9 s of it for the tests and the rest to build them. It finds what differs there, such as a `usize` of 32 bits.
- 2027-01-01, the platform's sine planted in the lidar: the numbers for the readings of both runs differ. Run again without it, the logs part at the first scan in `f64`, and in `f32` at the first scan in which rounding shows it, after 7.5 s and 9.9 s.
- 2027-01-02: WebAssembly gets only cargo's folder for what tests leave. Its files are found by the start of their path, which fails for the repository's folder on Windows. So the test that reads a page is ignored.
- 2027-01-02, tried in CI with a fault planted in the lidar, in a commit that did not stay: Linux on Intel and on ARM, Windows and WebAssembly all failed with the same new numbers in both tests, and kept four logs each. A session in the cloud cannot fetch them from GitHub's store. The same fault planted here left logs that part at the first scan, at 0.1 s, in all four.
- 2027-01-02: `just test` and `just wasm` go on after a test that fails. Otherwise a fault in a sensor stops them at `same_bits.rs`, before the test that keeps the log.
- 2027-01-01: three numbers a run and not one, as the core page has it. One more line then says whether the robots, the collisions or the sensors parted.
- 2027-01-01: Node's WASI starts the tests. The app needs Node already, and it has the engine that Chrome has. Wasmtime would be one more tool to install.
- 2027-01-01: the log that is kept has no readings, only a number for those of each step. `--again` needs no more.

## Tried and dropped

- Tests in WebAssembly as cargo runs them by itself: a panic ends the program, and what the test had to say was lost. `--no-capture` shows it at once.

## Open questions

None.
