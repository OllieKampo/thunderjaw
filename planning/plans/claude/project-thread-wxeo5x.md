# Plan: `claude/project-thread-wxeo5x`

**Status:** Agreed 2027-01-01

**Part of:** [the simulator without a window](../../roadmaps/sim.md), phase 7: G12 and G13 of [0.2.0](../../milestones/0.2.md)

## Objective

A run can be written to a log, read back from any moment, run again and compared with another. One command does that and answers pass or fail. The app's Replay view and the release's gate stand on it.

## Scope

- **In:**
  - [The log](../../../docs/sketches/04-simulator-scenarios.md#the-log-recordrs), laid out as the [sim page](../../../docs/sim.md#recording-and-replay-recorder-replay) says, [reading it back](../../../docs/sketches/04-simulator-scenarios.md#reading-a-log-back), and [the runner](../../../docs/sketches/04-simulator-scenarios.md#the-headless-runner-binrunrs).
  - Two of the four places that the roadmap lists: `Report::faults_on` and `Error::Outside`.
- **Out:** `Simulation::run`, stored numbers of whole runs (phase 8), the MCAP export (0.4.0), solids that are put in during a run, logs of a real robot (0.7.0), compression.

## Acceptance criteria

1. **What the run gave, the log gives.** For runs with every robot, sensor and fault, orders by hand and notes, all of it comes back equal, with the true poses every 20 ms, the world, the scenario and the verdict.
2. **From any moment.** For 1,000 random times, `seek` gives the same steps as reading from the start. The frames stand as at the last true pose before that time.
3. **Running it again** repeats each of these runs, with orders by hand and with faults switched during the run. One number changed in the log's scenario, in an order or in a reading is found at the first step it shows in, with what parted.
4. **Two logs** of one run are the same, also if one is from x86-64 and one from WebAssembly. Another seed, order, world or length is told apart at the right step.
5. **Cut off** at any byte after the world, a log opens up to its last whole block and says that it was cut off. It is never called the same run. One flipped bit is an error that says where. No damage makes it panic, or take more memory than the file is long.
6. **Refused with the reason:** a file that is no log, another format, with the version that wrote it, another number type, a log without a scenario that is to run again, recording that begins after the first step, a disk that is full.
7. **The runner.** `thunderjaw-run scenarios/route.toml --log route.tjlog` prints each condition and ends with 0. It ends with 1 if one fails or there is none, and with 2 if it could not run. `--seed`, `--no-faults` and `--f32` change the run. `--again` runs a log again, and `--compare` takes two: 0 for the same, 1 for different or cut off. It writes over an older log and over no other file.
8. Recording the route costs at most 0.6 µs a step, where a step takes 1.3 µs, and at most 5 MB a minute.
9. `just check`, `just oldest` and `just package` pass.

## Approach

1. **What the log needs first** (`simulation.rs`, `run.rs`, `error.rs`). `Report::faults_on`. `Run::switch_faults`. `Error::Outside` holds the error of somebody's own robot or sensor.
2. **Writing** (`record.rs`, `record/format.rs`). `Keep`, `Truth` and a `Recorder` that looks at a `Simulation` after each step. `Run::record` starts one. `Run::close_log` ends it with the verdict, if the run is over, and the index; dropping the run does the same. The header is TOML with the scenario, and its checksum stands in the block with the world. Each block begins with a true pose. Records are in `postcard` 1.2, checksums are the FNV-1a that `fingerprint.rs` has. If writing fails, the step gives the error and the log is given up.
3. **Reading** (`replay.rs`). `Replay` over anything that can be read and sought: `step`, `seek`, `header`, `world`, `frames`, `verdict`, `end`, which is finished, stopped or cut off. A length is checked against the file before memory is taken.
4. **Again, and two logs** (`replay.rs`). `rerun` and `compare` give a `Comparison`: the first `Difference`, if any, whether a log was cut off, and the sensors that no scenario holds, which were not compared.
5. **The runner** (`src/bin/run.rs`), with its words read by hand, and `just run`.
6. **Records.** The sim page, goals, roadmap, changelog and decisions.

## Commit points

- [x] `feat(sim): let through the error of somebody's own robot`: step 1
- [x] `feat(sim): write a run to a log and read it from any moment`: steps 2, 3
- [x] `feat(sim): run a log again and compare two`: step 4
- [x] `feat(sim): add the runner`: step 5
- [ ] `docs: record logs and the runner`: 6

## Checks

- Tests in `f32` and `f64`: random scenarios as in `tests/scenario.rs`, written and read, run again and compared.
- Each byte of a short log is cut at and flipped, and long ones at random.
- The runner's tests start the program.
- A log from WebAssembly against one from x86-64, by hand until phase 8.
- Benchmark `record`: the route with and without a log, and opening, seeking and running again.

## Next step

The records: the sim page, goals G12 and G13, the roadmap, the changelog and the decisions.

## In progress

Nothing.

## Decisions

- 2027-01-01, other than in the sketch:
  - The `Recorder` stands beside the `Simulation` and not in it. The step stays as it is, and one put together by hand is recorded by the same three calls.
  - A log that was not closed is told from a run that was stopped early.
  - Each block begins with a true pose, or the frames after a `seek` would be those of another moment.
  - The header has a checksum. Without one, a flipped digit in the scenario goes unseen until the log runs again.
  - `rerun` and `compare` say what they left out and that a log was cut off. In the sketch both give `None` for the same run and nothing else.
  - The runner has `--compare`, as decided on 28 December 2026, and `--f32`, for the gate holds in both.
- 2027-01-01: a log does not say that a reading was lost, which was left open for this plan. The gap shows in the readings and the faults are in the scenario, and a log from a real robot can never say it.
- 2027-01-01, by the developer, with the plan: a log that was cut off never counts as the same run, for nothing is known of the rest. And the four places that the roadmap lists:
  - `Simulation::run` waits for Python (0.6.0), which needs one call for many steps. In Rust a loop does it, and can look at each step.
  - `Error::Outside` and `Report::faults_on` join.
  - `field_of_view` and `gyroscope` stay: they say what they are.
- 2027-01-01, as it was built:
  - Steps 2 and 3 are one commit, since each test of the writing reads back what was written.
  - The header's checksum stands before the header and not in the block with the world. There it could only be read once the number type was known, and a log of the other type passed for a damaged one.
  - `Replay` has `was_cut_off()` and `verdict()` in place of `end`. A run that was stopped is neither cut off nor has it a verdict.
  - The last step of each block has the true pose too, so reading on into a block and seeking there give the same frames.
  - A number noted before the log begins is in it all the same.
  - The checksum of a block is not FNV-1a. Byte by byte it cost 0.15 µs a step, and the log 0.66 µs with its file. One that takes eight bytes at a time brings that to 0.55 µs, and finds any single bit too.
  - `rerun` also looks whether the script's orders are in the log, if it is of a whole run. The log's orders alone would hide a script that was changed.
- 2027-01-01, measured with a trial on an Intel Xeon at 2.3 GHz: encoding the route's reports costs 0.44 µs a step, and gives 3.9 MB a minute.

## Tried and dropped

Nothing.

## Open questions

None.
