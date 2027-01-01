# Plan: `claude/project-thread-wxeo5x`

**Status:** Agreed 2027-01-01

**Part of:** [the simulator without a window](../../roadmaps/sim.md), phase 6: G3, G11 and the second half of G8 of [0.2.0](../../milestones/0.2.md)

## Objective

One TOML file says everything a run starts from, what the robots are told and when, and what counts as a pass. The runner, the app, and later gates and demos start from it.

## Scope

- **In:** the scenario type and its file, scripts, pass conditions, a run that ends in a verdict, and the gate's scenario.
- **Out:**
  - The log, the command and its `--no-faults` (phase 7), and stored numbers for whole scenarios (phase 8).
  - Goals, generated worlds and the `[program]` section (0.4.0). Each is an unknown word until then.
  - The line of a mistake that only shows as the run is put together, such as a robot that is not there. The error names the entry, and the app adds the line in its phase 3.

## Acceptance criteria

1. **Unchanged.** 1,000 random scenarios, with every kind of solid, robot, sensor, order and condition, come back from their text as they were, and write the same text again. A run of each of 20 gives the same reports as one of the scenario built in code.
2. **Every setting is in a saved file,** those left at their default too. Only zeros of a place and empty lists are left out. A stored file holds this.
3. **What is left out** has its default, and a robot without a body gets one that fits its kind: round for two wheels and for the one that goes any way, a box over both axles for a car.
4. **A mistake in the text** is refused with its line: an unknown word, a missing one, a wrong type, a number that makes no sense for a shape or an order, and another format.
5. **A mistake in what it says** is refused before the first step, with the entry's name or its place in the list: a robot that is not there, a name used twice, a robot in a wall or above the floor, a sensor's settings, rate or faults, an order that the robot cannot carry out, one that would never act, a condition without a limit, with one that is not finite, or with limits that nothing can meet.
6. **The script.** An order acts on the first step that begins at or after its time, and those of the same time in the order of the file.
7. **The verdict** has for each condition the value that decided it, its margin and its time, for `at_end`, `always` and `once`, with either limit or both. Something never measured fails, and so does a value that is not a number.
8. **The gate's scenario,** `scenarios/route.toml`, passes in `f32` and `f64`. With a wall across its route it fails both its conditions.
9. A step of a run with four conditions costs at most 0.1 µs more than one of its simulation. `just check`, `just oldest` and `just package` pass, and the tests in WebAssembly by hand.

## Approach

1. **The file** (`scenario.rs`, `error.rs`, `simulation.rs`, the settings of robots and sensors).
   - `Scenario` holds the seed, the step, the duration, the world's solids and the robots with their sensors and faults. `from_toml`, `to_toml`, `load` and `save` read and write it, and `build` gives a `Simulation`. A place is `At`: `x`, `y`, `z`, `yaw`, `pitch`, `roll`.
   - `Simulation::find_robot` and `find_sensor` give the ids of what a file names.
   - An error found by `build` says where: ``sensor `rover/lidar`: ...``.
   - `toml` and `serde` become plain dependencies of `sim`, and its `serde` feature goes.
2. **The run** (`run.rs`, `check.rs`).
   - `Scenario` gains `script`, a list of `Cue` with `core`'s `Action`, and `pass`, a list of `Check`.
   - `Run::new` looks everything up. `step` gives out the orders that are due, steps, and looks at each condition. `send` adds an order from outside, `note` gives a number of the program's own, `finish` goes to the end, and `verdict` says how it stands.
   - `Run::with_simulation` takes one to which the program added a robot or a sensor of its own.
3. **The gate's scenario** (`scenarios/route.toml`, `tests/route.rs`, `benches/`): along walls and round a corner, with wheel odometry and a lidar.
4. **Records.** The sim and repository pages, decisions in a new file for scenarios and logs, the goals, the roadmap and the changelog.

## Commit points

- [x] `feat(sim): read and write a scenario as a file`: step 1
- [x] `feat(sim): follow a script, and say whether the run passed`: step 2
- [x] `feat(sim): add the scenario of the gate`: step 3
- [ ] `docs: record scenarios, scripts and pass conditions`: step 4

## Checks

- Places and angles by `docs/conventions.md`. The route's end is worked out by hand in its file.
- Every test in `f32` and `f64`. Faults planted in the new code, one at a time.

## Next step

Step 4: the sim page, the sketch of the module tree, the decisions, the goals and the roadmap. Then `finish-branch`.

## In progress

Nothing.

## Decisions

- 2026-12-22 and 2026-12-28: the shape of the file, unknown words as errors, every setting saved, scripts at set times only, the two lists and what is refused, in [the decisions](../../decisions/sim.md) and on [the sim page](../../../docs/sim.md#scenarios-recording-and-replay).
- 2027-01-01: tried outside the repository. All of it works with `toml` 1.2, which gives the line and the place in it, and keeps a seed of 64 bits. Loading the trial's route took 0.04 ms and 20 s of it with a lidar 6 ms. Four conditions cost 0.02 µs a step.
- 2027-01-01, the developer: a robot without a `body` gets one that fits its kind and its size, written out when the file is saved. The sketch gave all of them the same small cylinder, which on a car stands over the rear axle and leaves its front out, so it drives its nose through a wall. Refusing a robot without one was the other way.
- 2027-01-01, the developer, with the plan: `serde` is no longer a choice for `sim`. Files and logs are what the crate is for, `toml` was to be a plain dependency anyway, and it needs `serde`.
- 2027-01-01, the developer, with the plan: a script holds `core`'s `Action` itself. The sketch had a type of its own for the goals, which are written otherwise in a file, and that can come with them in 0.4.0.
- 2027-01-01, the developer, with the plan: a run cannot be stepped past its end, or the verdict would change after it was given.
- 2027-01-01, the developer, with the plan: two pass conditions cannot have the same name, or the verdict would not say which one failed.
- 2027-01-01, the developer, with the plan: a value that is not a number fails its condition. In the trial code it passed one that has to hold always, as every comparison with it is false.

- 2027-01-01: `Scenario` has no field for the format. It is a matter of the file, so `to_toml` writes it and `from_toml` takes it off first. A log will have a number of its own.
- 2027-01-01: one commit more, which shortens the changelog, for it was near its limit.
- 2027-01-01: a name used twice has an error of its own, for `core`'s spoke of the number of a frame.

- 2027-01-01: a run that checks nothing has not passed, so that a test never rests on an empty list. The runner can still tell it from one that failed.
- 2027-01-01: an order that a program sends comes before those of the script for the same step, so the script's counts.

- 2027-01-01: the route's times take in how long the robot needs to speed up and to get into the curve, so its end is right to a millimetre and the limit can be 1 cm. With round times it was 7 cm off.
- 2027-01-01: measured on the machine of the other figures: four conditions add 0.03 to 0.06 µs to a step, the route is read in 0.05 ms, and its 16 s take 14 ms.

## Tried and dropped

Nothing.

## Open questions

None.
