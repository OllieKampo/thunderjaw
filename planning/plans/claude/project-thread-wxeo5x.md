# Plan: `claude/project-thread-wxeo5x`

**Status:** Draft

**Part of:** [the simulator without a window](../../roadmaps/sim.md), phase 5: the first half of G8 of [0.2.0](../../milestones/0.2.md)

## Objective

A reading of any sensor can arrive late, or not at all, as on a real robot. It is off unless it is set, and one switch turns all of it off. So a filter or a demo can be tried both ways on the same run.

## Scope

- **In:** `delay`, `jitter` and `loss` for any sensor, a user's own included, and the switch.
- **Out:**
  - `faults` in a scenario file (phase 6), and the runner's `--no-faults` and the log (phase 7).
  - Wheel slip and GPS drift (0.3.0), and the lidar's sweep (0.9.0).
  - Losses that come in runs. Each reading is lost or not by itself.
  - Late orders to a robot.

## Acceptance criteria

1. **Late as set.** A reading is in the report of the first step at or after its arrival, and keeps the time at which it was taken. With a delay alone, each is exactly that late. With jitter on top, 20,000 readings are spread evenly from the delay to delay plus jitter, counted in steps of 1 ms: the mean and the share in each fifth of the range are right to four standard deviations.
2. **In order.** No reading of a sensor comes before an earlier one of it, also if the jitter is ten times the time between two. None waits for a step beyond the first one at or after delay plus jitter.
3. **Lost as set.** Of 20,000 readings the set share goes missing, to four standard deviations. A loss of 0 loses none, and 1 loses all.
4. **Switched off is the same as none.** With faults set and the switch off, every report is that of a run without faults to the last bit.
5. **Nothing else changes.** Faults change when a reading comes and whether it does, never what it says. Those of one sensor change nothing of another. Delay and jitter do not change which readings are lost.
6. **During a run** the settings and the switch can change. It counts for what is read from then on, and readings on their way arrive as they would have. Criterion 2 holds across the change.
7. **Refused,** with everything left as it was: a delay or a jitter below zero, a loss outside 0 to 1 or not a number, and a sensor that is not there. The error names the setting.
8. Stored late readings hold in CI on Intel, ARM and Windows, on macOS daily, and by hand in WebAssembly.
9. Without faults a reading costs at most 0.05 µs more than now, and with them at most 0.1 µs. `just check`, `just oldest`, `just package` and `just targets` pass.

## Approach

1. **Late and lost readings** (`sensor/fault.rs`, `sensor.rs`, `simulation.rs`, `error.rs`).
   - `Faults<T>` has `delay` and `jitter`, each a `Duration`, and `loss`. By default all are zero.
   - `Simulation::set_faults(sensor, faults)` checks and sets them, and `switch_faults(on)` is the switch, on from the start.
   - Each sensor has a queue of its own, which keeps its memory. Because nothing overtakes, a new reading goes to the back with the later of its own arrival and that of the one before it. After every step those at the front that have arrived go into the report. A sensor without faults, and with nothing on its way, skips the queue.
   - The draws come from `seed.named("rover/gps").named("faults")`, the jitter's and the loss's for every reading, also if one of them is zero.
   - Tests in `tests/faults.rs`: criteria 1 to 7, with the GPS, a lidar and a sensor of the test's own.
2. **Stored readings and a benchmark.** A row `late` in `tests/same_bits.rs`, and a late IMU in `benches/sense.rs`.
3. **Records.** The sim page, decisions, the roadmap and the changelog. G8 stays open until phase 6.

## Commit points

- [ ] `feat(sim): deliver readings late, or not at all`: step 1
- [ ] `perf(sim): time late readings, and store what they give`: step 2
- [ ] `docs: record late and lost readings`: step 3

## Checks

- Times are whole nanoseconds. A reading stays in the frame and at the time it was taken.
- Every test in `f32` and `f64`. Faults planted in the new code, one at a time, each to be found by a test.
- Timed against `main` in turns, the best of five runs each.

## Next step

The plan waits for the developer's agreement. Then set its status, and start with step 1.

## In progress

Nothing.

## Decisions

- 2026-12-22 and 2026-12-28: the three settings and what they mean, no overtaking within a sensor, one switch, a stream of their own for the draws, and what is refused, in [the decisions](../../decisions/sim.md) and on [the sim page](../../../docs/sim.md#limits-shared-by-all-sensors).
- 2027-01-01: tried in a copy of the crate. With a delay of 30 ms and 50 ms of jitter, readings came 31 to 80 ms late, 55.5 on average, in steps of 1 ms. Of 20,000 with a loss of 0.3, 70.1% arrived. A late IMU reading cost 0.04 µs.
- 2027-01-01, a proposal: a jitter longer than the time between two readings is allowed. Many then wait for the one before, so they are later on average than half the jitter. At 50 Hz with 200 ms it was 137 ms and not 100. The docs will say so.
- 2027-01-01, a proposal: the report does not say that a reading was lost, as a robot would not know. What the log keeps is for phase 7.

## Tried and dropped

- One queue for all sensors, sorted by arrival, as in the trial code. See the open question.

## Open questions

- In which order the report lists readings that arrive in the same step. Recommended: by sensor, in the order they were mounted, as now, and a sensor's own from old to new. The page says by arrival time first, then by sensor. That tells apart only what happens within one step, where everything else counts as happening at its end, and it takes a sorted queue for all sensors.
