# Plan: `claude/project-thread-wxeo5x`

**Status:** Agreed 2027-01-01

**Part of:** [the simulator without a window](../../roadmaps/sim.md), phase 3: G4, G6 and G9 of [0.2.0](../../milestones/0.2.md)

## Objective

Robots drive through the world on a fixed clock: on two wheels, like a car, and in any direction. One that runs into something stops there, and the step reports it. The same orders give the same run.

## Scope

- **In:** `Clock`, `Pacer`, the `Robot` and `Drive` traits, the three drives, collisions, `Simulation` with its step and its fingerprint, and the first benchmarks.
- **Out:**
  - Sensors and how often they read (phase 4), scripts and files (phase 6), logs (phase 7).
  - Robots that see or hit each other (0.11.0). They pass through one another.
  - Robots moved by forces, and uneven ground (0.5.0 and 0.6.0).

## Acceptance criteria

1. At a steady order, each drive stays on its closed-form path for ten minutes: to 1e-9 m in `f64` and 1 mm in `f32`, at steps of 1, 2 and 10 ms. It speeds up and brakes within its limits.
2. Asked for too much, a robot slows all its speeds by one share, so the curve stays. In 10,000 random orders no limit is broken. A car that cannot turn so tightly takes its tightest turn.
3. Driven into each of the four shapes from random sides, at steps from 1 to 50 ms, a robot stops within 10 µm of it and never overlaps it. One collision is reported: the solid, the point, the normal and the speed there. In a corner it is one for each wall.
4. It is reported again only after the robot was 1 cm away from that solid. A robot can always leave what it touches, and a round one can turn there.
5. Two runs with the same orders have the same fingerprint after every step. One changed bit of a robot's state changes it. One more robot moves no other. Stored fingerprints hold in CI on Intel, ARM and Windows, on macOS daily, and by hand in WebAssembly.
6. These are refused, and the simulation stays as it was: a step of no length, senseless settings, a body that reaches below the floor, a start inside a solid, a name that is taken, an order for no robot, and one that the robot cannot obey.
7. At 60 pictures a second for ten minutes, `Pacer` loses no step. It pauses, goes ahead and changes speed. After a long gap it makes up for 0.25 s at most.
8. `just bench` times a step in the open, past a wall and against one, and the sim page gives the figures. `just check`, `just oldest` and `just targets` pass.

## Approach

1. **What stops a body.** `World::travel(body, from, motion)` gives how far a body gets along a steady motion, and what it touches there. The motion is split into parts shorter than a quarter of the body's width, so nothing is jumped. Parry's `query::contact` tests the end of each. The first part that overlaps is halved down to a micrometre, and the robot stands at the last free place.
2. **The clock** (`clock.rs`). `Clock` counts whole steps. `Pacer` turns real time into steps, and obeys `core`'s `ClockCommand`.
3. **Robots** (`robot.rs`, `robot/kinematic.rs`). `BodyState` holds the pose, the twist and the acceleration. `Robot` has `state`, `body`, `check`, `command` and `advance`. `Drive` is one function from an order to a twist, with settings apart from what it remembers. `Kinematic<D>` does the rest, and starts from a flat pose. The arc is `Transform3::plus`, and the car is the kinematic bicycle about its rear axle: LaValle, *Planning Algorithms* (2006), section 13.1.2.
4. **The step** (`simulation.rs`). Orders in the order they came, then robots in the order they were added, then the clock. `Report` holds the time, the orders and the collisions. Each robot has a frame in a `FrameTree`. The fingerprint is FNV-1a with 64 bits (RFC 9923) over the time and every robot's state. A simulation whose step failed half way refuses to go on.
5. **Stored fingerprints**, in `tests/same_bits.rs`.
6. **Benchmarks.** `benches/step.rs` with `criterion`, without its plots, and `just bench`.
7. **Records.** The sim page, the decisions, G4, G6, G9, the roadmap and the changelog.

## Commit points

- [x] `feat(sim): find what stops a body on its way`: step 1
- [x] `feat(sim): add the clock and the pacer`: step 2
- [x] `feat(sim): add robots that drive in three ways`: step 3
- [x] `feat(sim): step a simulation and report collisions`: steps 4 and 5
- [x] `perf(sim): time a step`: step 6
- [ ] `docs: record the clock and the robots`: step 7

## Checks

- Body frame: on the floor under the middle, a car's under its rear axle.
- The tests' closed forms share no code with the crate.
- Tests in both types, the long ones by hand.
- Deliberate faults.

## Next step

The sixth commit point: the sim page, the decisions and the other records.

## In progress

Nothing.

## Decisions

- 2027-01-01: the developer agreed the plan, with the choices below.
- 2026-12-22: the order within a step, one `Drive` function for a new robot, one report for each bump, and the pacer outside the simulation, in [the decisions](../../decisions/sim.md).
- 2027-01-01: a robot stops at what it meets, and no longer where the step began. The trial code stopped as far off as one step goes, 20 mm at 1 m/s and 20 ms. It then crept on, and one bump was reported twice, or three times at 50 ms. Halving, tried in 1.6 million steps of 1 to 200 ms with random worlds and orders, stopped within 1 µm, never overlapped and never held a robot that was led away.
- 2027-01-01: the 1 cm is measured to the solid, and for each solid by itself. The trial code measured from where the robot bumped, and kept one solid only.
- 2027-01-01: an order to go sideways is refused by a robot on two wheels and by a car. Left out in silence, a mistake in a script would show only in where the robot ends up.
- 2027-01-01: the speed of a collision is that of the body at the point that hit. A robot that turns on the spot into a wall would otherwise report 0.
- 2027-01-01: a car has a speed and an acceleration of its own and no limit on its turn, for its steering is that limit. The trial code had one and never read it. Nor did anything read a wheel's radius, so it waits for the odometry.
- 2027-01-01: `criterion` (0.8.2) for the benchmarks of every crate. It compares a run with the last one and says whether a change is more than noise. `divan` has had no release since April 2025, and `gungraun` needs Valgrind, which does not run on Windows.
- 2027-01-01: parry's `query::contact` was right about whether two shapes overlap in all of 480,000 pairs, upright, lying and leaning. Apart, its distance was off by up to 15 µm.
- 2027-01-01: a robot leaves a gap of one or two micrometres. Right at a solid, rounding decided whether it overlapped, and one round robot in 1000 could not turn where it had bumped. With the gap, none of 64,000 was held.
- 2027-01-01: `closest_points` and not `contact` tells whether a robot is still within 1 cm. `contact` gives nothing for one in 1000 pairs that all but touch, and a robot that pushed on was then reported in every step.
- 2027-01-01: a change that is too quick is shared out as well, so both speeds arrive together. Each at its own pace, as in the trial code, a robot that swaps speed for turn can go beyond its wheels' limit on the way.
- 2027-01-01: LaValle in place of Siegwart. The book is free to read online, and gives both models about the frames used here.
- 2027-01-01: between two looks a corner may brush past another by half of what the robot goes in a step, 1 mm at 1 m/s and 2 ms. A look at every distance on the way would close that, and was not built.

## Tried and dropped

- The trial code's shares. It held the turn to its limit before the speeds were shared, and a car's speed before its steering was worked out, so neither kept the curve.

## Open questions

None.
