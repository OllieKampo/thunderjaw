# Plan: `claude/project-thread-wxeo5x`

**Status:** Agreed 2026-12-31

**Part of:** phase 1 of the [simulator's roadmap](../../roadmaps/sim.md), for G10, G18 and G19 of [0.2.0](../../milestones/0.2.md)

## Objective

`thunderjaw-core` gets the three things that the simulator needs from it: random streams that go by a name, one type for what a robot or the clock is told, and a test kit that says where a map's answers break the rules of `Occupancy`.

## Scope

- **In:** `Rng::named`, `RobotId`, `Action`, `Command`, `ClockCommand`, the test kit, and the rules it holds a map to, written into the trait's docs.
- **Out:**
  - Actions that nothing in 0.2.0 obeys: goals and waypoints (0.4.0), thrusts (0.5.0), joints (0.6.0), exploring (0.11.0).
  - The scenario file's script (phase 6), and what a pause does (phase 3).
  - Comparing a wrapper with the map that it wraps. One map's answers cannot show that a question was forgotten.
  - WebAssembly in CI (phase 8).

## Acceptance criteria

1. A seed and a name give the draws of `make.py`, a second program written from the core page alone. The names are empty, of 5, 8, 11 and 17 bytes, and with an umlaut. One more row in `same_bits.rs` holds them in CI on Intel, ARM and Windows, and by hand in WebAssembly.
2. A named stream is the same however much its parent has drawn and whichever others were made. Of 100,000 names, 100,000 numbers, `a` followed by `b`, `ab`, and `a` with a zero byte, no two give the same stream.
3. A `Command` comes back unchanged from `cast`, TOML, JSON and postcard, in `f32` and `f64`. The orders in the [script on the sim page](../../../docs/sim.md#the-script-and-the-pass-conditions) read as an `Action`.
4. `validate`, and reading, refuse a speed that is not finite, a playback speed that is not above zero, and an advance below zero. An unknown action or field is refused by its name.
5. A test holds the postcard bytes of every kind of command, so a new kind can only go at the end, and older logs keep their meaning.
6. The kit finds nothing wrong with `core`'s sound test worlds: 1,000 of them for each of plane, space, `f32` and `f64`.
7. The kit finds each of at least 26 faults, one at a time, with each of 100 seeds, in all four.
8. What it finds names the rule, the two answers that do not fit and the place or way, so that they can be asked again.
9. A run takes under a second in a debug build, on a world of 40 discs. The same seed finds the same.
10. `just check`, `just oldest` and `just targets` pass.

## Approach

1. **Names.** `src/noise/generator.rs`: `named(&self, name: &str)`. The numbers are the name's length in bytes, then its UTF-8 bytes in pieces of 8, the lowest first, the last filled with zeros. For each in turn, the key becomes the first 32 bytes of block 2^63 + 1 of the stream with that number. `child` uses block 2^63, so a name never meets a number. The length comes first, so no name begins another. Follows Bellare, Canetti and Krawczyk, "Pseudorandom functions revisited: the cascade construction and its concrete security" (1996). The core page's table gets a row, and `make.py` its own version.
2. **Commands.** `src/data/command.rs`, read through `data/stored.rs`. `Command` is `Robot { robot, action }` or `Clock(…)`. `Action` is `Velocity` or `Stop`, and `ClockCommand` is `Pause`, `Resume`, `Advance` or `Speed`. All three are `#[non_exhaustive]`: whoever obeys commands refuses those it does not know.
3. **The kit.** `src/occupancy/check.rs`, with `alloc`, and no feature to turn on. `OccupancyCheck::new(low, high)` holds the area, the tries, the seed and the slack. `run(&map)` gives a report: each broken rule once, with an example and how often, and how many places were free.
   - It asks at places that are not finite, at random places, along random ways, and along ways aimed through places that it found blocked.
   - A disagreement counts only if it is still there a hair to every side, so rounding at an edge is no fault.
   - Each clearance and each robot's width is compared with every obstacle that was found.
4. **Records.** The core, sim and link pages, the README, the changelog, the decisions, G18, G19 and the roadmap.

## Commit points

- [x] `feat(core): name a random stream`: step 1
- [x] `feat(core): add the command for a robot and the clock`: step 2
- [x] `feat(core): add a test kit for maps`: step 3
- [x] `docs: record what core gained for the simulator`: step 4

## Checks

- The faults are what people get wrong: only the ends of a way tested, a post between two samples, a signed distance, a width forgotten, the last hit for the first.
- The kit on the trial simulator's world and on a map of cells, outside the repository.
- Deliberate faults in the new code, one by one.
- `same_bits` in WebAssembly, under WASI.

## Next step

The checks above that `just check` does not run, then the finish-branch skill.

## In progress

Nothing.

## Decisions

- 2026-12-28: `core` gains the kit and the named streams in 0.2.0, in [the decisions](../../decisions/core.md).
- 2026-12-31: the developer agreed the plan, and with it how a name becomes a stream: step 1, in which two names never meet. The alternatives were a 64-bit hash of the name as a child's number, which is one line, and with which two of a million names meet once in 37 million times, and a frame's 32-bit number, as in the trial code, with which two of 100 names do once in a million times.
- 2026-12-31: five rules are new in the trait's docs, because the kit needs them. The way back has the same answer as the way there. A way of no length is free if its place is. A map may close a place that it knows to be empty, but not open one that it knows to be occupied. The cost is finite where a planner may go. A map that says how far obstacles are does not refuse a robot that fits by that with 2% to spare.
- 2026-12-31: only actions that something in 0.2.0 obeys. The trial code had all of them, and its simulator refused goals, waypoints and exploring. A new one breaks nobody, since the type is `#[non_exhaustive]`. The core and link pages, which put goals in 0.2.0, follow.
- 2026-12-31: a playback speed is an `f64`, where the sketch had an `f32`. It belongs to the clock and not to the number type of a robot.
- 2026-12-31: the kit was tried outside the repository, with 1,000 tries. A run took 2.5 s in a debug build, on an Intel Xeon at 2.3 GHz. The kit in `core` takes 0.6 to 0.9 s, and what it finds is on the core page. It finds nothing in four worlds of the trial simulator or in 20 maps of cells either.
- 2026-12-31: by the trait, a place that is not finite is never free. The trait's own example and two of `core`'s test worlds call some such places free. They are mended with the kit.
- 2026-12-31: a disagreement about a first hit is judged as a whole at each shift, with that way's own first hit, and shifts are four times the slack. Before, one sound world of 8,000 was blamed, where a way in `f32` ran exactly through a post without a width. Now 4,000 maps whose answers are all wrong by up to the slack pass.
- 2026-12-31: an obstacle is any place that is not free, an unknown one included, and `clearance` says so. A robot's flank would otherwise pass through space that a careful map keeps closed.
- 2026-12-31: the kit draws from a stream named after it. With the seed of the map itself, some of its places were the middles of the map's discs, which made it look better than it was.

## Tried and dropped

- 100 to 400 tries in place of 1,000: in space, a map that samples a way every half metre was then missed with 8% to 24% of the seeds.
- Ways that all start at a random place: in space, a first hit that is wrong only from a blocked start was missed with 8 of 20 seeds. Now every eighth starts in a blocked place.
- Rays toward the nearest known obstacle for each clearance, a random radius for each way, and short ways: without them it finds as much, by the same 100 seeds.

## Open questions

None.
