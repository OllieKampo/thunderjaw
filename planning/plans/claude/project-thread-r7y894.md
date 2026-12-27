# Plan: `claude/project-thread-r7y894`

**Status:** Agreed 2026-12-27

**Part of:** phase 6 of the [core crate's roadmap](../../roadmaps/core.md), for G11 and G12 of [0.1.0](../../milestones/0.1.md)

## Objective

`thunderjaw-core` gets the last two things that the simulator, the maps and the planners share: the questions that they ask about free space, and the simple shapes that walls and robots are made of. Every row of the conventions page that `core` can break gets a test.

## Scope

- **In:** the `Occupancy` trait with its seven questions, `CellState`, `Shape`, `Solid`, `tests/conventions.rs`, and a row for shapes on the conventions page.
- **Out:** `Grid`, `Bounds` and the walk through cells (0.4.0). `SolidId`, which comes with the simulator that numbers its solids (0.2.0). Any world or map, which other crates bring. The wrapper that grows obstacles by a robot's radius (0.4.0).

## Acceptance criteria

1. A map that answers only `is_free` and `is_segment_free` gets the other five answers from the trait. On a world of discs, in the plane and in space, `first_hit` is within a ten-millionth of the segment's length of where the line meets the first disc, worked out in closed form. `state`, `clearance` and `cost` answer free or occupied, nothing, and zero.
2. `is_sweep_free` never refuses a way with room to spare, and never accepts one on which a robot overlaps an obstacle by more than 1/20,000 of its radius. Checked against the closed form, on ways that half the time pass within 2 mm of touching.
3. Given an end that is not finite, or a radius that is not finite or below zero, `first_hit` and `is_sweep_free` still end, and never say that the way is free.
4. A reference, a `Box` and an `Arc` to a map give the map's own answer to all seven questions, and so does `&dyn Occupancy`.
5. `Shape` and `Solid` have `cast`, `validate` and `serde`, with the promises of phase 5: back to the last bit, checked on reading, and a misspelt name refused.
6. `extent`, how far a solid reaches along a direction, matches the furthest of many points on its surface, for every shape and any turn. A `block` stands on the floor.
7. Each row of the conventions page has a test in `tests/conventions.rs`, or the release whose crate can first break it. A row that is added, renamed or removed fails until the file follows.
8. `just check`, `just oldest` and `just targets` pass.

## Approach

1. **Free space.** `src/occupancy.rs`, from the trial code.
   - `first_hit` gives the start if that is blocked, and otherwise halves the segment 24 times.
   - `is_sweep_free` first asks for the centre line. It then walks along by the clearance less the radius, in steps of at least 1/50 of the radius. If both ends of a step have room, geometry bounds the overlap between them by the step squared over eight radii. A step is also at least a millionth of the segment, so that an `f32` gets on.
   - A macro passes all seven questions on, for `&W`, `Box<W>` and `Arc<W>`.
2. **Shapes.** `src/shape.rs`: `Shape` is a box, a sphere, a cylinder or a capsule, and `Solid` is a shape and where it is. `block`, `extent`, `to_parent`, `cast`, `validate`, and a private twin for reading `Shape`. `Solid` needs none, for both of its parts check themselves.
3. **Conventions.** `tests/conventions.rs`: a macro takes each row's name with its test, or with a release. One more test compares the names with the tables of `docs/conventions.md`.
4. **Records.** The core page, the README, the changelog, two decisions, G11, G12 and the roadmap.

## Commit points

- [x] `feat(core): add the questions about free space`: step 1
- [x] `feat(core): add shapes and solids`: step 2
- [x] `test(core): hold the conventions page to tests`: step 3
- [x] `docs: record free space and shapes`: step 4

## Checks

- Discs of all sizes, thin posts included, in `f32` and `f64`, with the seed and the number of ways given.
- A wrapper that forgets one question must fail the test of criterion 4.
- By hand: a wall seen along x, a capsule that leans, a box turned by an eighth.
- Rows in `tests/same_bits.rs` for a first hit and for an extent.

## Next step

Deliberate faults, then the `finish-branch` skill.

## In progress

Nothing.

## Decisions

- 2026-12-26: the names, the signatures and what the answers mean, in [the decisions](../../decisions/core.md).
- 2026-12-27: the developer agreed the plan.
- 2026-12-27: the default of `is_sweep_free` keeps the trial code's walk, with a fixed share of the radius as its shortest step. The trial's step also grew with the way, so a robot 1 cm wide could step over a post on a way of 1 km. In 200,000 ways past 40 discs, half of them within 2 mm of touching, steps of 1/50 asked for the clearance 8.2 times on average, and those of 1/100 9.5 times. The overlap was at most 1/24,000 of the radius (seed 1).
- 2026-12-27: in the trial code a place that is NaN could make that walk go on for ever, in a world that still gives a clearance there. Hence criterion 3.
- 2026-12-27: a map that does not know its clearance refuses every robot with a radius above zero, as in the trial code. "Cannot say" must not become "free".
- 2026-12-27: whole sizes and not halves, and a capsule's height counts its round ends, as in the agreed sketch. MuJoCo's files hold halves, so its loader converts them.
- 2026-12-27: the walk adds 1/50 of the radius to each step, where it took the larger of the two before. The bound on the overlap holds for that too, and it asks for the clearance 6.6 times on average and not 7.7 (200,000 ways in the plane, seed 1).

## Tried and dropped

- Refusing a way as soon as there is less room than the shortest step, so that nothing ever overlaps: it refused 2,062 of 122,783 free ways, each by less than a millimetre, and asked more often.

## Open questions

- Assumption: `Shape` can be matched without a catch-all arm, like `JointCommand`, so a new shape is a breaking change that every solver notices.
- Assumption: the conventions test reads the page from the repository, so phase 7 leaves that test out of the published package.
