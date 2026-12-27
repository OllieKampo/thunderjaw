# Plan: `claude/project-thread-r7y894`

**Status:** Agreed 2026-12-27

**Part of:** phase 2 of the [core crate's roadmap](../../roadmaps/core.md), for G7 of [0.1.0](../../milestones/0.1.md)

## Objective

`thunderjaw-core` gets its rigid transforms, in the plane and in space, and the steps between a pose and a small motion. Every estimator, planner and simulator is built on them, so their formulas must hold in `f32` as well as in `f64`, near zero and near half a turn. They are also the first types worth storing, so the `serde` feature starts here.

## Scope

- **In:** `Transform2`, `Transform3`, `Twist2` and `Twist3`, with the names and fields of [sketch 1](../../../docs/sketches/01-core-types.md). An `is_finite` on each, which four trial crates had to write for themselves. The `serde` feature.
- **Out:** transforms that check their frames, and the frame tree (phase 4). The derivatives of `exp` and `log`, which come with the pose graph (0.10.0). Benchmarks, until the first crate with a loop of its own picks how they are run. Changes to nalgebra's yaw, pitch and roll, which are for input and display only.

## Acceptance criteria

One *unit* is the rounding of the type: 6e-8 in `f32`, 1.1e-16 in `f64`. An error is relative to the length of what it is in: the straight part or the turn.

1. `exp` is within 16 units of the reference table, in both types, for turns from zero to just under half a turn.
2. `log` gives the motion back within 16 units over the same turns, down to a turn of 1e-30 rad. The trial code loses every turn under 2e-7 rad in `f32`.
3. A third of the way between two rotations is right within 16 units of a radian, however close they are. The trial code can be 3e-4 rad off in `f32`.
4. On a flat floor, `Transform2` and `Transform3` agree on every method they share.
5. The planar angle is always within (-π, π]. The trial code gives -π for some robots that face backwards.
6. After a million multiplications a rotation's length is within 4 units of 1.
7. A stored transform comes back with the same bits. Reading refuses NaN, infinity and a rotation whose four numbers are more than 2% off length 1.
8. Transforms give the stored bits on Linux, macOS and Windows.
9. `just check` passes, and `just targets` builds the crate with `serde` and without the standard library.

## Approach

1. **Transforms.** `src/transform.rs`, with `planar.rs` and `spatial.rs` under it: the types, `new`, `identity`, `inverse`, points and directions each way, `*`, `cast`, `to_planar`, `to_spatial`, `is_finite`. Multiplying brings the rotation's length back to 1 with one step of Newton's method in place of a square root. `to_planar` takes the heading straight from the quaternion, and wraps it.
2. **Small motions.** `Twist2`, `Twist3`, `exp`, `log`, `plus`, `minus`, `adjoint`, `interpolate`. The formulas are those of Solà, Deray and Atchuthan (2018), appendices B to D: (145), (146), (156) to (159) and (172) to (175). They are written in the sine and cosine of half the turn, which nothing cancels, so no series is needed and only a turn of zero is a case of its own. `interpolate` goes a share of the way along `log`, which is the same path as slerp.
3. **The reference.** `tests/exp_table.py` sums the matrix exponential itself in exact fractions, for some forty motions that `f32` holds exactly, and writes the table that `tests/transforms.rs` reads. It shares no formula with the crate.
4. **Storing.** An optional `serde`, with nalgebra's own switch for it. A private trait lets every `Float` be stored, so no signature has to ask. Reading goes through a check of each type, and leaves alone what is already right to the last bit.
5. **Stored bits.** `tests/same_bits.rs` gets a row for each of `*`, `exp`, `log`, `interpolate` and `to_planar`, in the plane and in space.

The core page, the crate's README and docs, and the changelog change in the commit that changes what they describe. `crates/AGENTS.md` asks every small-angle formula for a series branch, which becomes a form that stays exact near zero.

## Commit points

- [x] `feat(core): add the rigid transforms`: step 1
- [x] `feat(core): add small motions and the steps between poses`: steps 2 and 3
- [ ] `feat(core): store transforms with serde`: step 4
- [ ] `test(core): hold the transforms to stored bits`: step 5

## Checks

- Conventions: `a_to_b` chains left to right, the straight part first, small changes in the pose's own frame, bare quaternions as x, y, z, w, and yaw, pitch and roll in that order. Each has a test.
- Closed forms: quarter and half turns, a screw, a circle's arc.
- The edges: no turn, exactly half a turn, just over it, and a nose straight up.
- Every test runs in `f32` and `f64`.

## Next step

The third commit point: the `serde` feature in `Cargo.toml`, the private trait in `src/math.rs`, and a check of each type on reading.

## In progress

Nothing.

## Decisions

- 2026-12-27: the developer agreed the plan, and asked for the pull request to be opened once the branch is reviewed.
- 2026-12-27: the formulas were tried before the plan was written, on 20,000 random motions for each of 27 turns, in both types. In half-angle form the worst error was 8.8 units. The trial code reached 22,000 units in `f64` near a turn of 0.1 rad, where its series stops too early.
- 2026-12-27: speeds of one call, in `f64`, on an Intel Xeon at 2.8 GHz, trial code against the new form: `exp` 59 and 24 ns, `log` 77 and 35 ns, `to_planar` 86 and 25 ns, `*` 31 and 13 ns. `interpolate` gets slower, 40 and 88 ns, which is the price of criterion 3.
- 2026-12-27: the script and its table are `make.py` and `mod.rs` in `tests/exp_table/`, for cargo takes each file directly in `tests/` for a test of its own. The twists have a file, `twist.rs`.
- 2026-12-27: `minus` subtracts the two places before it turns them, so a small step far from the origin keeps its digits. Going through `inverse`, as the trial code does, an `f32` step of 0.25 m at 1 km is wrong in its fourth digit.
- 2026-12-27: `*` is marked `#[inline]`. Without it the compiler makes it a call, and 13 ns become 27.
- 2026-12-27: the branch keeps the name the session was given, as `AGENTS.md` says.

## Tried and dropped

- nalgebra's slerp. In `f32` it takes two rotations less than about 1e-3 rad apart for the same one, or finds the angle between them badly.
- nalgebra's `from_scaled_axis`, which returns no turn at all for one below twice the type's epsilon.
- Multiplying without bringing the length back: after a million steps it was off by 150,000 units in `f32`.

## Open questions

- Assumption: a rotation read from a file is brought to length 1 if it is within 2% of it, which allows for numbers written by hand to two digits, and refused otherwise. An angle outside (-π, π] is wrapped, since it means the same.
- Assumption: seen from above, a robot whose nose points straight up has no heading. `to_planar` then gives an arbitrary one, and its docs say so.
- Assumption: a transform passes NaN on, as any arithmetic does. The crates refuse it where data comes in, and `is_finite` is there for that.
