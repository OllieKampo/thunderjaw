# Plan: `claude/project-thread-wxeo5x`

**Status:** Agreed 2027-01-01

**Part of:** phase 2 of the [simulator's roadmap](../../roadmaps/sim.md), for G1, G2 and G18 of [0.2.0](../../milestones/0.2.md)

## Objective

`thunderjaw-sim` begins, with the world that everything else in it stands on: solids on a flat floor. Rays can be cast into it, and it answers every question of `Occupancy`, in 2D and in 3D, in `f32` and in `f64`.

## Scope

- **In:** the crate, `World`, `SolidId`, `RayHit`, the flat answers, and the conversion to parry3d's types.
- **Out:**
  - What a robot touches (phase 3), and lidar (phase 4).
  - World files (phase 6).
  - Solids that move (0.9.0), and terrain (0.6.0).
  - Publishing the crate (0.4.0), and WebAssembly in CI (phase 8).
  - A benchmark harness, which comes with the step loop.

## Acceptance criteria

1. The test kit finds nothing wrong with 1,000 worlds of 40 solids for each of 2D, 3D, `f32` and `f64`. They hold all four shapes, upright and leaning. `just check` tries a few.
2. A ray meets each shape where its closed form says: to 1e-9 m for a box, a ball and a capsule and to 1e-6 m for a cylinder, in `f64` up to 30 m away. It hits and misses as the closed form does, but for a graze of less than that. The normal points out. Of many solids, the nearest is hit, or the floor.
3. In 2D a solid counts if any part of it stands in the band, 5 cm to 1 m high unless it is set, and then with its whole shadow on the floor. Its shadow reaches as far as `Solid::extent` says in 64 directions, to 1e-9 m. A leaning cylinder's may reach further by 0.5% of its radius, never less.
4. Under a beam that is 1.1 m up, and over a doorstep of 4 cm, a robot with a width gets through in 2D. With a band that takes them in, it does not.
5. A solid that makes no sense, a band that is upside down and a ray without a direction are refused. The world stays as it was.
6. Stored hits and answers come out the same to the last bit in CI on Intel, ARM and Windows, on macOS in the daily run, and by hand in WebAssembly.
7. In a world of 4,000 solids a question takes at most 10 times as long as in one of 40, measured by hand.
8. No public item names a type of parry3d. `just check`, `just oldest` and `just targets` pass, and `targets` builds the crate for the browser.

## Approach

1. **The crate.** `crates/thunderjaw-sim`, not published, with `error.rs`, a README and a row in `ALLOWED_CRATES`. The workspace gets `parry3d-f64` with `enhanced-determinism`, and `just rules` refuses it without. `geom.rs` turns `core`'s shapes and transforms into parry's. It stands parry's cylinder up, which lies along y.
2. **The world.** `world.rs`: `World::new()`, `add(solid) -> Result<SolidId>`, `solid`, `solids`, `band`, `set_band`, and `cast_ray(from, direction, max_range) -> Result<Option<RayHit>>`. Solids sit in parry's tree of boxes. The floor is `SolidId::GROUND`. A ray that starts in a solid hits it at once.
3. **In 3D** (`world/space.rs`). The clearance is parry's distance to a point, or the height above the floor if that is less. A way is free if both ends are and a ray along it meets nothing. How near a way comes to a solid is the least of a convex function, found by golden section (Kiefer, "Sequential minimax search for a maximum", 1953).
4. **In 2D** (`world/plane.rs`). Each solid's shadow is worked out when it is added: a convex polygon of its corners, by Andrew's "Another efficient algorithm for convex hulls in two dimensions" (1979), or a place or a line, each widened by a radius. Distances and first hits are closed forms. A leaning cylinder has no closed form, so its ends become polygons of 32 corners drawn around them. The shadows have a tree of their own.
5. **The last bit.** `tests/same_bits.rs`, as in `core`.
6. **Records.** The sim and repository pages, the decisions, G1, G2, G18, the roadmap and the changelog.

## Commit points

- [x] `feat(sim): add a world that rays can be cast into`: steps 1 and 2
- [x] `feat(sim): answer a map's questions in space`: step 3
- [x] `feat(sim): answer a map's questions in the plane`: step 4
- [x] `test(sim): hold the world's answers to the last bit`: step 5
- [x] `docs: record the simulator's world`: step 6

## Checks

- Lengths in metres, in the world's frame, z up, the floor at z = 0.
- The closed forms in the tests share no code with the crate.
- The flat answers are also held against parry's distance to a panel 20 m tall, to 1e-6 m.
- Rays that graze an edge, run along a side, or start on the floor or inside.
- Deliberate faults in the new code.

## Next step

Finish the branch: `just oldest`, `just package`, the description, the review.

## In progress

Nothing.

## Decisions

- 2026-12-22: the geometry is always in `f64`, and the band is 5 cm to 1 m, in [the decisions](../../decisions/sim.md).
- 2027-01-01: the developer agreed the plan, and with it that a solid in the band counts with its whole shadow. It is one rule, it errs on the safe side, and it is exact for whatever stands upright or is widest within the band. Under a plank that leans on a wall, a robot is kept out from end to end. The alternative was the part within the band alone, about 40 lines more.
- 2027-01-01: why a shadow. The trial code measured a 2D clearance to the solid itself, up and down as well. So a beam 1.1 m up left a clearance of 10 cm, and a doorstep of 4 cm one of 1 cm. A robot 60 cm wide was refused under the one and over the other, though a point got through both.
- 2027-01-01: 2D has code of its own, about 120 lines. Through parry, a way past a post took 842 ns and a first hit 7,055 ns, against 26 ns for the distance in closed form.
- 2027-01-01: a world was tried outside the repository, as planned here. The kit found nothing in 4,000 runs. `f32` and `f64` gave the same bits on Intel and in WebAssembly. Rays were off by 2.3e-11 m at most, and by 6.3e-7 m for a cylinder. Among 40 solids a ray took 0.7 µs, and among 4,000 it took 1.7 µs (Intel Xeon, 2.3 GHz).
- 2027-01-01: `SolidId` stays in `sim` until dynamics needs it (0.6.0), and then moves to `core`.
- 2027-01-01: on Rust 1.89, `wide` has to stay at 1.7 and `ordered-float` at 5.4. Cargo picks them by itself, since the workspace names its oldest Rust.

- 2027-01-01: criterion 7 by hand, on an Intel Xeon at 2.3 GHz with worlds of equal density: a ray took 0.57 µs among 40 solids and 1.69 µs among 4,000, and no question took more than 4.1 times as long.
- 2027-01-01: 46 faults were planted in the new code, one at a time. The tests caught 40 at once, and five more after they were widened. The sixth is that a world's debug text leaves out its band, which no test reads.

## Tried and dropped

- Parry's `query::distance` between two boxes, for a way in 2D: with both upright it was wrong by more than a millimetre in 248 of 4,000 pairs, by 1.77 m at the worst. Its `contact` was right in all of them, which phase 3 needs.
- Parry's distance between a line and a round shape, for widths in 3D: off by up to 1.1e-5 m. Golden section was off by 1.8e-15 m.
- Flat boxes in the tree of shadows: without a height they have no volume, by which parry sorts them, so a question among 4,000 solids took 25 µs. With a height of 1 m it took 0.6 µs.

## Open questions

None.
