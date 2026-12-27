# Plan: `claude/project-thread-r7y894`

**Status:** Agreed 2026-12-27

**Part of:** phase 4 of the [core crate's roadmap](../../roadmaps/core.md), for G7 and G10 of [0.1.0](../../milestones/0.1.md)

## Objective

`thunderjaw-core` gets names for frames, values that say when and where they were measured, and a tree that gives the step between any two frames of a robot. This is what 0.1.0 promises its users: name a robot's frames, then ask where any one is from any other.

## Scope

- **In:** `FrameId`, `Stamped`, `Framed` and `FrameTree`, with the names of [sketch 1](../../../docs/sketches/01-core-types.md) and the interface [decided on 26 December](../../decisions/core.md), each with `serde`. Their errors.
- **Out:** a history of past poses, as decided. Taking a frame out of the tree, or hanging it elsewhere. Moving a `Stamped` value to another frame in one call. A check that names follow `robot/sensor`. The other shared data (phase 5).

## Acceptance criteria

1. In random trees of 40 frames, the step between any two is what the product of their 4 by 4 matrices gives, within 16 roundings for each frame on the way, in `f32` and `f64`.
2. The step between two frames of one robot is the same to the last bit wherever the robot is. In the trial code it goes by the world, and in `f32` two sensors of a robot 100 km out come out 5 cm wrong.
3. From a parent to its child, the tree gives exactly the transform it was given.
4. Each of these is refused with an error of its own, and leaves the tree as it was: a parent or a frame that is not there, a frame placed twice, two names with one number, moving `world`, and a transform with NaN or infinity.
5. `FrameId::named` gives the FNV-1a hash of RFC 9923, also at compile time, and `world` has the same number everywhere.
6. `Framed` chains two transforms that meet and refuses two that do not, in the plane and in space. The inverse swaps its frames.
7. A stored tree comes back to the last bit. A file with a missing parent, a frame listed twice, a loop or a NaN is refused, and the message names the frame. In the trial code a loop would hang the program.
8. The README's example names a robot's frames and asks for the step between two.
9. `just check`, `just oldest` and `just targets` pass. Without an allocator there is all but the tree.

## Approach

1. **Names.** `src/frame.rs`: `FrameId` is a `u32`, FNV-1a by section 2 of RFC 9923. `WORLD`, `named`, `as_u32`. Four errors in `src/error.rs` say what was received and what is valid.
2. **Values with a frame.** `Stamped<V>` has `time`, `frame` and `value`, and `map`, which changes the value and keeps the rest. `Framed<X>` has `parent`, `child` and `transform`, with `then`, `map` and `inverse`. Both are plain data. `map(|x| x.cast())` is their `cast`.
3. **The tree.** `src/frame/tree.rs`, with `alloc`.
   - The frames are in a list in the order they were added, `world` first, so a parent always stands before its children. An ordered map gives a frame's place in the list.
   - `between(parent, child)` starts at both. The one further down the list goes to its parent, until they meet at the nearest frame that both hang from. Nothing above that takes part, which gives criterion 2.
   - `add(parent, name, at)` returns the new frame's id. `set(frame, at)` moves one. Both check first and change afterwards.
   - `iter` gives parent, name and transform, in the order of `add`'s arguments, parents first. `cast` gives the tree in the other type.
4. **Stored.** `src/frame/stored.rs`: a tree is a list of frames, each with its parent's name, its own and `parent_to_child`. Reading adds them one by one, so it refuses what `add` does. A `FrameId` is its number.
5. **Records.** The core page, the conventions page's test for "chains read left to right", the README, the changelog, G7 and G10.

## Commit points

- [ ] `feat(core): name frames, and stamp values with them`: steps 1 and 2
- [ ] `feat(core): add the frame tree`: step 3
- [ ] `feat(core): read and write frames`: step 4
- [ ] `docs: record the core crate's frames`: step 5

## Checks

- Reference values: FNV-1a of `world`, `a` and `foobar`, worked out by a few lines of Python from the RFC's text. A rover with a lidar and a camera whose places are plain by eye.
- The matrices of criterion 1 are multiplied in `f64` and inverted by hand, not by `Transform3`.
- Two names a user could pick that do share a number: `rover17/front_right_foot` and `rover1116/rear_right_calf`.
- Every test with numbers runs in `f32` and `f64`. A row for the tree in `tests/same_bits.rs`.

## Next step

The first commit point: `src/frame.rs` with `FrameId`, `Stamped` and `Framed`, and their errors.

## In progress

Nothing.

## Decisions

- 2026-12-27: by the nearest common frame and not by the world. In a trial on 10,000 robots, the step between two sensors was off by up to 5e-7 m in `f32` at any distance. By the world it was 6e-6 m at 10 m, 4e-4 m at 1 km and 4.6e-2 m at 100 km.
- 2026-12-27: a list with an ordered map beside it. On an Intel Xeon at 2.8 GHz the step between two sensors of a robot takes 56 ns in a tree of 57 frames, where the trial code's map of parents takes 112. With 2,801 frames it is 69 ns against 137.
- 2026-12-27: a frame's number stays at 32 bits, as in the trial code. Of 30,000 names like `rover12/lidar`, in four spellings, no two shared a number, and chance gives one such pair in 10% of sets that size. With 100 names it is one in a million. The tree refuses such a pair. 64 bits would make it all but impossible, but TOML cannot hold every such number, nor JavaScript.
- 2026-12-27: `add`, `set` and `iter` refuse nothing about how a name is spelled. The convention is for readers, and a model file may name its links otherwise.

## Tried and dropped

- Looking a frame up by going through the list: faster up to some 50 frames, 13 times slower at 2,801.

## Open questions

- Assumption: an error says a frame's number and not its name, because `Error` must work without an allocator, and a number cannot be turned back. Whoever made the call has the name at hand. Only reading a file, where nobody has, names the frame.
- Assumption: a frame stays in the tree for good. Taking one out can be added later without breaking anyone.
