# Roadmap: the core crate

**Status:** Done

**Goal:** G7 to G12, G14 and G15 of [0.1.0](../milestones/0.1.md), and its gate

`thunderjaw-core` gets the types that every other crate is built on, and is made ready for crates.io. It takes seven branches because each part stands on the one before it, and each needs its own tests in `f32` and `f64`.

## Scope

- **In:** every type and trait on the [core page](../../docs/core.md) that names no later release, each with its `cast`, its optional `serde` support and a build without the standard library. The [conventions](../../docs/conventions.md) that these types can break, each with a test. The umbrella crate, and all that publishing needs.
- **Out:**
  - Types that name a later release: `Command` (0.2.0), `RangeBearing` (0.3.0), `Grid` (0.4.0), `FootContacts` (0.6.0), `Telemetry` and what robots share (0.11.0).
  - The comparison of whole runs across platforms, wasm32 included, which is 0.2.0's.
  - The Python bindings, which start in 0.5.0.
  - The app shell, which is 0.2.0's.
  - Publishing itself, which the release does.

The trial code in `sketches/crates/thunderjaw-core` has tried these shapes. Each branch takes from it what holds, and adds the docs, the errors and the tests that a published crate needs.

## Phases

| Phase | Done when | Branch | PR | Status |
| --- | --- | --- | --- | --- |
| 1. Numbers: `Float`, the vector names, angles, gravity, and the rules that every later crate inherits (one maths library, the oldest Rust version) | The angle helpers pass their tests in `f32` and `f64`. Results of the maths functions, stored as bits, come out the same on Linux, macOS and Windows. Clippy refuses `sin` on a plain `f64`. CI builds and tests the crate on the oldest Rust version. | `claude/project-thread-r7y894` | [#4](https://github.com/OllieKampo/thunderjaw/pull/4) | Done |
| 2. Transforms: `Transform2`, `Transform3`, their twists, and the steps between a pose and a small motion | Each formula meets its closed-form answer in `f32` and `f64`, within a tolerance the plan sets. A motion comes back from `exp` and `log` for turns from zero to just under half a turn. The planar and the spatial transform agree on a flat floor. | `claude/project-thread-r7y894` | [#5](https://github.com/OllieKampo/thunderjaw/pull/5) | Done |
| 3. Time and noise: `Time`, `Duration`, `Rng`, `Gaussian` | A million steps of 2 ms land on exactly 2,000 s. A seed gives the stored draws on all three systems, and a child generator gives the same draws however many its parent has made. Samples have the mean and covariance asked for. | `claude/project-thread-r7y894` | [#7](https://github.com/OllieKampo/thunderjaw/pull/7) | Done |
| 4. Frames: `FrameId`, `Stamped`, `Framed`, `FrameTree` | The tree gives the transform between any two of a robot's frames as multiplying by hand does. A chain that does not meet, an unknown frame, a frame placed twice and two names with one id are refused, and leave the tree as it was. | `claude/project-thread-r7y894` | [#8](https://github.com/OllieKampo/thunderjaw/pull/8) | Done |
| 5. Shared data: motion, sensing and joints | Every such type on the core page exists, builds without the standard library (and without an allocator if it holds no list), and comes back unchanged from `cast` and `serde`. | `claude/project-thread-r7y894` | [#9](https://github.com/OllieKampo/thunderjaw/pull/9) | Done |
| 6. Free space and shapes: `Occupancy`, `Shape`, `Solid` | On a world with known answers, each query's default gives them, and a map that wraps another answers as the map does. Every row of the conventions page that core can break has a test. | `claude/project-thread-r7y894` | [#11](https://github.com/OllieKampo/thunderjaw/pull/11) | Done |
| 7. Ready to publish: the umbrella crate, READMEs, metadata, the release skill's publishing steps | A program that depends on `thunderjaw` alone places a robot's sensor in the world. `cargo publish --workspace --dry-run` passes in CI. | `claude/project-thread-r7y894` | [#14](https://github.com/OllieKampo/thunderjaw/pull/14) | Done |

Two parts are less certain than the rest, so they come early. That one maths library gives the same bits on every system is a claim until CI has shown it, and every later crate relies on it: phase 1. The small-angle formulas lose digits in `f32` without a word: phase 2.

Phase 3 needs only phase 1, so it can be built beside phase 2. Phase 4 needs both. Phase 3 also settled how the random draws are made from ChaCha8. It moved here from [0.2.0](../milestones/0.2.md)'s list, because 0.1.0 publishes the generator, and changing it later would change what every seed means.
