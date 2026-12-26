# Plan: `claude/project-thread-r7y894`

**Status:** Agreed 2026-12-26

**Part of:** phase 1 of the [core crate's roadmap](../../roadmaps/core.md), for G7 and G9 of [0.1.0](../../milestones/0.1.md)

## Objective

`thunderjaw-core` gets the number type that every crate is generic over, the names of its vectors and matrices, and its angle helpers. The branch also sets two rules that every later crate inherits: one maths library on every system, and an oldest Rust version that CI tests.

## Scope

- **In:** `Float`, the names over nalgebra and nalgebra itself, `GRAVITY`, `wrap_angle`, `angle_between` and `Angles`. The nalgebra dependency, the Clippy rule against platform maths, a check that nalgebra's fast kernels stay off, `just oldest` and its CI job.
- **Out:** transforms (phase 2). The `serde` feature, which comes with the first type worth storing (phase 2). The error type, since nothing here can fail (phase 3). Running the tests in WebAssembly (0.2.0).

## Acceptance criteria

1. `just check` passes, and `just oldest` runs the workspace's tests on Rust 1.89. CI runs both.
2. Only `f32` and `f64` implement `Float`. A doctest shows that another type cannot.
3. `wrap_angle` stays within (-π, π] for the six numbers on each side of every odd multiple of π up to 1,000 turns, in both types. The trial code fails this: in `f32`, -53.407074 gives 3.141594, which is over π.
4. `wrap_angle` of an angle plus up to 1,000 whole turns gives the angle back, within the rounding of the sum.
5. `Angles` wraps the places it names and no other. A place past 63 is refused when compiling, if the list is a constant.
6. A sweep of the maths functions gives the stored bits in `f32` and `f64` on Linux, macOS and Windows.
7. `just lint` fails on `sin` of a plain `f64`. `just rules` fails when a build turns on nalgebra's `std`.
8. `just targets` still builds the crate for the Cortex-M4F and the browser.

## Approach

1. **Oldest Rust version.** `rust-version` in the root `Cargo.toml`, taken by the crate. `tools/rules.py` refuses a crate that does not take it. `tools/oldest.py` reads it and runs the workspace's tests with that toolchain; `just oldest` calls it, and CI gets a job on Linux. It stays out of `just check`, which would otherwise build everything twice. `AGENTS.md` gets a row for it. That file is one word under its limit, so another line gets shorter.
2. **One maths library.** nalgebra 0.35 as a workspace dependency, without default features and with `libm-force`; core's `alloc` feature turns on nalgebra's. A root `clippy.toml` lists the 26 methods of `f32` and of `f64` whose precision Rust leaves open, from `exp` to `powi`. `tools/rules.py` reads `cargo metadata` with every feature on, and fails if nalgebra has `std`. It is tested on a small made-up answer.
3. **Numbers.** `src/math.rs`: `Float` as on the [core page](../../../docs/core.md#numbers-float), sealed by a private trait; the names `Point`, `Vector`, `Matrix`, `Rotation` and their sized forms; `GRAVITY`. `src/lib.rs` passes on nalgebra whole, as `thunderjaw_core::nalgebra`, and the README shows it.
4. **Angles.** `wrap_angle` takes the remainder of the angle and a whole turn, which is never rounded, then moves it by one turn if it is outside. The trial code subtracts a rounded number of turns, and that rounding is what goes wrong. `src/angles.rs`: `Angles`, as tried.
5. **Stored bits.** `tests/same_bits.rs` runs sines, exponentials, powers and rotations over 2,000 numbers, folds the bits of every result into one 64-bit number for each type, and compares it with the stored one. On failure it says what a changed number means.

The crate's README, its docs and the changelog change in the commit that changes what they describe.

## Commit points

- [x] `build: set the oldest Rust version and test it in CI`: step 1
- [x] `build(core): take every maths function from one library`: step 2
- [x] `feat(core): add the number type and the vector names`: step 3
- [x] `feat(core): add the angle helpers`: step 4
- [x] `test(core): hold the maths functions to stored bits`: step 5

## Checks

- Angles are radians in (-π, π], by the conventions page.
- Expected values are closed forms, written as constants, never the platform's own `sin`.
- Every test runs in `f32` and `f64`.
- No benchmark: nothing here runs in a loop of its own yet.

## Next step

All five commit points are done. Finish the branch with the `finish-branch` skill: records, description, review, pull request.

## In progress

Nothing.

## Decisions

- 2026-12-26: the stored bits are one number for each of 33 functions and each type, and not one for each type, so that a failure on a system that is not at hand says which function differs.
- 2026-12-26: `wrap_angle` and `angle_between` are in `src/angles.rs` with `Angles`, and not in `src/math.rs`, so that all about angles is in one file. `Angles` also gets `contains`.
- 2026-12-26: nalgebra is passed on in step 2 and not step 3, since cargo warns about a dependency that nothing uses. The `alloc` feature and `clippy.toml` are as planned.
- 2026-12-26: the developer agreed the plan, and asked for the pull request to be opened once the branch is reviewed.
- 2026-12-26: core passes on nalgebra whole, so that a user has the version our functions take (accepted by the developer, in `decisions/core.md`).
- 2026-12-26: the oldest Rust version is 1.89, raised only when something needed asks for more (accepted by the developer).
- 2026-12-26: the branch keeps the name the session was given, as `AGENTS.md` says.

## Tried and dropped

- `wrap_angle` as the trial code has it. Of 344 million `f32` values up to 100,000, 848 came out over π; of 2.6 million `f64` values beside odd multiples of π, 23,015 did. The remainder left none outside.

## Open questions

- Assumption: the macOS and Windows half of criterion 6 is known only once the pull request is open, because CI runs on pull requests. In a trial, x86-64 (debug and release, Rust 1.89 and 1.101), aarch64 Linux under emulation and WebAssembly gave the same bits.
