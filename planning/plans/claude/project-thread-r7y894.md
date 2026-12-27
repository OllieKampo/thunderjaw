# Plan: `claude/project-thread-r7y894`

**Status:** Agreed 2026-12-27

**Part of:** phase 7, the last, of the [core crate's roadmap](../../roadmaps/core.md), for G9, G14 and G15 of [0.1.0](../../milestones/0.1.md)

## Objective

`thunderjaw`, the crate that most users will depend on, is added and passes on all that `thunderjaw-core` has. Both crates get what crates.io asks for, and CI packs them on every pull request, so that publishing 0.1.0 is a matter of one command. The release skill says how it is done.

## Scope

- **In:** the umbrella crate, the metadata, licences and READMEs of both, a `just package` that CI runs, the publishing steps of the release skill, and the records.
- **Out:** publishing itself, the version tag and closing the milestone, which are the release's. A feature for each crate (0.4.0). The workflow that publishes from CI: crates.io lets a workflow publish a crate only once a person has published it, so it comes with 0.2.0.

## Acceptance criteria

1. A program outside the repository that depends on `thunderjaw` alone, built from the packed files, places a robot's sensor in the world, in `f32` and in `f64`.
2. `thunderjaw` has the features `std`, `alloc` and `serde`, each of which turns on the one of `core`. Without them it builds for the Cortex-M4F, as `core` does.
3. `cargo publish --workspace --dry-run` passes in CI, as `just package`. Both packages hold their README, both licences, keywords and categories, and nothing that is read from outside the package.
4. The tests that are in the packed `thunderjaw-core` pass where it is unpacked.
5. Each README reads as it should on crates.io: what the crate is for, how to add it, an example that the tests run, that the types will still change in 0.2.0 and 0.3.0, and the oldest Rust version. Its links work from there.
6. `just rules` refuses an umbrella that asks for another version of `core` than the workspace's.
7. The release skill says who publishes, from where, in which order, how to check it, and what to do if it stops half way or the release is broken.
8. `just check` and `just oldest` pass.

## Approach

1. **Umbrella.** `crates/thunderjaw/`: `src/lib.rs` is `no_std` and has `#[doc(inline)] pub use thunderjaw_core::*`. In `core`, `pub use nalgebra` gets `#[doc(no_inline)]`. `core` joins `[workspace.dependencies]` with its path and version. `tests/alone.rs` uses `thunderjaw` only. `tools/rules.py` gets the crate's row in `ALLOWED_CRATES` and the check of criterion 6. `just targets` builds it too.
2. **Packaging.** For both crates: copies of the licences, `keywords`, `categories`, and `all-features` for docs.rs. `core` loses `publish = false` and leaves `tests/conventions.rs` out. Links in the READMEs become whole addresses. `just package`, and a CI job for it.
3. **Release skill.** `.claude/skills/release/publishing.md`, which the skill points to: check out the merged release, `just package`, the developer publishes from their own computer, look at it as a user would, then tag. The skill's step on versions names both places.
4. **Records.** The umbrella's page, the repository page, the root README, the changelog, one decision. G9, G14, G15 and G6 Done, the roadmap Done, and a goal for 0.2.0: later releases are published from CI by trusted publishing.

## Commit points

- [x] `feat(umbrella): add the umbrella crate`: step 1
- [x] `build: pack both crates for crates.io in CI`: step 2
- [x] `docs: say how a release is published`: steps 3 and 4

## Checks

- A program in a folder of its own, with both crates patched to the packed files.
- `cargo test` in the unpacked `thunderjaw-core`.
- `cargo package --workspace --list`, read line by line.
- A tool test for the new rule, with the right version, another, and none.
- The categories, against those that crates.io has.
- The docs of the umbrella, looked at.

## Next step

Try both packages as a user would, then the `finish-branch` skill.

## In progress

Nothing.

## Decisions

- 2026-12-26: both crates are published from 0.1.0, in [the decisions](../../decisions/project.md).
- 2026-12-27: the developer agreed the plan.
- 2026-12-27: the first publish is by hand and from the developer's computer, for crates.io allows no other ([RFC 3691](https://rust-lang.github.io/rfcs/3691-trusted-publishing-cratesio.html)), and a token never enters a cloud session.
- 2026-12-27: the tag comes after the publish. A version on crates.io can never be replaced, but a fault that crates.io finds before the upload can still be mended before the tag.
- 2026-12-27: tried with a copy of the repository. Packing and building both takes 11 s. `core` is 118 KiB. `tests/conventions.rs` is the only test that fails once unpacked. Without `no_inline`, the umbrella's docs hold 49 MB of nalgebra's.
- 2026-12-27: `just package` is a job of its own in CI and no part of `just check`, for it needs the network and a clean checkout.
- 2026-12-27: the umbrella asks for `core` as `0.1.0` and not `=0.1.0`, so that a program can use both and take a fix of one.

## Tried and dropped

Nothing.

## Open questions

- Assumption: both crates get the keywords `robotics`, `transform`, `pose`, `random` and `no-std`, and the categories `science::robotics`, `mathematics` and `no-std`. The umbrella's say what it has now, and change in 0.4.0.
- Assumption: publishing from CI becomes a goal of 0.2.0.
