<h1 align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/logo/stacked-dark.svg">
    <img src="docs/logo/stacked-light.svg" alt="Thunderjaw, robotics stack" width="340">
  </picture>
</h1>

A robotics stack written from scratch in Rust: estimation, point clouds,
mapping, SLAM, planning, control and a simulator that feeds them, all on
one set of types. A desktop app runs each algorithm as an interactive
simulation, and a Python package offers the same features without
writing Rust.

> **Status: early.** Nothing is released yet. The workspace, the checks
> and the development workflow are in place, and
> [`thunderjaw-core`](crates/thunderjaw-core/), the first crate, is being
> built. The design is in [`docs/`](docs/README.md), and the twelve
> releases that lead to 1.0.0 are in [`planning/`](planning/README.md).
> The [API sketches](docs/sketches/README.md) try the planned API in code,
> and [Views of the app](docs/views.md) draws each view.

## Developing

You need [Rust](https://rustup.rs), [uv](https://docs.astral.sh/uv/) and
[just](https://just.systems). rustup reads the Rust version from
`rust-toolchain.toml`.

```sh
just check    # what CI checks on every system
just oldest   # the tests on the oldest Rust version we support
just status   # the branch, its plan and the open milestones
```

[`AGENTS.md`](AGENTS.md) has the rules for working here, for people and
for AI agents alike. [`CONTRIBUTING.md`](CONTRIBUTING.md) says how to
propose a change, and [`SECURITY.md`](SECURITY.md) how to report a
security problem.

## Licence

Licensed under either of [Apache License 2.0](LICENSE-APACHE) or
[MIT](LICENSE-MIT), at your option. Unless you say otherwise, any
contribution you submit is licensed the same way, with no further terms.
