# ![Thunderjaw, robotics stack](docs/logo/banner.svg)

A robotics stack written from scratch in Rust: estimation, point clouds,
mapping, SLAM, planning, control and a simulator that feeds them, all on
one set of types. A desktop app will run each algorithm as an interactive
simulation, and a Python package will offer the same features without
writing Rust.

> **Status: early.** The first release, [0.1.0](changelogs/0.1.md), has the
> types that all of Thunderjaw shares:
> [`thunderjaw-core`](crates/thunderjaw-core/) holds them, and
> [`thunderjaw`](crates/thunderjaw/) passes them on. They will still change
> in 0.2.0 and 0.3.0. The design is in [`docs/`](docs/README.md), and the
> twelve releases that lead to 1.0.0 are in
> [`planning/`](planning/README.md).
> The [API sketches](docs/sketches/README.md) try the planned API in code,
> and [Views of the app](docs/views.md) draws each view.

## Developing

You need [Rust](https://rustup.rs), [uv](https://docs.astral.sh/uv/) and
[just](https://just.systems). rustup reads the Rust version from
`rust-toolchain.toml`. The app and `just wasm` also need
[Node](https://nodejs.org) 22.18 or newer, and the app WebKitGTK on Linux.
Each says how to get what is missing.

```sh
just check    # what CI checks on every system
just oldest   # the tests on the oldest Rust version we support
just wasm     # the tests in WebAssembly, as a browser runs it
just package  # pack the crates for crates.io, and publish nothing
just run scenarios/route.toml  # drive a robot without a window: pass or fail
just app scenarios/route.toml  # watch the same in the app's window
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
