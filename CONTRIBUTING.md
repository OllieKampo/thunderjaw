# Contributing

Thank you for looking. Thunderjaw is early and is built in the open, to a
design that is written ahead of the code. The most useful first step is
usually an issue, not a pull request.

- **Found a bug?** Open a
  [bug report](https://github.com/OllieKampo/thunderjaw/issues/new?template=bug.yml)
  with the smallest example that shows it.
- **Want something added or changed?** Open an
  [issue](https://github.com/OllieKampo/thunderjaw/issues/new) that says
  what you want to do with it. [`planning/README.md`](planning/README.md)
  says what is being built, in order.

## Making a change

1. Install [Rust](https://rustup.rs), [uv](https://docs.astral.sh/uv/) and
   [just](https://just.systems). rustup reads the Rust version from
   `rust-toolchain.toml`.
2. Branch from `main` as `<type>/<short-name>`, such as `fix/frame-lookup`.
3. Make the change, with a test. [`AGENTS.md`](AGENTS.md) lists the rules
   the code follows, and [`crates/AGENTS.md`](crates/AGENTS.md) those for
   a crate. They are the same for people and for AI agents.
4. Run `just check`. CI runs the same checks. It also runs the tests on the
   oldest Rust version we support, `just oldest`, and in WebAssembly,
   `just wasm`, and packs the crates as crates.io would get them,
   `just package`.
5. Open a pull request titled `<type>(<crate>): <summary>`, such as
   `fix(core): keep the frame tree's root when a frame is removed`. Pull
   requests are merged with a merge commit and are not squashed, so
   every commit lands on `main` as it is. Give each one a subject of
   the same form.

A change that users would notice needs a line in the open release's file
in [`changelogs/`](changelogs/), starting with the crate's name.

Using an AI agent? The repository is set up for it: the agent reads
`AGENTS.md`, and the procedures it needs are short files in
`.claude/skills/`.

Unless you say otherwise, any contribution you submit is licensed as the
project is, under MIT OR Apache-2.0, with no further terms.
