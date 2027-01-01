# Working on a crate

Every crate under `crates/` has the same shape, so that someone who knows
one can find their way in the next.

## Layout

- `src/lib.rs`: the crate's docs, its feature gates and a re-export of
  every public type, so users never write a deep module path.
- `src/error.rs`: the crate's one `Error` enum and its `Result<T>` alias.
- One module for each algorithm or concept.
- `README.md`: what the crate does, with one runnable example.
- `examples/`: one small program for each headline feature.
- `tests/`: integration tests, which run a simulator scenario from a
  fixed seed and check a number.
- `benches/`: benchmarks for the hot paths.

## Rules

- A type that crosses a crate boundary lives in `thunderjaw-core`.
- Which Thunderjaw crates a crate may use is the design's dependency
  table, and `ALLOWED_CRATES` in `tools/rules.py` enforces it. A new crate
  adds its row there. An algorithm crate uses the simulator only in its
  tests and examples.
- Every crate takes its version and its lints from the workspace.
- Every crate is generic over `f32` and `f64`. Test each formula in both:
  a formula that is exact in `f64` can lose every digit in `f32`, and a
  small-angle formula needs a form that stays exact near zero.
- `std` is a default feature in the crates that build `no_std`, and
  `serde` is an optional feature in every crate but those that read and
  write files themselves, such as `sim`. Any other feature is listed in
  the crate's design page.
- An error says what was received and what is valid. A value that is not
  finite, a step back in time or a matrix that lost its form is an error
  that leaves the state as it was, never a silent fallback.
- Unit tests beside the code check the mathematics against closed-form
  answers. A test that needs random numbers takes them from a fixed seed.
- Each algorithm's module doc names the paper or textbook it follows and
  states its assumptions. Open the reference and check its authors, title,
  year and the section behind the claim before citing it.
- Frames, units and numbers follow the
  [conventions](../docs/conventions.md). Say in the doc comment which
  frame a value is in and what its unit is, wherever the type does not.
- No allocation in a loop that runs every step, every node or every
  point, where the crate's design says it must not.
