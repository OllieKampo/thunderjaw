# thunderjaw, the umbrella crate

Release 0.1.0, with `core` alone. The other crates join from 0.4.0.

## Modules

The umbrella holds no code of its own. Each crate is re-exported as a module behind a feature of the same name.

```rust
// thunderjaw/src/lib.rs
pub use thunderjaw_core::*; // shared types at the root

// From 0.4.0:
#[cfg(feature = "filters")]
pub use thunderjaw_filters as filters;

#[cfg(feature = "planning")]
pub use thunderjaw_planning as planning;

// ...one block per crate
```

From 0.4.0 the default features are the eight algorithm crates. `sim`, `dynamics`, `gym`, `link` and `lab` are opt-in, and `full` turns everything on.

**Decided (26 December 2026).** The umbrella is published from 0.1.0 and only passes on what `core` has until 0.4.0, when the features arrive with the crates behind them.

- **What it has now.** All of `thunderjaw-core`, nalgebra included, and its three features under the same names: `std` and `alloc`, which are on by default, and `serde`. A crate that joins gets each feature of the umbrella passed on to it.
- **Versions.** The umbrella asks for each crate at its own version or a later fix of it, so a program can use the umbrella and a single crate side by side. `just rules` holds the number to the workspace's.
- **Its docs.** Each item of `core` is shown as the umbrella's own, but nalgebra's are only linked, for they would be 49 MB. An example that names `thunderjaw_core` works with `thunderjaw` in its place.
