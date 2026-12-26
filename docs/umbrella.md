# thunderjaw, the umbrella crate

## Modules

The umbrella holds no code of its own. Each crate is re-exported as a module behind a feature of the same name.

```rust
// thunderjaw/src/lib.rs
pub use thunderjaw_core::*; // shared types at the root

#[cfg(feature = "filters")]
pub use thunderjaw_filters as filters;

#[cfg(feature = "planning")]
pub use thunderjaw_planning as planning;

// ...one block per crate
```

The default features are the eight algorithm crates. `sim`, `dynamics`, `gym`, `link` and `lab` are opt-in, and `full` turns everything on.

**Decided (26 December 2026).** The umbrella is published from 0.1.0 and only passes on what `core` has until 0.4.0, when the features arrive with the crates behind them.
