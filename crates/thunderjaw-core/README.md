# thunderjaw-core

The shared types every [Thunderjaw](../../README.md) crate builds on.
Types only, no algorithms.

> **Status: being built.** It has its number type, its names for
> vectors and matrices, and its angle helpers. Transforms, time, noise,
> frames and the shared data types follow before release 0.1.0, the first
> to publish the crate.

```rust
use thunderjaw_core::{Float, Point2, Vector2, nalgebra};

/// Where something is after going this way for this many seconds.
fn moved<T: Float>(from: Point2<T>, velocity: Vector2<T>, seconds: T) -> Point2<T> {
    from + velocity * seconds
}

// The same code runs in f64 and in f32.
let there = moved(Point2::new(1.0, 0.0), Vector2::new(0.0, 0.5), 4.0);
assert_eq!(there, Point2::new(1.0, 2.0));
let there = moved(Point2::new(1.0_f32, 0.0), Vector2::new(0.0, 0.5), 4.0);
assert_eq!(there, Point2::new(1.0_f32, 2.0));

// They are nalgebra's types, and nalgebra comes along.
assert_eq!(nalgebra::distance(&there, &Point2::origin()), 5.0_f32.sqrt());
```

It needs Rust 1.89 or later. It builds `no_std` when the `std` feature is
off, and without an allocator when `alloc` is off too.
