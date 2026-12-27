# thunderjaw-core

The shared types every [Thunderjaw](../../README.md) crate builds on.
Types only, no algorithms.

> **Status: being built.** It has its number type, its names for
> vectors and matrices, its angle helpers, its transforms, its clock and
> its random generator. The Gaussian, frames and the shared data types
> follow before release 0.1.0, the first to publish the crate.

```rust
use std::f64::consts::FRAC_PI_2;
use thunderjaw_core::{Point3, Rotation, Transform3, Vector3, nalgebra};

// A rover 2 m along x that faces left, with a lidar 0.5 m ahead of its
// middle and 0.3 m up. The order of the angles is roll, pitch, yaw.
let facing_left = Rotation::from_euler_angles(0.0, 0.0, FRAC_PI_2);
let world_to_rover = Transform3::new(facing_left, Vector3::new(2.0, 0.0, 0.0));
let rover_to_lidar = Transform3::from_translation(0.5, 0.0, 0.3);
let world_to_lidar = world_to_rover * rover_to_lidar;

// Where is what the lidar sees 4 m ahead of it?
let seen = world_to_lidar.to_parent(Point3::new(4.0, 0.0, 0.0));
let wanted = Point3::new(2.0, 4.5, 0.3);
// They are nalgebra's types, and nalgebra comes along.
assert!(nalgebra::distance(&seen, &wanted) < 1e-12);

// Everything runs in f32 as well.
let world_to_lidar: Transform3<f32> = world_to_lidar.cast();
let seen = world_to_lidar.to_parent(Point3::new(4.0, 0.0, 0.0));
assert!(nalgebra::distance(&seen, &wanted.cast()) < 1e-6);
```

It needs Rust 1.89 or later. It builds `no_std` when the `std` feature is
off, and without an allocator when `alloc` is off too. The `serde` feature
reads and writes its types.
