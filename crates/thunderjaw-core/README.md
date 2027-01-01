# thunderjaw-core

The shared types that every crate of
[Thunderjaw](https://github.com/OllieKampo/thunderjaw), a robotics stack
written from scratch in Rust, builds on: transforms, named frames, time,
seeded noise, the data that robots and sensors give, the questions that
planners ask about free space, with a test for maps that answer them, and
simple shapes. Types only, no algorithms.

> **Status: early.** The types will still change in 0.2.0 and 0.3.0. To use
> more than the types, depend on
> [`thunderjaw`](https://crates.io/crates/thunderjaw), which passes this
> crate on and gains the others from 0.4.0.

```sh
cargo add thunderjaw-core
```

```rust
use std::f64::consts::FRAC_PI_2;
use thunderjaw_core::{FrameId, FrameTree, Point3, Rotation, Transform3, Vector3, nalgebra};

fn main() -> thunderjaw_core::Result<()> {
    // A rover 2 m along x that faces left, with a lidar 0.5 m ahead of its
    // middle and 0.3 m up, and a camera 0.2 m below the lidar. The order of
    // the angles is roll, pitch, yaw.
    let facing_left = Rotation::from_euler_angles(0.0, 0.0, FRAC_PI_2);
    let world_to_rover = Transform3::new(facing_left, Vector3::new(2.0, 0.0, 0.0));
    let rover_to_lidar = Transform3::from_translation(0.5, 0.0, 0.3);
    let rover_to_camera = Transform3::from_translation(0.5, 0.0, 0.1);

    let mut frames = FrameTree::new();
    let rover = frames.add(FrameId::WORLD, "rover", world_to_rover)?;
    let lidar = frames.add(rover, "rover/lidar", rover_to_lidar)?;
    let camera = frames.add(rover, "rover/camera", rover_to_camera)?;

    // Where is what the lidar sees 4 m ahead of it, in the world and for the
    // camera?
    let seen = Point3::new(4.0, 0.0, 0.0);
    let in_the_world = frames.between(FrameId::WORLD, lidar)?.to_parent(seen);
    let for_the_camera = frames.between(camera, lidar)?.to_parent(seen);
    // They are nalgebra's types, and nalgebra comes along.
    let off = nalgebra::distance(&in_the_world, &Point3::new(2.0, 4.5, 0.3));
    assert!(off < 1e-12);
    let off = nalgebra::distance(&for_the_camera, &Point3::new(4.0, 0.0, 0.2));
    assert!(off < 1e-12);

    // Everything runs in f32 as well.
    let single: FrameTree<f32> = frames.cast();
    let in_the_world = single
        .between(FrameId::WORLD, lidar)?
        .to_parent(seen.cast());
    let off = nalgebra::distance(&in_the_world, &Point3::new(2.0, 4.5, 0.3));
    assert!(off < 1e-6);
    Ok(())
}
```

It needs Rust 1.89 or later. It builds `no_std` when the `std` feature is
off, and without an allocator when `alloc` is off too. The `serde` feature
reads and writes its types.

Units, axes and the order of numbers are the same everywhere, and
[the conventions](https://github.com/OllieKampo/thunderjaw/blob/main/docs/conventions.md)
list them. You may use the crate under the MIT licence or Apache 2.0,
whichever you prefer.
