# thunderjaw

A robotics stack written from scratch in Rust. This is the crate to depend
on: it passes on the others, all at one version.

> **Status: early.** So far it has the types that all of Thunderjaw shares,
> those of [`thunderjaw-core`](https://crates.io/crates/thunderjaw-core):
> transforms, named frames, time, seeded noise and the data of robots and
> sensors. They will still change in 0.2.0 and 0.3.0. Filters, planning and
> control arrive with 0.4.0. The
> [plan](https://github.com/OllieKampo/thunderjaw/blob/main/planning/README.md)
> says what comes when.

```sh
cargo add thunderjaw
```

```rust
use thunderjaw::{FrameId, FrameTree, Point3, Transform3, nalgebra};

fn main() -> thunderjaw::Result<()> {
    // A rover 2 m along x, with a lidar 0.5 m ahead of its middle and 0.3 m
    // up.
    let world_to_rover = Transform3::from_translation(2.0, 0.0, 0.0);
    let rover_to_lidar = Transform3::from_translation(0.5, 0.0, 0.3);

    let mut frames = FrameTree::new();
    let rover = frames.add(FrameId::WORLD, "rover", world_to_rover)?;
    let lidar = frames.add(rover, "rover/lidar", rover_to_lidar)?;

    // Where is what the lidar sees 4 m ahead of it?
    let seen = Point3::new(4.0, 0.0, 0.0);
    let in_the_world = frames.between(FrameId::WORLD, lidar)?.to_parent(seen);
    let off = nalgebra::distance(&in_the_world, &Point3::new(6.5, 0.0, 0.3));
    assert!(off < 1e-12);
    Ok(())
}
```

Every type works in `f64` and `f32`, and gives the same numbers on every
platform.

| Feature | On unless you turn it off | What it does |
| --- | --- | --- |
| `std` | Yes | Uses the standard library |
| `alloc` | Yes | Has the types that hold lists, such as `FrameTree` and `PointCloud` |
| `serde` | No | Reads and writes the types that hold data |

It needs Rust 1.89 or later. The code and the design are in
[the repository](https://github.com/OllieKampo/thunderjaw). You may use it
under the MIT licence or Apache 2.0, whichever you prefer.
