# thunderjaw-sim

The simulator of [Thunderjaw](https://github.com/OllieKampo/thunderjaw), a
robotics stack written from scratch in Rust. A run gives the same result on
every platform, to the last bit.

> **Status: being built.** So far it has the world: solids on a flat floor,
> what rays meet in it, and where a robot can go. Robots, sensors and scenario files follow in
> release 0.2.0, and the crate joins crates.io with 0.4.0.

```rust
use thunderjaw_core::{Occupancy, Point2, Point3, Shape, Solid, Transform3, Vector3};
use thunderjaw_sim::World;

fn main() -> thunderjaw_sim::Result<()> {
    let mut world = World::new();
    // A crate with sides of 1 m, turned by half a radian, and a post.
    world.add(Solid::block([1.0, 1.0, 1.0], 4.0, 1.0, 0.5))?;
    let shape = Shape::Cylinder { radius: 0.1, height: 2.0 };
    let at = Transform3::from_translation(3.0, 0.0, 1.0);
    let post = world.add(Solid { shape, at })?;

    // A lidar 30 cm up looks along x.
    let lidar = Point3::new(0.0, 0.0, 0.3);
    let hit = world.cast_ray(&lidar, &Vector3::x(), 10.0)?;
    let hit = hit.expect("the post is there");
    assert_eq!(hit.solid, post);
    assert!((hit.range - 2.9_f64).abs() < 1e-9);

    // A robot 60 cm wide gets past it half a metre beside it, and a planner
    // can ask for that.
    let fits = |y: f64| world.is_sweep_free(&Point2::new(0.0, y), &Point2::new(6.0, y), 0.3);
    assert!(fits(-0.5) && !fits(0.0));
    Ok(())
}
```

Lengths are in metres, z is up and the floor is at z = 0, as
[the conventions](https://github.com/OllieKampo/thunderjaw/blob/main/docs/conventions.md)
have it. The `serde` feature reads and writes what a ray met. You may use the crate under the MIT licence or Apache 2.0,
whichever you prefer.
