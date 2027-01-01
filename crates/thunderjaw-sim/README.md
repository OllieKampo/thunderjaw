# thunderjaw-sim

The simulator of [Thunderjaw](https://github.com/OllieKampo/thunderjaw), a
robotics stack written from scratch in Rust. A run gives the same result on
every platform, to the last bit.

> **Status: being built.** So far it has the world, which is solids on a flat
> floor, three kinds of robot on wheels, the clock that moves them, and four
> sensors: wheel odometry, an IMU, a GPS and a flat lidar. Scenario files
> follow in release 0.2.0, and the crate joins crates.io with 0.4.0.

```rust
use thunderjaw_core::{Action, Duration, Occupancy, Point2, Solid, Transform2, VelocityCommand};
use thunderjaw_sim::{DiffDrive, Kinematic, Simulation, World};

fn main() -> thunderjaw_sim::Result<()> {
    // A crate with sides of 1 m, and a robot 40 cm long that faces it.
    let mut world = World::new();
    let obstacle = world.add(Solid::block([1.0, 1.0, 1.0], 4.0, 0.0, 0.0))?;
    let body = Solid::block([0.4, 0.3, 0.2], 0.0, 0.0, 0.0);
    let rover = Kinematic::new(DiffDrive::default(), body, Transform2::identity())?;

    let mut simulation = Simulation::new(world, Duration::from_millis(2), 1)?;
    let rover = simulation.add_robot("rover", rover)?;

    // It is to go ahead at 1 m/s, and runs into the crate.
    let ahead = VelocityCommand { forward: 1.0, ..Default::default() };
    simulation.send(rover, Action::Velocity(ahead))?;
    let collision = loop {
        if let Some(collision) = simulation.step()?.collisions.first() {
            break *collision;
        }
    };
    assert_eq!(collision.touch.solid, obstacle);
    assert!((collision.touch.point.x - 3.5_f64).abs() < 1e-9);

    // A planner can ask the same world where a robot 60 cm wide fits past it.
    let fits = |y: f64| {
        let (from, to) = (Point2::new(0.0, y), Point2::new(6.0, y));
        simulation.world().is_sweep_free(&from, &to, 0.3)
    };
    assert!(fits(0.9) && !fits(0.7));
    Ok(())
}
```

Lengths are in metres, z is up and the floor is at z = 0, as
[the conventions](https://github.com/OllieKampo/thunderjaw/blob/main/docs/conventions.md)
have it. The `serde` feature reads and writes what rays and robots met, where
robots are and the settings of their drives and sensors. You may use the crate under the
MIT licence or Apache 2.0, whichever you prefer.
