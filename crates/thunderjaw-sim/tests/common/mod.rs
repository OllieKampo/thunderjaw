//! Solids and worlds for the tests, at random.

use thunderjaw_core::{Float, Rng, Rotation, Shape, Solid, Transform3, Vector3};
use thunderjaw_sim::World;

/// A number between two others.
pub fn between(rng: &mut Rng, low: f64, high: f64) -> f64 {
    low + (high - low) * rng.uniform::<f64>()
}

/// One of the four shapes, by its number.
pub fn some_shape(rng: &mut Rng, kind: usize) -> Shape<f64> {
    let mut size = |low, high| between(rng, low, high);
    match kind {
        0 => Shape::Box {
            size: Vector3::new(size(0.05, 5.0), size(0.05, 0.6), size(0.05, 2.0)),
        },
        1 => Shape::Sphere {
            radius: size(0.03, 0.8),
        },
        2 => Shape::Cylinder {
            radius: size(0.03, 0.6),
            height: size(0.05, 2.0),
        },
        _ => {
            let radius = size(0.03, 0.4);
            Shape::Capsule {
                radius,
                height: 2.0 * radius + size(0.0, 2.0),
            }
        }
    }
}

/// How a solid is turned: about z alone, or any way.
pub fn some_turn(rng: &mut Rng, leans: bool) -> Rotation<f64> {
    let (roll, pitch) = match leans {
        true => (between(rng, -3.0, 3.0), between(rng, -1.5, 1.5)),
        false => (0.0, 0.0),
    };
    Rotation::from_euler_angles(roll, pitch, between(rng, -3.1, 3.1))
}

/// A world of so many solids on a square floor with a corner at the origin.
/// All four shapes are in it. Half of them lean, and every fifth hangs at
/// some height over the floor, where the others stand on it.
pub fn some_world<T: Float>(seed: u64, count: usize, size: f64) -> World {
    let mut rng = Rng::new(seed).named("world");
    let mut world = World::new();
    for i in 0..count {
        let shape = some_shape(&mut rng, i % 4);
        let rotation = some_turn(&mut rng, i / 4 % 2 == 1);
        let (x, y) = (between(&mut rng, 0.0, size), between(&mut rng, 0.0, size));
        let mut solid = Solid {
            shape,
            at: Transform3::new(rotation, Vector3::new(x, y, 0.0)),
        };
        let over_the_floor = match i % 5 {
            0 => between(&mut rng, 0.0, 1.5),
            _ => 0.0,
        };
        solid.at.translation.z = solid.extent(&Vector3::z()) + over_the_floor;
        world.add(solid.cast::<T>()).expect("it makes sense");
    }
    world
}
