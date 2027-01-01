//! The world holds to the rules of a map, as the test kit of `core` tries
//! them.

mod common;

use common::some_world;
use thunderjaw_core::{Float, OccupancyCheck, Point3};

/// Tries many worlds in space, from just under the floor to over the highest
/// solid.
fn in_space<T: Float>(worlds: std::ops::Range<u64>, count: usize, size: f64, tries: usize) {
    for seed in worlds {
        let world = some_world::<T>(seed, count, size);
        let low = Point3::new(T::zero(), T::zero(), T::lit(-0.2));
        let high = Point3::new(T::lit(size), T::lit(size), T::lit(3.5));
        let check = OccupancyCheck {
            seed,
            tries,
            ..OccupancyCheck::new(low, high)
        };
        let report = check.run(&world);
        assert!(report.broken.is_empty(), "world {seed}: {report}");
        assert!(report.free > tries / 2 && report.blocked > tries / 50);
    }
}

#[test]
fn the_world_holds_to_the_rules_of_a_map() {
    // Few worlds, for a debug build is slow.
    std::thread::scope(|scope| {
        scope.spawn(|| in_space::<f32>(0..3, 20, 10.0, 300));
        scope.spawn(|| in_space::<f64>(0..3, 20, 10.0, 300));
    });
}

#[test]
#[ignore = "takes half a minute with --release and far longer without"]
fn thousands_of_worlds_hold_to_the_rules_of_a_map() {
    std::thread::scope(|scope| {
        for half in [0..500, 500..1000] {
            let same = half.clone();
            scope.spawn(move || in_space::<f32>(half, 40, 20.0, 1000));
            scope.spawn(move || in_space::<f64>(same, 40, 20.0, 1000));
        }
    });
}
