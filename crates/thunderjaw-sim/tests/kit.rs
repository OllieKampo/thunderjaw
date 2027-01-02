//! The world holds to the rules of a map, as the test kit of `core` tries
//! them.

mod common;

use common::some_world;
use std::ops::Range;
use thunderjaw_core::{Float, OccupancyCheck, Point2, Point3};

/// Tries many worlds, in space from just under the floor to over the highest
/// solid.
fn check<T: Float>(worlds: Range<u64>, count: usize, size: f64, tries: usize) {
    for seed in worlds {
        let world = some_world::<T>(seed, count, size);
        let (zero, size) = (T::zero(), T::lit(size));
        let plane = OccupancyCheck {
            seed,
            tries,
            ..OccupancyCheck::new(Point2::new(zero, zero), Point2::new(size, size))
        };
        let (low, high) = (T::lit(-0.2), T::lit(3.5));
        let space = OccupancyCheck {
            seed,
            tries,
            ..OccupancyCheck::new(Point3::new(zero, zero, low), Point3::new(size, size, high))
        };
        for report in [plane.run(&world), space.run(&world)] {
            assert!(report.broken.is_empty(), "world {seed}: {report}");
            assert!(report.free > tries / 4 && report.blocked > tries / 50);
        }
    }
}

#[test]
#[cfg_attr(target_family = "wasm", ignore = "it has no threads")]
fn the_world_holds_to_the_rules_of_a_map() {
    // Few worlds, for a debug build is slow.
    std::thread::scope(|scope| {
        scope.spawn(|| check::<f32>(0..3, 20, 10.0, 300));
        scope.spawn(|| check::<f64>(0..3, 20, 10.0, 300));
    });
}

#[test]
#[ignore = "takes ten seconds with --release and far longer without"]
fn a_thousand_worlds_hold_to_the_rules_of_a_map() {
    std::thread::scope(|scope| {
        for half in [0..500, 500..1000] {
            let same = half.clone();
            scope.spawn(move || check::<f32>(half, 40, 20.0, 1000));
            scope.spawn(move || check::<f64>(same, 40, 20.0, 1000));
        }
    });
}
