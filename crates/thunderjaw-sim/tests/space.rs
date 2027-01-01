//! What the world says of free space in 3D, against closed forms that share
//! no code with the crate.

mod common;

use common::{Turn, between, some_shape, some_turn, some_world};
use thunderjaw_core::{CellState, Float, Occupancy, Point3, Rng};
use thunderjaw_core::{Shape, Solid, Transform3, Vector3};
use thunderjaw_sim::World;

/// How far a place is from a solid, and zero in it.
fn far(solid: &Solid<f64>, place: &Point3<f64>) -> f64 {
    let own = solid.at.to_child(*place);
    let out = |by: f64| by.larger(0.0);
    let (aside, up) = (own.coords.xy().norm(), own.z.abs());
    match solid.shape {
        Shape::Box { size } => {
            let beyond = own.coords.abs() - size * 0.5;
            beyond.map(out).norm()
        }
        Shape::Sphere { radius } => out(own.coords.norm() - radius),
        Shape::Cylinder { radius, height } => {
            let beyond = [out(aside - radius), out(up - height * 0.5)];
            (beyond[0] * beyond[0] + beyond[1] * beyond[1]).sqrt()
        }
        Shape::Capsule { radius, height } => {
            let over = out(up - (height * 0.5 - radius));
            out((aside * aside + over * over).sqrt() - radius)
        }
    }
}

/// How near a way comes to a solid. The distance falls and then rises along
/// it, so a third of what is left can go at each step.
fn near(solid: &Solid<f64>, from: &Point3<f64>, to: &Point3<f64>) -> f64 {
    let (mut start, mut end) = (0.0, 1.0);
    let at = |share| far(solid, &from.lerp(to, share));
    for _ in 0..80 {
        let third = (end - start) / 3.0;
        match at(start + third) <= at(end - third) {
            true => end -= third,
            false => start += third,
        }
    }
    at((start + end) * 0.5)
}

fn some_place(rng: &mut Rng, size: [f64; 3]) -> Point3<f64> {
    Point3::from(size.map(|size| between(rng, 0.0, size)))
}

/// Where the places around one solid are.
const AROUND: [f64; 3] = [6.0, 6.0, 6.0];

/// One solid of this kind near the middle of the places above, either way
/// up.
fn one_solid<T: Float>(rng: &mut Rng, kind: usize, turn: Turn) -> (World, Solid<f64>) {
    let at = Vector3::from_fn(|axis, _| AROUND[axis] * 0.5 + between(rng, -1.0, 1.0));
    let rotation = some_turn(rng, turn);
    let solid = Solid {
        shape: some_shape(rng, kind),
        at: Transform3::new(rotation, at),
    };
    let solid = solid.cast::<T>();
    let mut world = World::new();
    world.add(solid).expect("it makes sense");
    (world, solid.cast())
}

#[test]
fn the_clearance_is_how_far_the_nearest_solid_or_the_floor_is() {
    fn check<T: Float>() {
        let rounding = T::default_epsilon().to_f64() * 20.0;
        let mut rng = Rng::new(1).named("clearance");
        let mut floors = 0;
        for i in 0..4000 {
            let (world, solid) = one_solid::<T>(&mut rng, i % 4, Turn::ALL[i / 4 % 3]);
            let place = some_place(&mut rng, AROUND).map(T::lit);
            let exact = place.map(T::to_f64);
            let right = far(&solid, &exact).smaller(exact.z);
            floors += usize::from(right == exact.z);
            let found = world.clearance(&place).expect("it knows").to_f64();
            assert!(
                (found - right).abs() < 1e-12 + rounding,
                "{solid:?} {place:?}: {found} {right}"
            );
            assert_eq!(world.is_free(&place), right > 0.0);
        }
        assert!((1000..3000).contains(&floors), "{floors}");
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn a_robot_fits_by_exactly_as_much_as_there_is_room() {
    fn check<T: Float>() {
        let rounding = T::default_epsilon().to_f64() * 20.0;
        let mut rng = Rng::new(1).named("widths");
        let (mut through, mut past) = (0, 0);
        for i in 0..4000 {
            let (world, solid) = one_solid::<T>(&mut rng, i % 4, Turn::ALL[i / 4 % 3]);
            let from = some_place(&mut rng, AROUND).map(T::lit);
            // Every tenth goes nowhere.
            let to = match i % 10 {
                0 => from,
                _ => some_place(&mut rng, AROUND).map(T::lit),
            };
            let (start, end) = (from.map(T::to_f64), to.map(T::to_f64));
            let room = near(&solid, &start, &end).smaller(start.z.smaller(end.z));
            let fits = |radius: f64| world.is_sweep_free(&from, &to, T::lit(radius));
            let off = 1e-9 + rounding;
            assert!(!fits(room + off), "{solid:?} {from:?} {to:?}: {room}");
            match room > 2.0 * off {
                true => {
                    past += 1;
                    assert!(fits(room - off), "{solid:?} {from:?} {to:?}: {room}");
                    assert!(world.is_segment_free(&from, &to) && fits(0.0));
                    assert_eq!(world.first_hit(&from, &to), None);
                }
                false => through += 1,
            }
            // What makes no sense does not fit anywhere.
            for radius in [-0.1, f64::NAN, f64::INFINITY] {
                assert!(!fits(radius));
            }
        }
        assert!(through > 100 && past > 2000, "{through} {past}");
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn a_way_is_first_hit_where_it_enters_something() {
    fn check<T: Float>() {
        let off = 1e-9 + T::default_epsilon().to_f64() * 20.0;
        let mut hits = 0;
        for seed in 0..5 {
            let world = some_world::<T>(seed, 40, 10.0);
            let mut rng = Rng::new(seed).named("ways");
            for _ in 0..400 {
                let mut place = || some_place(&mut rng, [10.0, 10.0, 3.0]).map(T::lit);
                let (from, to) = (place(), place());
                let hit = world.first_hit(&from, &to);
                assert_eq!(world.is_segment_free(&from, &to), hit.is_none());
                let Some(hit) = hit else { continue };
                // It is at an edge, and the way up to there is free.
                let edge = hit.map(T::to_f64);
                let each = world.solids().map(|(_, solid)| far(solid, &edge));
                let nearest = each.fold(edge.z, f64::smaller);
                assert!(nearest < off, "{from:?} {to:?}: {nearest:e}");
                if world.is_free(&from) {
                    hits += 1;
                    let (way, long) = (hit - from, (hit - from).norm());
                    if long > T::lit(1e-3) {
                        let before = from + way * (T::one() - T::lit(1e-4) / long);
                        assert!(world.is_segment_free(&from, &before));
                    }
                } else {
                    assert_eq!(hit, from);
                }
            }
        }
        assert!(hits > 500, "{hits}");
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn the_floor_is_in_the_way_in_space() {
    let world = World::new();
    let at = |x: f64, z: f64| Point3::new(x, 0.0, z);
    assert_eq!(world.clearance(&at(0.0, 0.7)), Some(0.7));
    assert_eq!(world.clearance(&at(0.0, -0.7)), Some(0.0));
    assert_eq!(world.state(&at(0.0, 0.0)), CellState::Occupied);
    assert!(world.is_sweep_free(&at(0.0, 0.5), &at(3.0, 0.5), 0.4));
    assert!(!world.is_sweep_free(&at(0.0, 0.5), &at(3.0, 0.3), 0.4));
    // Down to it, and through it.
    assert_eq!(
        world.first_hit(&at(0.0, 1.0), &at(2.0, 0.0)),
        Some(at(2.0, 0.0))
    );
    assert_eq!(
        world.first_hit(&at(0.0, 1.0), &at(2.0, -1.0)),
        Some(at(1.0, 0.0))
    );
    // What is not finite is never free, and the way to it ends at its start.
    let (here, nowhere) = (at(0.0, 1.0), at(f64::NAN, 1.0));
    assert!(!world.is_free(&nowhere) && !world.is_segment_free(&here, &nowhere));
    assert_eq!(world.clearance(&nowhere), Some(0.0));
    assert_eq!(world.first_hit(&here, &nowhere), Some(here));
    // Nothing else is anywhere.
    assert!(world.is_segment_free(&at(-1e6, 1.0), &at(1e6, 1.0)));
    assert_eq!(world.cost(&at(0.0, 1.0)), 0.0);
}
