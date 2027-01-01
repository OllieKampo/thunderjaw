//! What the world says of free space in 2D, against a closed form that
//! shares no code with the crate and against parry3d.

mod common;

use common::{Turn, between, some_shape, some_turn, some_world};
use parry3d_f64::math::{Pose, Rotation as Quaternion, Vector as Vec3};
use parry3d_f64::query::details::distance_support_map_support_map;
use parry3d_f64::shape::{Ball, Capsule, Cuboid, Cylinder, SupportMap};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, FRAC_PI_6, TAU};
use thunderjaw_core::nalgebra::{ComplexField, RealField};
use thunderjaw_core::{Float, Occupancy, Point2, Rng, Rotation};
use thunderjaw_core::{Shape, Solid, Transform3, Vector2, Vector3};
use thunderjaw_sim::{Error, World};

/// How near a way comes to what a solid covers of the floor, or less than
/// zero if the two overlap.
///
/// Two convex things are as far apart as in the direction in which they are
/// furthest apart, and in a direction a solid covers as much as
/// `Solid::extent` says.
fn room(solid: &Solid<f64>, from: &Point2<f64>, to: &Point2<f64>) -> f64 {
    let middle = Point2::from(solid.at.translation.xy());
    let (from, to) = (from - middle, to - middle);
    let apart = |angle: f64| {
        let (sin, cos) = ComplexField::sin_cos(angle);
        let along = Vector2::new(cos, sin);
        let reach = solid.extent(&along.push(0.0));
        from.dot(&along).smaller(to.dot(&along)) - reach
    };
    const PARTS: usize = 240;
    let part = TAU / PARTS as f64;
    let tried: Vec<f64> = (0..PARTS).map(|i| apart(part * i as f64)).collect();
    let highest = (0..PARTS).filter(|i| {
        let (before, after) = (tried[(i + PARTS - 1) % PARTS], tried[(i + 1) % PARTS]);
        tried[*i] >= before && tried[*i] >= after
    });
    // Around each of the highest there, a third goes at every step.
    let exact = highest.map(|i| {
        let (mut start, mut end) = (part * (i as f64 - 1.0), part * (i as f64 + 1.0));
        for _ in 0..70 {
            let third = (end - start) / 3.0;
            match apart(start + third) >= apart(end - third) {
                true => end -= third,
                false => start += third,
            }
        }
        apart((start + end) * 0.5)
    });
    exact.fold(f64::NEG_INFINITY, f64::larger)
}

/// How much further than its solid a shadow may reach: a leaning cylinder's
/// is drawn with corners.
fn too_far(solid: &Solid<f64>) -> f64 {
    let leans = solid.at.rotation.transform_vector(&Vector3::z()).z < 1.0;
    match solid.shape {
        Shape::Cylinder { radius, .. } if leans => radius * 0.005,
        _ => 0.0,
    }
}

fn some_place(rng: &mut Rng) -> Point2<f64> {
    Point2::new(between(rng, 1.0, 5.0), between(rng, 1.0, 5.0))
}

/// One solid of this kind near the middle of the places above, and a world
/// in which it counts at any height.
fn one_solid<T: Float>(rng: &mut Rng, kind: usize, turn: Turn) -> (World, Solid<f64>) {
    let at = Vector3::from_fn(|_, _| 3.0 + between(rng, -1.0, 1.0));
    let rotation = some_turn(rng, turn);
    let solid = Solid {
        shape: some_shape(rng, kind),
        at: Transform3::new(rotation, at),
    };
    let solid = solid.cast::<T>();
    let mut world = World::new();
    world.set_band(-100.0, 100.0).expect("it is a band");
    world.add(solid).expect("it makes sense");
    (world, solid.cast())
}

#[test]
fn a_robot_fits_by_as_much_as_there_is_room_beside_the_shadow() {
    fn check<T: Float>() {
        let rounding = T::default_epsilon().to_f64() * 20.0;
        let mut rng = Rng::new(1).named("widths");
        let (mut through, mut past) = (0, 0);
        for i in 0..2400 {
            let (world, solid) = one_solid::<T>(&mut rng, i % 4, Turn::ALL[i / 4 % 3]);
            let from = some_place(&mut rng).map(T::lit);
            // Every fourth goes nowhere.
            let to = match i / 12 % 4 {
                0 => from,
                _ => some_place(&mut rng).map(T::lit),
            };
            let right = room(&solid, &from.map(T::to_f64), &to.map(T::to_f64));
            let off = 1e-9 + rounding;
            let little = too_far(&solid) + off;
            let told = format!("{solid:?} {from:?} {to:?}: {right}");

            let fits = |radius: f64| world.is_sweep_free(&from, &to, T::lit(radius));
            assert!(!fits(right.larger(0.0) + off), "{told}");
            if right > 2.0 * little {
                past += 1;
                assert!(fits(right - little), "{told}");
                assert!(world.is_segment_free(&from, &to) && fits(0.0), "{told}");
                assert_eq!(world.first_hit(&from, &to), None, "{told}");
            } else if right < -off {
                through += 1;
                assert!(!world.is_segment_free(&from, &to) && !fits(0.0), "{told}");
            }
            if from == to {
                let clearance = world.clearance(&from).expect("it knows").to_f64();
                assert!(clearance <= right.larger(0.0) + off, "{told} {clearance}");
                assert!(clearance >= right - little, "{told} {clearance}");
                assert_eq!(world.is_free(&from), clearance > 0.0, "{told}");
            }
            for radius in [-0.1, f64::NAN, f64::INFINITY] {
                assert!(!fits(radius), "{told}");
            }
        }
        assert!(through > 300 && past > 600, "{through} {past}");
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn a_way_is_first_hit_where_it_enters_a_shadow() {
    fn check<T: Float>() {
        let rounding = T::default_epsilon().to_f64() * 20.0;
        let mut rng = Rng::new(1).named("hits");
        let mut hits = 0;
        for i in 0..2400 {
            let (world, solid) = one_solid::<T>(&mut rng, i % 4, Turn::ALL[i / 4 % 3]);
            let (from, to) = (some_place(&mut rng), some_place(&mut rng));
            let (from, to) = (from.map(T::lit), to.map(T::lit));
            let hit = world.first_hit(&from, &to);
            assert_eq!(world.is_segment_free(&from, &to), hit.is_none());
            let Some(hit) = hit else { continue };
            if !world.is_free(&from) {
                assert_eq!(hit, from);
                continue;
            }
            // It is at the edge, and the way up to there is free.
            hits += 1;
            let (start, edge) = (from.map(T::to_f64), hit.map(T::to_f64));
            let right = room(&solid, &edge, &edge);
            let off = 1e-9 + rounding;
            let told = format!("{solid:?} {from:?} {to:?}: {right:e}");
            assert!(right < too_far(&solid) + off && right > -off, "{told}");
            let before = start.lerp(&edge, 1.0 - 1e-6);
            assert!(room(&solid, &start, &before) > -off, "{told}");
        }
        assert!(hits > 300, "{hits}");
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn a_shadow_is_as_far_from_a_way_as_parry_has_the_solid_from_a_tall_panel() {
    let upright = Quaternion::from_rotation_x(FRAC_PI_2);
    let mut rng = Rng::new(1).named("panel");
    let mut past = 0;
    for i in 0..2400 {
        let (world, solid) = one_solid::<f64>(&mut rng, i % 4, Turn::ALL[i / 4 % 3]);
        let (from, to) = (some_place(&mut rng), some_place(&mut rng));
        let (way, middle) = (to - from, from.lerp(&to, 0.5));
        let panel = Cuboid::new(Vec3::new(way.norm() * 0.5, 0.0, 10.0));
        let panel_at = Pose::from_parts(
            Vec3::new(middle.x, middle.y, 3.0),
            Quaternion::from_rotation_z(RealField::atan2(way.y, way.x)),
        );

        let (at, turn) = (solid.at.translation, solid.at.rotation.coords);
        let turn = Quaternion::from_xyzw(turn.x, turn.y, turn.z, turn.w);
        let (shape, turn): (Box<dyn SupportMap>, _) = match solid.shape {
            Shape::Box { size } => {
                let half = Vec3::new(size.x, size.y, size.z) * 0.5;
                (Box::new(Cuboid::new(half)), turn)
            }
            Shape::Sphere { radius } => (Box::new(Ball::new(radius)), turn),
            Shape::Cylinder { radius, height } => {
                let cylinder = Cylinder::new(height * 0.5, radius);
                (Box::new(cylinder), turn * upright)
            }
            Shape::Capsule { radius, height } => {
                let capsule = Capsule::new_z(height * 0.5 - radius, radius);
                (Box::new(capsule), turn)
            }
        };
        let solid_at = Pose::from_parts(Vec3::new(at.x, at.y, at.z), turn);
        let apart = panel_at.inv_mul(&solid_at);
        let right = distance_support_map_support_map(&apart, &panel, &*shape);
        let little = too_far(&solid) + 1e-6;
        let fits = |radius: f64| world.is_sweep_free(&from, &to, radius);
        assert!(!fits(right + 1e-6), "{solid:?} {from:?} {to:?}: {right}");
        if right > little {
            past += 1;
            assert!(fits(right - little), "{solid:?} {from:?} {to:?}: {right}");
        }
    }
    assert!(past > 600, "{past}");
}

#[test]
fn what_is_above_or_below_the_band_is_not_in_the_way() {
    // A beam across the way, 1.1 m up, and a doorstep 4 cm high.
    let mut beam = Solid::block([0.2, 4.0, 0.2], 3.0, 0.0, 0.0);
    beam.at.translation.z = 1.2;
    let step = Solid::block([0.1, 4.0, 0.04], 5.0, 0.0, 0.0);
    let mut world = World::new();
    assert_eq!(world.band(), (0.05, 1.0));
    world.add(beam).expect("it makes sense");
    world.add(step).expect("it makes sense");

    let (start, goal) = (Point2::new(0.0, 0.0), Point2::new(8.0, 0.0));
    let under = Point2::new(3.0, 0.0);
    assert!(world.is_sweep_free(&start, &goal, 0.3));
    assert_eq!(world.first_hit(&start, &goal), None);
    assert_eq!(world.clearance(&under), Some(f64::INFINITY));

    let blocked = |world: &World, x: f64| {
        let hit = world.first_hit(&start, &goal).expect("it is in the way");
        assert!((hit - Point2::new(x, 0.0)).norm() < 1e-12, "{hit}");
        assert!(!world.is_sweep_free(&start, &goal, 0.3));
    };
    // A taller robot meets the beam, and one with smaller wheels the step.
    world.set_band(0.05, 1.2).expect("it is a band");
    blocked(&world, 2.9);
    assert_eq!(world.clearance(&under), Some(0.0));
    world.set_band(0.02, 1.0).expect("it is a band");
    blocked(&world, 4.95);
    // To touch the band is not to stand in it.
    let edges = (0.04, beam.at.translation.z - beam.extent(&Vector3::z()));
    world.set_band(edges.0, edges.1).expect("it is a band");
    assert_eq!(world.first_hit(&start, &goal), None);
}

#[test]
fn a_band_that_is_none_is_refused_and_the_old_one_stays() {
    let mut world = World::new();
    world.set_band(0.1, 0.7).expect("it is a band");
    for (low, high) in [(1.0, 0.05), (0.5, 0.5), (0.0, f64::INFINITY)] {
        assert_eq!(
            world.set_band(low, high),
            Err(Error::NotABand { low, high })
        );
    }
    assert!(world.set_band(f64::NAN, 1.0).is_err());
    assert_eq!(world.band(), (0.1, 0.7));
}

#[test]
fn a_solid_counts_with_its_whole_shadow() {
    // A plank 4 m long that leans on a wall, from the floor up to 2 m. At
    // its upper end a robot 1 m tall would fit below it, and is kept out.
    let turn = Rotation::from_euler_angles(0.0, -FRAC_PI_6, 0.0);
    let plank = Solid {
        shape: Shape::Box {
            size: Vector3::new(4.0, 0.3, 0.02),
        },
        at: Transform3::new(turn, Vector3::new(2.0, 0.0, 1.01)),
    };
    let mut world = World::new();
    world.add(plank).expect("it makes sense");
    let half = 3.0_f64.sqrt();
    assert!(!world.is_free(&Point2::new(2.0 + half - 0.01, 0.0)));
    assert!(world.is_free(&Point2::new(2.0 + half + 0.01, 0.0)));
}

#[test]
fn no_way_goes_through_a_solid_that_lies_on_its_side() {
    // Seen from above, this box has its corners in pairs that are 1e-15 m
    // apart. An outline that takes the line through such a pair for a side
    // leaves out a part of the box, and its middle with it.
    let turn = Rotation::from_euler_angles(FRAC_PI_2, 0.0, 62.0_f64.to_radians());
    let size = Vector3::new(4.4, 0.3, 0.3);
    let lying = Solid {
        shape: Shape::Box { size },
        at: Transform3::new(turn, Vector3::new(0.0, 0.0, 0.5)),
    };
    let mut world = World::new();
    world.add(lying).expect("it makes sense");
    let (from, to) = (Point2::new(0.0, -6.0), Point2::new(0.0, 6.0));
    assert_eq!(world.clearance(&Point2::new(0.0, 0.0)), Some(0.0));
    assert!(world.first_hit(&from, &to).is_some());
    assert!(!world.is_sweep_free(&from, &to, 0.1));
}

#[test]
#[ignore = "takes ten seconds with --release and far longer without"]
fn no_way_goes_through_any_of_millions_of_solids() {
    fn check<T: Float>(kind: usize) {
        let mut rng = Rng::new(1).named("through").child(kind as u64);
        for i in 0..1_000_000 {
            let turn = [Turn::Lying, Turn::Lying, Turn::Leaning][i % 3];
            let (world, solid) = one_solid::<T>(&mut rng, kind, turn);
            let middle = Point2::from(solid.at.translation.xy());
            let way = Vector2::from_fn(|_, _| between(&mut rng, -3.0, 3.0));
            let (from, to) = ((middle - way).map(T::lit), (middle + way).map(T::lit));
            assert!(!world.is_free(&middle.map(T::lit)), "{solid:?}");
            assert!(!world.is_segment_free(&from, &to), "{solid:?} {from:?}");
            assert!(
                !world.is_sweep_free(&from, &to, T::lit(0.1)),
                "{solid:?} {from:?}"
            );
        }
    }
    std::thread::scope(|scope| {
        for kind in 0..4 {
            scope.spawn(move || check::<f32>(kind));
            scope.spawn(move || check::<f64>(kind));
        }
    });
}

#[test]
fn ways_along_edges_and_through_corners_are_told_right() {
    let at = Point2::new;
    // Two squares with corners at 1 m, one along the axes and one turned by
    // an eighth. A way goes through the middle, and some go through corners.
    let (straight, turned) = ((2.0, 0.0), (2.0_f64.sqrt(), FRAC_PI_4));
    for ((side, yaw), from, edge) in [
        (straight, at(-3.0, -3.0), at(-1.0, -1.0)),
        (straight, at(3.0, -3.0), at(1.0, -1.0)),
        (straight, at(0.0, 3.0), at(0.0, 1.0)),
        (turned, at(-3.0, 0.0), at(-1.0, 0.0)),
        (turned, at(0.0, 3.0), at(0.0, 1.0)),
        (turned, at(-3.0, -3.0), at(-0.5, -0.5)),
    ] {
        let mut world = World::new();
        let square = Solid::block([side, side, 1.0], 0.0, 0.0, yaw);
        world.add(square).expect("it makes sense");
        let hit = world.first_hit(&from, &-from).expect("it is in the way");
        assert!((hit - edge).norm() < 1e-12, "{hit} {edge}");
        assert!(!world.is_segment_free(&-from, &from));
        assert_eq!(world.clearance(&at(0.0, 0.0)), Some(0.0));
    }
    let mut world = World::new();
    world
        .add(Solid::block([2.0, 2.0, 1.0], 0.0, 0.0, 0.0))
        .expect("it makes sense");
    // Along a side it touches, and a hair further out it does not.
    let hit = world.first_hit(&at(-3.0, 1.0), &at(3.0, 1.0));
    assert_eq!(hit, Some(at(-1.0, 1.0)));
    assert_eq!(
        world.first_hit(&at(-3.0, 1.0 + 1e-15), &at(3.0, 1.0 + 1e-15)),
        None
    );
    // On the same line but short of it, and away from it.
    assert!(world.is_segment_free(&at(-3.0, 1.0), &at(-1.1, 1.0)));
    assert!(world.is_segment_free(&at(1.1, 1.0), &at(3.0, 1.0)));
    // A robot that would just touch does not fit, and a hair narrower it does.
    let (from, to) = (at(2.0, -3.0), at(2.0, 3.0));
    assert!(!world.is_sweep_free(&from, &to, 1.0));
    assert!(world.is_sweep_free(&from, &to, 1.0_f64.next_down()));
    assert!(!World::new().is_sweep_free(&from, &to, f64::INFINITY));
    // It may end on a side.
    assert_eq!(
        world.first_hit(&at(0.0, -3.0), &at(0.0, -1.0)),
        Some(at(0.0, -1.0))
    );
    // What is not finite is never free, and the way to it ends at its start.
    let nowhere = at(f64::NAN, 0.0);
    assert!(!world.is_free(&nowhere) && !world.is_segment_free(&at(5.0, 5.0), &nowhere));
    assert_eq!(world.clearance(&nowhere), Some(0.0));
    assert_eq!(world.first_hit(&at(5.0, 5.0), &nowhere), Some(at(5.0, 5.0)));
}

#[test]
fn a_way_to_a_place_at_the_very_edge_is_as_free_as_the_place() {
    let mut rng = Rng::new(1).named("edges");
    let mut blocked = 0;
    for i in 0..2000 {
        let (world, solid) = one_solid::<f64>(&mut rng, i % 4, Turn::ALL[i / 4 % 3]);
        // As near to the edge as rounding allows, on either side of it.
        let from = some_place(&mut rng);
        let middle = Point2::from(solid.at.translation.xy());
        let Some(edge) = world.first_hit(&from, &middle) else {
            continue;
        };
        let start = some_place(&mut rng);
        if !world.is_free(&start) {
            continue;
        }
        if !world.is_free(&edge) {
            blocked += 1;
            assert!(!world.is_segment_free(&start, &edge), "{solid:?} {start:?}");
        }
    }
    assert!(blocked > 300, "{blocked}");
}

#[test]
fn a_wall_too_thin_for_the_numbers_ends_where_it_ends() {
    // It is 2 m long, and both its sides are at x = 3 in an `f64`.
    let mut world = World::new();
    world
        .add(Solid::block([1e-20, 2.0, 1.0], 3.0, 0.0, 0.0))
        .expect("it makes sense");
    let way = |y: f64| (Point2::new(0.0, y), Point2::new(9.0, y));
    let (from, to) = way(0.5);
    assert_eq!(world.first_hit(&from, &to), Some(Point2::new(3.0, 0.5)));
    // Half a metre past either end of it.
    for (from, to) in [way(1.5), way(-1.5)] {
        assert!(world.is_sweep_free(&from, &to, 0.49) && !world.is_sweep_free(&from, &to, 0.51));
    }
    for y in [3.0, -3.0] {
        assert_eq!(world.clearance(&Point2::new(3.0, y)), Some(2.0));
    }
}

#[test]
fn of_many_solids_the_nearest_counts() {
    fn check<T: Float>() {
        for seed in 0..4 {
            // The same solids, each in a world of its own.
            let world = some_world::<T>(seed, 40, 6.0);
            let alone = world.solids().map(|(_, solid)| {
                let mut world = World::new();
                world.add(*solid).expect("it makes sense");
                world
            });
            let alone: Vec<World> = alone.collect();
            let mut rng = Rng::new(seed).named("many");
            for _ in 0..100 {
                let (from, to) = (some_place(&mut rng), some_place(&mut rng));
                let (from, to) = (from.map(T::lit), to.map(T::lit));
                let each = alone.iter().map(|world| world.clearance(&from));
                let nearest = each.flatten().fold(T::INFINITY, T::smaller);
                assert_eq!(world.clearance(&from), Some(nearest));
                let far = |hit: Point2<T>| (hit - from).norm();
                let each = alone.iter().filter_map(|world| world.first_hit(&from, &to));
                let first = each.map(far).reduce(T::smaller);
                assert_eq!(world.first_hit(&from, &to).map(far), first);
                let radius = T::lit(0.2);
                let all = alone
                    .iter()
                    .all(|world| world.is_sweep_free(&from, &to, radius));
                assert_eq!(world.is_sweep_free(&from, &to, radius), all);
            }
        }
    }
    check::<f32>();
    check::<f64>();
}
