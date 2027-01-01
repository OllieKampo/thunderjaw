//! How far a body gets, held against distances in closed form.

mod common;

use common::{Turn, between, outside, some_shape, some_turn};
use std::f64::consts::{FRAC_PI_2, PI};
use thunderjaw_core::nalgebra::{ComplexField, RealField};
use thunderjaw_core::{Duration, Float, Rng, Rotation, Shape, Solid, Transform3, Twist3, Vector3};
use thunderjaw_sim::{Error, SolidId, Touch, World};

/// At this step a velocity is the motion itself.
const SECOND: Duration = Duration::from_millis(1000);

fn world_of(solids: &[Solid<f64>]) -> World {
    let mut world = World::new();
    for solid in solids {
        world.add(*solid).expect("it makes sense");
    }
    world
}

/// Where a body ends up, and what it met.
fn travel<T: Float>(
    world: &World,
    body: &Solid<f64>,
    from: &Transform3<T>,
    motion: &Twist3<T>,
) -> (Transform3<T>, Vec<Touch<T>>) {
    let mut touches = Vec::new();
    let end = world.travel(&body.cast(), from, motion, SECOND, &mut touches);
    (end.expect("it makes sense"), touches)
}

/// A solid somewhere near the origin, high above the floor.
fn some_solid(rng: &mut Rng, kind: usize, turn: Turn) -> Solid<f64> {
    let place = Vector3::from_fn(|_, _| between(rng, -0.5, 0.5)) + Vector3::z() * 10.0;
    Solid {
        shape: some_shape(rng, kind),
        at: Transform3::new(some_turn(rng, turn), place),
    }
}

/// A body of a robot's size, up to 30 cm off the origin of its frame.
fn some_body(rng: &mut Rng, kind: usize, turn: Turn) -> Solid<f64> {
    let shape = match some_shape(rng, kind) {
        Shape::Box { size } => Shape::Box { size: size * 0.4 },
        Shape::Sphere { radius } => Shape::Sphere {
            radius: radius * 0.5,
        },
        Shape::Cylinder { radius, height } => Shape::Cylinder {
            radius: radius * 0.5,
            height: height * 0.5,
        },
        Shape::Capsule { radius, height } => Shape::Capsule {
            radius: radius * 0.5,
            height: height * 0.5,
        },
    };
    let place = Vector3::from_fn(|_, _| between(rng, -0.3, 0.3));
    Solid {
        shape,
        at: Transform3::new(some_turn(rng, turn), place),
    }
}

/// A pose about 5 m away, which no solid reaches, and a motion that leads to near the origin at a
/// height of 10 m, with a turn on the way.
fn some_way(rng: &mut Rng) -> (Transform3<f64>, Twist3<f64>) {
    let side = between(rng, -PI, PI);
    let (away, turn) = (between(rng, 5.0, 5.5), between(rng, -PI, PI));
    let out = Rotation::from_euler_angles(0.0, 0.0, side) * Vector3::x();
    let from = Transform3::new(
        Rotation::from_euler_angles(0.0, 0.0, turn),
        out * away + Vector3::z() * (10.0 + between(rng, -0.3, 0.3)),
    );
    let aim = Transform3::new(
        Rotation::from_euler_angles(0.0, 0.0, turn + between(rng, -1.5, 1.5)),
        Vector3::z() * 10.0 + Vector3::from_fn(|_, _| between(rng, -0.3, 0.3)),
    );
    (from, aim.minus(&from))
}

/// How wide the gap between two shapes is, and how far off the normal is from
/// the way in which it is that wide. It is less than zero if they overlap.
fn widest_gap(solid: &Solid<f64>, body: &Solid<f64>, normal: &Vector3<f64>) -> (f64, f64) {
    let apart = body.at.translation - solid.at.translation;
    let gap = |way: &Vector3<f64>| way.dot(&apart) - solid.extent(way) - body.extent(way);
    let (mut best, mut most, mut size) = (*normal, gap(normal), 1e-3);
    let mut rng = Rng::new(0);
    // A few times in a million the normal is so far off that no plane fits.
    while most < 0.0 && size > 1e-9 {
        let tries = (0..60).map(|_| {
            let aside = Vector3::from_fn(|_, _| between(&mut rng, -size, size));
            (best + aside).normalize()
        });
        let found = tries.max_by(|one, other| gap(one).total_cmp(&gap(other)));
        let found = found.expect("there are 60");
        if gap(&found) > most {
            (best, most) = (found, gap(&found));
        } else {
            size *= 0.5;
        }
    }
    (most, (best - normal).norm())
}

/// Each of the four shapes runs into each, turned in every way.
fn bodies_stop_at_solids<T: Float>(tries: usize, near: f64) {
    let mut rng = Rng::new(5).named("pairs");
    let mut stopped = 0;
    for i in 0..tries {
        let (kinds, turns) = ((i % 4, i / 4 % 4), (i / 16 % 3, i / 48 % 3));
        let solid = some_solid(&mut rng, kinds.0, Turn::ALL[turns.0]);
        let body = some_body(&mut rng, kinds.1, Turn::ALL[turns.1]);
        let (from, motion) = some_way(&mut rng);
        let world = world_of(&[solid]);
        let (end, touches) = travel::<T>(&world, &body, &from.cast(), &motion.cast());
        let case = || format!("try {i}: {body:?} from {from:?} by {motion:?} at {solid:?}");
        let [touch] = touches[..] else {
            assert!(touches.is_empty(), "{touches:?} in {}", case());
            assert_eq!(end, from.cast().plus(&motion.cast()), "{}", case());
            continue;
        };
        stopped += 1;

        // No plane fits between two shapes that overlap. One that faces as the
        // normal says does, or one that is turned a hair from it. A body that
        // slides along a side may be a nanometre in it.
        let placed = body.to_parent(&end.cast());
        let normal = touch.normal.map(T::to_f64);
        assert!((normal.norm() - 1.0).abs() < 1e-6, "{}", case());
        let (gap, off) = widest_gap(&solid, &placed, &normal);
        assert!(gap > -2e-9 && gap < near, "{gap} in {}", case());
        assert!(off < 3e-3, "{off} in {}", case());
        // And the place where they touch is on both.
        let point = touch.point.map(T::to_f64);
        for (solid, near) in [(&solid, near), (&placed, 3.0 * near)] {
            let off = outside(solid, &point);
            assert!(off < near, "{off} in {}", case());
        }
    }
    assert!(stopped * 2 > tries, "{stopped} of {tries}");
}

#[test]
fn a_body_stops_right_at_what_is_in_its_way() {
    bodies_stop_at_solids::<f64>(1440, 3e-6);
    bodies_stop_at_solids::<f32>(1440, 1e-5);
}

#[test]
#[ignore = "takes a minute without optimisation: run it with --release"]
fn bodies_stop_at_solids_in_many_tries() {
    bodies_stop_at_solids::<f64>(400_000, 3e-6);
}

#[test]
#[ignore = "takes a minute without optimisation: run it with --release"]
fn bodies_stop_at_solids_in_many_tries_in_f32() {
    bodies_stop_at_solids::<f32>(400_000, 1e-5);
}

/// How near a body is to a solid, if one of them is a ball. Less than zero if
/// they overlap.
fn gap_to_a_ball(solid: &Solid<f64>, body: &Solid<f64>) -> f64 {
    match (solid.shape, body.shape) {
        (_, Shape::Sphere { radius }) => outside(solid, &body.at.translation.into()) - radius,
        (Shape::Sphere { radius }, _) => outside(body, &solid.at.translation.into()) - radius,
        _ => unreachable!("one of them is a ball"),
    }
}

/// Where a body first meets a ball, or a ball a solid, is where the closed
/// form of their distance says.
fn balls_go_as_far_as_they_may(tries: usize) {
    let mut rng = Rng::new(6).named("balls");
    let (mut passed, mut brushed) = (0, 0);
    for i in 0..tries {
        let turn = Turn::ALL[i / 8 % 3];
        let kinds = match i % 2 {
            0 => (i / 2 % 4, 1),
            _ => (1, i / 2 % 4),
        };
        let solid = some_solid(&mut rng, kinds.0, turn);
        let body = some_body(&mut rng, kinds.1, turn);
        let (from, motion) = some_way(&mut rng);
        let (end, touches) = travel::<f64>(&world_of(&[solid]), &body, &from, &motion);

        let after = |share: f64| from.plus(&(motion * share));
        let gap = |share: f64| gap_to_a_ball(&solid, &body.to_parent(&after(share)));
        let looks = (1..=3000).map(|look| f64::from(look) / 3000.0);
        let case = || format!("try {i}: {body:?} from {from:?} by {motion:?} at {solid:?}");
        let Some(met) = looks.clone().find(|share| gap(*share) < 0.0) else {
            // It may still have met the very edge, between two looks.
            let went_on = touches.is_empty() || gap_to_a_ball(&solid, &body.to_parent(&end)) < 3e-6;
            assert!(went_on, "{}", case());
            passed += 1;
            continue;
        };
        let (mut free, mut blocked) = (met - 1.0 / 3000.0, met);
        for _ in 0..40 {
            let middle = (free + blocked) * 0.5;
            match gap(middle) < 0.0 {
                true => blocked = middle,
                false => free = middle,
            }
        }
        // It leaves a gap, so it stops a little before. That is further back
        // the flatter it comes in.
        let left = gap_to_a_ball(&solid, &body.to_parent(&end));
        if (after(free).translation - end.translation).norm() < 0.01 && left < 3e-6 {
            assert_eq!(touches.len(), 1, "{}", case());
            assert!(left > 0.9e-6, "{left} in {}", case());
            continue;
        }
        // It may go on only if it did no more than brush the solid, between
        // two looks.
        let overlaps = looks.skip_while(|share| *share < met).map(gap);
        let deepest = overlaps
            .take_while(|gap| *gap < 0.0)
            .fold(0.0, f64::smaller);
        assert!(deepest > -0.01, "{deepest} at {free} in {}", case());
        brushed += 1;
    }
    assert!(passed * 10 > tries, "{passed} of {tries} pass by");
    assert!(brushed * 50 < tries, "{brushed} of {tries} brush");
}

#[test]
fn a_ball_goes_as_far_as_its_distance_says() {
    balls_go_as_far_as_they_may(160);
}

#[test]
#[ignore = "takes a minute without optimisation: run it with --release"]
fn balls_go_as_far_as_they_may_in_many_tries() {
    balls_go_as_far_as_they_may(40_000);
}

fn jumps_over_nothing<T: Float>() {
    // A sheet 1 mm thick, and a ball of 10 cm that is to go 60 m.
    let sheet = Solid::block([0.001, 4.0, 2.0], 20.0, 0.0, 0.0);
    let ball = Solid {
        shape: Shape::Sphere { radius: 0.05 },
        at: Transform3::from_translation(0.0, 0.0, 0.5),
    };
    let world = world_of(&[sheet]);
    for start in 0..50 {
        let from =
            Transform3::from_translation(T::lit(f64::from(start) * 1.3e-3), T::zero(), T::zero());
        let motion = Twist3::planar(T::lit(60.0), T::zero(), T::zero());
        let (end, touches) = travel(&world, &ball, &from, &motion);
        assert_eq!(touches.len(), 1, "{start}");
        let left = 19.9995 - 0.05 - end.translation.x.to_f64();
        // An f32 can tell places 2 micrometres apart here.
        assert!((0.0..4e-6).contains(&(left + 1e-6)), "{start}: {left}");
    }
}

#[test]
fn a_thin_sheet_is_not_jumped_over() {
    jumps_over_nothing::<f64>();
    jumps_over_nothing::<f32>();
}

#[test]
fn a_way_with_nothing_in_it_ends_where_plus_says() {
    let world = world_of(&[Solid::block([1.0, 1.0, 1.0], 0.0, 2.0, 0.0)]);
    let body = Solid::block([0.4, 0.4, 0.4], 0.1, 0.0, 0.0);
    let from = Transform3::from_translation(0.3, 0.2, 0.0);
    for motion in [
        Twist3::planar(4.0, 0.0, 0.3),
        Twist3::planar(0.0, 1.0, 0.0),
        Twist3::planar(1e-9, 0.0, 1e-9),
    ] {
        let (end, touches) = travel::<f64>(&world, &body, &from, &motion);
        assert_eq!((end, touches), (from.plus(&motion), vec![]));
    }
    // A tilted pose loses a digit when nothing is added to it, and may not.
    let tilted = Rotation::from_euler_angles(0.1, 0.2, 0.3);
    let from = Transform3::new(tilted, Vector3::new(0.3, 0.2, 5.0));
    let (end, _) = travel::<f64>(&world, &body, &from, &Twist3::zero());
    assert_eq!(end, from);
}

#[test]
fn a_box_turns_until_its_corner_meets_the_wall() {
    // A box 1 m long and 20 cm wide that stands along a wall 40 cm away.
    let wall = Solid::block([0.2, 4.0, 1.0], 0.5, 0.0, 0.0);
    let body = Solid::block([1.0, 0.2, 0.5], 0.0, 0.0, 0.0);
    let from = Transform3::new(
        Rotation::from_euler_angles(0.0, 0.0, FRAC_PI_2),
        Vector3::zeros(),
    );
    let quarter = Twist3::planar(0.0, 0.0, -FRAC_PI_2);
    let (end, touches) = travel::<f64>(&world_of(&[wall]), &body, &from, &quarter);
    // Its corner is as far out as the wall when half the diagonal points so.
    let corner = RealField::atan2(0.1, 0.5);
    let angle = corner + RealField::atan2((0.26_f64 - 0.16).sqrt(), 0.4);
    let turned = end.to_planar().angle;
    assert!(
        turned > angle && turned < angle + 1e-5,
        "{turned} and {angle}"
    );
    assert_eq!(touches.len(), 1);
    assert!((touches[0].point.coords.xy().x - 0.4).abs() < 1e-5);
    assert!((touches[0].normal + Vector3::x()).norm() < 1e-9);
    // A corner goes as fast as it is far from the middle.
    let speed = FRAC_PI_2 * 0.26_f64.sqrt();
    assert!(
        (touches[0].speed - speed).abs() < 1e-5,
        "{}",
        touches[0].speed
    );
}

#[test]
fn a_body_far_from_its_frame_jumps_over_nothing() {
    // It hangs 5 m in front of its frame, which turns on the spot by 1 rad.
    let body = Solid::block([0.2, 0.2, 0.2], 5.0, 0.0, 0.0);
    for turned in [0.2, 0.35, 0.5, 0.65, 0.8] {
        let (x, y) = (ComplexField::cos(turned), ComplexField::sin(turned));
        let post = Solid::block([0.02, 0.02, 1.0], 5.0 * x, 5.0 * y, turned);
        let turn = Twist3::planar(0.0, 0.0, 1.0);
        let (end, touches) =
            travel::<f64>(&world_of(&[post]), &body, &Transform3::identity(), &turn);
        assert_eq!(touches.len(), 1, "{turned}");
        let left = turned - end.to_planar().angle;
        assert!(left > 0.0 && left < 0.03, "{left} at {turned}");
    }
}

#[test]
fn however_slowly_it_comes_a_body_leaves_a_gap() {
    let world = world_of(&[
        Solid::block([0.2, 4.0, 1.0], 1.1, 0.0, 0.0),
        Solid {
            shape: Shape::Sphere { radius: 0.5 },
            at: Transform3::from_translation(-1.5, 0.0, 0.0),
        },
    ]);
    let round = Solid {
        shape: Shape::Sphere { radius: 0.2 },
        at: Transform3::from_translation(0.0, 0.0, 0.2),
    };
    let square = Solid::block([0.4, 0.4, 0.4], 0.0, 0.0, 0.0);
    let mut rng = Rng::new(8).named("slowly");
    for (body, ahead) in [(round, 1.0), (round, -1.0), (square, 1.0), (square, -1.0)] {
        // The ball is round in every direction, so it is met lower down.
        let solid = world.solids().nth(usize::from(ahead < 0.0));
        let (_, solid) = solid.expect("both are there");
        let mut pose = Transform3::from_translation(0.79 * ahead, 0.0, 0.0);
        let mut touches = Vec::new();
        for _ in 0..3000 {
            // Up to a tenth of a micrometre, or up to 0.1 mm, or in between.
            let most = [1e-7, 1e-6, 1e-5, 1e-4][rng.below(4) as usize];
            let way = ahead * most * rng.uniform::<f64>();
            let twist = Twist3::planar(way, 0.0, 0.0);
            let end = world.travel(&body, &pose, &twist, SECOND, &mut touches);
            pose = end.expect("it makes sense");
        }
        assert!(touches.len() > 100, "{}", touches.len());
        let placed = body.to_parent(&pose);
        let gap = match (body.shape, solid.shape) {
            (Shape::Box { .. }, Shape::Box { .. }) => 0.8 - pose.translation.x,
            _ => gap_to_a_ball(solid, &placed),
        };
        assert!(gap > 0.99e-6 && gap < 2.1e-6, "{gap} for {body:?}");
    }
}

#[test]
fn in_a_corner_both_walls_are_met() {
    let walls = [
        Solid::block([4.0, 0.2, 1.0], 0.0, 1.1, 0.0),
        Solid::block([0.2, 4.0, 1.0], 1.1, 0.0, 0.0),
    ];
    let normals = [-Vector3::y(), -Vector3::x()];
    let body = Solid::block([0.4, 0.4, 0.4], 0.0, 0.0, 0.0);
    let diagonal = Twist3::planar(2.0, 2.0, 0.0);
    // They come by their numbers, whichever was added first.
    for [first, second] in [[0, 1], [1, 0]] {
        let world = world_of(&[walls[first], walls[second]]);
        let (end, mut touches) = travel::<f64>(&world, &body, &Transform3::identity(), &diagonal);
        assert!((end.translation - Vector3::new(0.8, 0.8, 0.0)).norm() < 5e-6);

        // What was met before stays where it is, and a push adds to it.
        let more = world.travel(&body, &end, &(diagonal * 0.01), SECOND, &mut touches);
        assert!((more.expect("it makes sense").translation - end.translation).norm() < 2e-6);
        let met: Vec<_> = touches.iter().map(|touch| touch.solid.as_u32()).collect();
        assert_eq!(met, [0, 1, 0, 1]);
        assert!((touches[0].normal - normals[first]).norm() < 1e-9);
        assert!((touches[1].normal - normals[second]).norm() < 1e-9);
    }
}

#[test]
fn what_is_met_at_once_comes_by_its_number() {
    let mut rng = Rng::new(9).named("orders");
    for _ in 0..20 {
        // The two walls of a corner among twenty posts, in any order.
        let mut solids: Vec<_> = (0..20_u8)
            .map(|i| {
                Solid::block(
                    [0.1, 0.1, 1.0],
                    f64::from(i % 5) - 4.0,
                    f64::from(i / 5) - 4.0,
                    0.0,
                )
            })
            .collect();
        solids.push(Solid::block([4.0, 0.2, 1.0], 0.0, 1.1, 0.0));
        solids.push(Solid::block([0.2, 4.0, 1.0], 1.1, 0.0, 0.0));
        for i in (1..solids.len()).rev() {
            solids.swap(i, rng.below(i as u64 + 1) as usize);
        }
        let body = Solid::block([0.4, 0.4, 0.4], 0.0, 0.0, 0.0);
        let from = Transform3::from_translation(0.5, 0.5, 0.0);
        let diagonal = Twist3::planar(1.0, 1.0, 0.0);
        let (_, touches) = travel::<f64>(&world_of(&solids), &body, &from, &diagonal);
        assert_eq!(touches.len(), 2);
        assert!(touches[0].solid < touches[1].solid, "{touches:?}");
    }
}

fn slides_and_leaves<T: Float>() {
    let along = |forward: f64, sideways: f64, turn: f64| {
        Twist3::planar(T::lit(forward), T::lit(sideways), T::lit(turn))
    };
    // A box and a post that stand against a wall without a gap.
    let world = world_of(&[Solid::block([0.5, 8.0, 1.0], 1.0, 0.0, 0.0)]);
    let post = Solid {
        shape: Shape::Cylinder {
            radius: 0.25,
            height: 0.5,
        },
        at: Transform3::from_translation(0.0, 0.0, 0.25),
    };
    let square = Solid::block([0.5, 0.5, 0.5], 0.0, 0.0, 0.0);
    let from = Transform3::from_translation(T::lit(0.5), T::zero(), T::zero());
    for body in [post, square] {
        for (motion, goes) in [
            (along(0.0, 1.0, 0.0), true),
            (along(0.0, -1.0, 0.0), true),
            (along(-0.01, 0.0, 0.0), true),
            (along(-1.0, 1.0, 0.0), true),
            (along(0.01, 0.0, 0.0), false),
            (along(0.01, 1.0, 0.0), false),
        ] {
            let (end, touches) = travel(&world, &body, &from, &motion);
            assert_eq!(touches.is_empty(), goes, "{body:?} by {motion:?}");
            let gone = (end.translation - from.translation).norm().to_f64();
            assert_eq!(gone > 1e-5, goes, "{body:?} by {motion:?}: {gone}");
        }
    }
    // Round, it turns on the spot, and a box does not.
    let turn = along(0.0, 0.0, 1.0);
    assert!(travel(&world, &post, &from, &turn).1.is_empty());
    assert_eq!(travel(&world, &square, &from, &turn).1.len(), 1);
}

#[test]
fn a_body_slides_along_a_wall_and_leaves_it() {
    slides_and_leaves::<f64>();
    slides_and_leaves::<f32>();
}

#[test]
fn the_floor_stops_what_falls_and_carries_what_drives() {
    let world = World::new();
    for kind in 0..4 {
        let mut rng = Rng::new(7).child(kind);
        let body = some_body(&mut rng, kind as usize, Turn::Leaning);
        let from = Transform3::from_translation(1.0, 2.0, 3.0);
        let down = Twist3::from_vector(&[0.0, 0.0, -9.0, 0.0, 0.0, 0.0].into());
        let (end, touches) = travel::<f64>(&world, &body, &from, &down);
        let low = end.translation.z + body.at.translation.z - body.extent(&Vector3::z());
        // It stops a nanometre deep at the most.
        assert!((-1e-9..1e-6).contains(&low), "{low} for {body:?}");
        assert_eq!(touches.len(), 1);
        assert_eq!(touches[0].solid, SolidId::GROUND);
        assert!((touches[0].normal - Vector3::z()).norm() < 1e-12);
        assert!(touches[0].point.z.abs() < 1e-6);
        // There it may be pushed about.
        let (_, touches) = travel::<f64>(&world, &body, &end, &Twist3::planar(3.0, 1.0, 2.0));
        assert_eq!(touches, []);
    }
}

#[test]
fn a_body_that_is_in_a_solid_stays_there() {
    let world = world_of(&[Solid::block([1.0, 1.0, 1.0], 0.0, 0.0, 0.0)]);
    let body = Solid::block([0.4, 0.4, 0.4], 0.0, 0.0, 0.0);
    let from = Transform3::from_translation(0.4, 0.0, 0.0);
    let (end, touches) = travel::<f64>(&world, &body, &from, &Twist3::planar(0.1, 0.0, 0.0));
    assert_eq!(end, from);
    assert_eq!(touches.len(), 1);
}

#[test]
fn what_makes_no_sense_is_refused() {
    let world = World::new();
    let body = Solid::block([0.4, 0.3, 0.2], 0.0, 0.0, 0.0);
    let (from, ahead) = (Transform3::identity(), Twist3::planar(1.0, 0.0, 0.0));
    let mut touches = Vec::new();
    let mut refusal = |body: &Solid<f64>, from: &Transform3<f64>, motion: &Twist3<f64>| {
        let refused = world.travel(body, from, motion, SECOND, &mut touches);
        refused.expect_err("it makes no sense").to_string()
    };

    let mut flat = body;
    flat.shape = Shape::Sphere { radius: 0.0 };
    let text = "number 1 of `radius` is 0, and must be above zero";
    assert_eq!(refusal(&flat, &from, &ahead), text);
    let nowhere = Transform3::from_translation(0.0, f64::NAN, 0.0);
    let text = "number 2 of `from` is NaN, and must be finite";
    assert_eq!(refusal(&body, &nowhere, &ahead), text);
    let endless = Twist3::planar(0.0, 0.0, f64::INFINITY);
    let text = "number 6 of `twist` is inf, and must be finite";
    assert_eq!(refusal(&body, &from, &endless), text);

    // A quarter of its width, 10,000 times, is the most.
    let far = |metres| Twist3::planar(metres, 0.0, 0.0);
    let text = "a body of this width may go up to 500 m in one step, and this one was to go 501 m";
    assert_eq!(refusal(&body, &from, &far(501.0)), text);
    assert!(refusal(&body, &from, &far(f64::MAX)).ends_with(" m"));
    let whole = world.travel(&body, &from, &far(499.0), SECOND, &mut touches);
    assert!(whole.is_ok() && touches.is_empty());
    for step in [Duration::ZERO, Duration::from_millis(-1)] {
        let error = world.travel(&body, &from, &ahead, step, &mut touches);
        assert_eq!(error, Err(Error::NotAStep { step }));
    }
    let error = world.travel(&body, &from, &far(501.0), SECOND, &mut touches);
    let error = error.expect_err("it is too far");
    assert!(matches!(error, Error::TooFar { .. }));
}
