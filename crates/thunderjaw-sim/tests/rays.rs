//! What a ray meets, against closed forms that share no code with the crate.

mod common;

use common::{Turn, between, some_shape, some_turn, some_world};
use thunderjaw_core::{Error as CoreError, Float, Occupancy, Point3, Rng, Rotation};
use thunderjaw_core::{Shape, Solid, Transform3, Vector3};
use thunderjaw_sim::{Error, RayHit, SolidId, World};

/// From where to where along a line something is.
type Part = Option<(f64, f64)>;

fn both(one: Part, other: Part) -> Part {
    let (one, other) = (one?, other?);
    let part = (one.0.larger(other.0), one.1.smaller(other.1));
    (part.0 <= part.1).then_some(part)
}

/// Where a line is between two planes, half a size to either side.
fn slab(from: f64, along: f64, half: f64) -> Part {
    if along == 0.0 {
        return (from.abs() <= half).then_some((-f64::INFINITY, f64::INFINITY));
    }
    let (one, other) = ((-half - from) / along, (half - from) / along);
    Some((one.smaller(other), one.larger(other)))
}

/// Where `a` t² + 2 `b` t + `c` is zero or less.
fn below_zero(a: f64, b: f64, c: f64) -> Part {
    if a == 0.0 {
        return (c <= 0.0).then_some((-f64::INFINITY, f64::INFINITY));
    }
    let under = b * b - a * c;
    (under >= 0.0).then(|| ((-b - under.sqrt()) / a, (-b + under.sqrt()) / a))
}

/// Where a line is in a shape, in the shape's own frame.
fn inside(shape: &Shape<f64>, from: &Point3<f64>, along: &Vector3<f64>) -> Part {
    let ball = |up: f64, radius: f64| {
        let off = from.coords - Vector3::z() * up;
        // From the nearest place on the line, where a far start costs nothing.
        let near = -off.dot(along);
        let off = off + along * near;
        let (start, end) = below_zero(1.0, 0.0, off.norm_squared() - radius * radius)?;
        Some((near + start, near + end))
    };
    let post = |radius: f64, half: f64| {
        let (off, flat) = (from.coords.xy(), along.xy());
        let near = match flat.norm_squared() {
            0.0 => 0.0,
            squared => -off.dot(&flat) / squared,
        };
        let off = (off + flat * near).norm_squared() - radius * radius;
        let (start, end) = below_zero(flat.norm_squared(), 0.0, off)?;
        both(
            Some((near + start, near + end)),
            slab(from.z, along.z, half),
        )
    };
    match *shape {
        Shape::Box { size } => {
            let sides = (0..3).map(|i| slab(from[i], along[i], size[i] * 0.5));
            sides.reduce(both).expect("it has three")
        }
        Shape::Sphere { radius } => ball(0.0, radius),
        Shape::Cylinder { radius, height } => post(radius, height * 0.5),
        Shape::Capsule { radius, height } => {
            let half = height * 0.5 - radius;
            let parts = [ball(-half, radius), post(radius, half), ball(half, radius)];
            let whole = parts.into_iter().flatten();
            whole.reduce(|one, other| (one.0.smaller(other.0), one.1.larger(other.1)))
        }
    }
}

/// Where a ray of length 1 first meets a solid.
fn meets(solid: &Solid<f64>, from: &Point3<f64>, along: &Vector3<f64>) -> Option<f64> {
    let turn = solid.at.rotation.inverse();
    let (start, end) = inside(&solid.shape, &solid.at.to_child(*from), &(turn * along))?;
    (end >= 0.0).then_some(start.larger(0.0))
}

/// The same size up, or down below zero.
fn resized(solid: &Solid<f64>, by: f64) -> Solid<f64> {
    let shape = match solid.shape {
        Shape::Box { size } => Shape::Box {
            size: size.add_scalar(2.0 * by),
        },
        Shape::Sphere { radius } => Shape::Sphere {
            radius: radius + by,
        },
        Shape::Cylinder { radius, height } => Shape::Cylinder {
            radius: radius + by,
            height: height + 2.0 * by,
        },
        Shape::Capsule { radius, height } => Shape::Capsule {
            radius: radius + by,
            height: height + 2.0 * by,
        },
    };
    Solid { shape, ..*solid }
}

fn some_way(rng: &mut Rng) -> Vector3<f64> {
    loop {
        let way = Vector3::from_fn(|_, _| between(rng, -1.0, 1.0));
        if (0.1..1.0).contains(&way.norm()) {
            return way.normalize();
        }
    }
}

fn cast<T: Float>(
    world: &World,
    from: &Point3<T>,
    along: &Vector3<T>,
    max: T,
) -> Option<RayHit<T>> {
    world.cast_ray(from, along, max).expect("the ray is fine")
}

/// Casts so many rays at one kind of shape, from up to 30 m away.
fn rays_at<T: Float>(kind: usize, count: usize) {
    // How far off a ray may be, in metres. An `f32` is rounded to this much
    // where a solid is, and half as much again in its range.
    let rounding = T::default_epsilon().to_f64() * 64.0;
    let off = 1e-9 + rounding;
    let mut rng = Rng::new(1).named("rays").child(kind as u64);
    let mut hits = 0;
    for i in 0..count {
        let rotation = some_turn(&mut rng, Turn::ALL[i % 3]);
        // High up, so that the floor is behind it.
        let at = Vector3::from_fn(|axis, _| between(&mut rng, 0.0, 10.0) + [0.0, 0.0, 40.0][axis]);
        let solid = Solid {
            shape: some_shape(&mut rng, kind),
            at: Transform3::new(rotation, at),
        };
        let solid = solid.cast::<T>().cast::<f64>();
        let mut world = World::new();
        let id = world.add(solid.cast::<T>()).expect("it makes sense");

        // At a place in the ball around the solid, or a little out of it.
        let reach =
            solid.extent(&Vector3::x()) + solid.extent(&Vector3::y()) + solid.extent(&Vector3::z());
        let target = solid.at.translation + some_way(&mut rng) * between(&mut rng, 0.0, reach);
        let mut along = some_way(&mut rng);
        if i % 4 < 2 {
            along.z = 0.0;
        }
        let along = along.normalize();
        let from = Point3::from(target - along * between(&mut rng, 0.0, 30.0));
        let (from, along) = (from.map(T::lit), along.map(T::lit));

        let hit = cast(&world, &from, &along, T::lit(100.0));
        let hit = hit.filter(|hit| hit.solid != SolidId::GROUND);
        // What was asked in an `f32`, and not what was meant.
        let (from, along) = (from.map(T::to_f64), along.map(T::to_f64).normalize());
        match (meets(&solid, &from, &along), hit) {
            (Some(far), Some(hit)) => {
                let wrong = (hit.range.to_f64() - far).abs();
                // A ray that runs along a surface meets it anywhere there.
                let (sooner, later) = (
                    meets(&resized(&solid, off), &from, &along),
                    meets(&resized(&solid, -off), &from, &along),
                );
                let fits = hit.range.to_f64() >= sooner.expect("it is larger") - off
                    && later.is_none_or(|later| hit.range.to_f64() <= later + off);
                assert!(fits, "{solid:?} {from:?} {along:?}: off by {wrong:e}");
                assert_eq!(hit.solid, id);
                hits += 1;
                let normal = hit.normal.map(T::to_f64);
                match far > off {
                    true => {
                        assert!((normal.norm() - 1.0).abs() < 1e-12 + rounding);
                        assert!(normal.dot(&along) <= 1e-6, "{solid:?} {normal:?} {along:?}");
                        faces_out(&solid, &(from + along * far), &normal);
                    }
                    // It starts inside.
                    false if far == 0.0 => assert_eq!(normal, Vector3::zeros()),
                    false => {}
                }
            }
            (None, None) => {}
            // Only a graze may go either way.
            (Some(_), None) => assert_eq!(meets(&resized(&solid, -off), &from, &along), None),
            (None, Some(_)) => assert!(meets(&resized(&solid, off), &from, &along).is_some()),
        }
    }
    assert!(hits > count / 4, "{hits}");
}

/// A step out along the normal leaves the solid, and a step in enters it. At
/// an edge or a corner the step in may leave it by the other side.
fn faces_out(solid: &Solid<f64>, place: &Point3<f64>, normal: &Vector3<f64>) {
    let step = 1e-3;
    let out = place + normal * step;
    assert_ne!(
        meets(solid, &out, &Vector3::x()),
        Some(0.0),
        "{solid:?} at {place:?}, {normal:?}"
    );
    // The way out from there is the normal again, and it is as long.
    let back = meets(solid, &out, &-normal).expect("it is there");
    assert!(back <= step * 1.01, "{solid:?} at {place:?}, {normal:?}");
}

#[test]
#[cfg_attr(target_family = "wasm", ignore = "it has no threads")]
fn a_ray_meets_each_shape_where_its_closed_form_says() {
    std::thread::scope(|scope| {
        for kind in 0..4 {
            scope.spawn(move || rays_at::<f32>(kind, 4000));
            scope.spawn(move || rays_at::<f64>(kind, 4000));
        }
    });
}

#[test]
#[ignore = "takes half a minute with --release and far longer without"]
fn millions_of_rays_meet_each_shape_where_its_closed_form_says() {
    std::thread::scope(|scope| {
        for kind in 0..4 {
            scope.spawn(move || rays_at::<f32>(kind, 4_000_000));
            scope.spawn(move || rays_at::<f64>(kind, 4_000_000));
        }
    });
}

#[test]
fn no_ray_goes_through_a_cylinder() {
    // Parry3d 0.31.1 finds nothing along either of these.
    let from = Point3::new(0.0, 0.0, 0.3);
    for (radius, x, angle) in [
        (2.0, 5.0, 12.75_f64.to_radians()),
        (
            0.08835314409495448,
            3.437562713355186,
            -0.007548058978831656,
        ),
    ] {
        let shape = Shape::Cylinder {
            radius,
            height: 1.0,
        };
        let at = Transform3::from_translation(x, 0.0, 0.5);
        let mut world = World::new();
        world.add(Solid { shape, at }).expect("it makes sense");
        let along = Rotation::from_euler_angles(0.0, 0.0, angle) * Vector3::x();
        let right = meets(&Solid { shape, at }, &from, &along).expect("it goes in");
        let hit = cast(&world, &from, &along, 30.0).expect("it is in the way");
        assert!((hit.range - right).abs() < 1e-9, "{} {right}", hit.range);

        let to = from + along * 4.4376;
        assert!(!world.is_segment_free(&from, &to));
        let hit = world.first_hit(&from, &to).expect("it is in the way");
        assert!(((hit - from).norm() - right).abs() < 1e-9);
    }
}

#[test]
fn a_ray_from_a_surface_is_at_it_and_only_the_floor_lets_it_go() {
    for kind in 0..4 {
        let shape = match kind {
            0 => Shape::Box {
                size: Vector3::new(2.0, 2.0, 2.0),
            },
            1 => Shape::Sphere { radius: 1.0 },
            2 => Shape::Cylinder {
                radius: 1.0,
                height: 2.0,
            },
            _ => Shape::Capsule {
                radius: 1.0,
                height: 4.0,
            },
        };
        let mut world = World::new();
        let at = Transform3::from_translation(2.0, 0.0, 2.0);
        let id = world.add(Solid { shape, at }).expect("it makes sense");
        for along in [Vector3::x(), -Vector3::x(), Vector3::y()] {
            let hit = cast(&world, &Point3::new(3.0, 0.0, 2.0), &along, 5.0);
            let here = RayHit {
                range: 0.0,
                normal: Vector3::zeros(),
                solid: id,
            };
            assert_eq!(hit, Some(here), "{shape:?} {along:?}");
        }
    }
}

#[test]
fn of_many_solids_the_nearest_is_met() {
    fn check<T: Float>() {
        let (mut ground, mut solids) = (0, 0);
        for seed in 0..5 {
            let world = some_world::<T>(seed, 40, 20.0);
            let mut rng = Rng::new(seed).named("looks");
            for _ in 0..1000 {
                let from = Point3::new(
                    T::lit(between(&mut rng, 0.0, 20.0)),
                    T::lit(between(&mut rng, 0.0, 20.0)),
                    T::lit(between(&mut rng, 0.0, 3.0)),
                );
                let along = some_way(&mut rng).map(T::lit);
                let hit = cast(&world, &from, &along, T::lit(15.0));

                // Every solid in turn, and the floor.
                let (from, along) = (from.map(T::to_f64), along.map(T::to_f64).normalize());
                let each = world
                    .solids()
                    .filter_map(|(id, solid)| Some((id, meets(solid, &from, &along)?)));
                let floor = (along.z < 0.0).then(|| (SolidId::GROUND, from.z / -along.z));
                let nearest = each.chain(floor).filter(|(_, far)| *far < 15.0);
                let nearest = nearest.min_by(|one, other| one.1.total_cmp(&other.1));

                let off = 1e-6 + T::default_epsilon().to_f64() * 64.0;
                let found = hit.map(|hit| (hit.solid, hit.range.to_f64()));
                match (nearest, found) {
                    (Some((id, far)), Some((found, range))) => {
                        // Two that overlap may be met at the same place.
                        assert!((far - range).abs() < 1e-3, "{far} {range}");
                        assert!(found == id || (far - range).abs() < off);
                        match id == SolidId::GROUND {
                            true => ground += 1,
                            false => solids += 1,
                        }
                    }
                    (None, None) => {}
                    other => panic!("{from:?} {along:?}: {other:?}"),
                }
            }
        }
        assert!(ground > 400 && solids > 400, "{ground} {solids}");
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn the_floor_is_met_from_above_and_not_from_on_it() {
    fn check<T: Float>() {
        let l = T::lit;
        let world = World::new();
        let up = |z: f64| Point3::new(l(1.0), l(2.0), l(z));
        let down = Vector3::new(l(3.0), l(0.0), l(-4.0));
        // Three across and four down are five along.
        let hit = cast(&world, &up(2.0), &down, l(10.0)).expect("it goes down");
        assert!((hit.range - l(2.5)).abs() < l(1e-6));
        assert_eq!((hit.normal, hit.solid), (Vector3::z(), SolidId::GROUND));
        // Not as far as that.
        assert_eq!(cast(&world, &up(2.0), &down, l(2.4)), None);
        // It hides what is below it.
        let mut sunken = Solid::block([l(9.0), l(9.0), l(1.0)], l(1.0), l(2.0), T::zero());
        sunken.at.translation.z = l(-2.0);
        let mut over = World::new();
        over.add(sunken).expect("it makes sense");
        assert_eq!(cast(&over, &up(2.0), &down, l(10.0)), Some(hit));
        // Along it, and off it.
        for along in [Vector3::x(), Vector3::z()] {
            assert_eq!(cast(&world, &up(0.0), &along, T::INFINITY), None);
            assert_eq!(cast(&world, &up(2.0), &along, T::INFINITY), None);
        }
        // Into it, and in it. No surface has been met then.
        let hit = cast(&world, &up(0.0), &down, l(1.0)).expect("it goes in");
        assert_eq!((hit.range, hit.normal), (T::zero(), Vector3::zeros()));
        let hit = cast(&world, &up(-0.1), &Vector3::z(), l(1.0)).expect("it is in");
        assert_eq!((hit.range, hit.normal), (T::zero(), Vector3::zeros()));
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn a_ray_along_a_side_or_at_an_edge_is_no_trouble() {
    // A box from 1 to 3 along x, from -1 to 1 along y, and 2 m high.
    let mut world = World::new();
    world
        .add(Solid::block([2.0, 2.0, 2.0], 2.0, 0.0, 0.0))
        .unwrap();
    let at = |y, z| cast(&world, &Point3::new(0.0, y, z), &Vector3::x(), 9.0);
    // Touching is in the way, as everywhere.
    for (y, z) in [(1.0, 1.0), (-1.0, 1.0), (0.0, 2.0), (1.0, 2.0), (0.0, 0.0)] {
        assert_eq!(at(y, z).expect("it touches").range, 1.0, "{y} {z}");
    }
    for (y, z) in [(1.0 + 1e-9, 1.0), (0.0, 2.0 + 1e-9), (-1.0 - 1e-9, 0.5)] {
        assert_eq!(at(y, z), None, "{y} {z}");
    }
}

#[test]
fn a_direction_may_have_any_length() {
    let mut world = World::new();
    world
        .add(Solid::block([1.0, 1.0, 1.0], 5.0, 0.0, 0.0))
        .unwrap();
    let from = Point3::new(0.0, 0.0, 0.5);
    for long in [1e-300, 0.1, 1.0, 7.0, 1e300] {
        let hit = cast(&world, &from, &(Vector3::x() * long), 10.0).expect("it is there");
        assert_eq!(hit.range, 4.5, "{long}");
    }
}

#[test]
fn what_makes_no_sense_is_refused() {
    let mut world = World::new();
    let post = Solid {
        shape: Shape::Cylinder {
            radius: 0.1,
            height: 1.0,
        },
        at: Transform3::from_translation(2.0, 0.0, 0.5),
    };
    let id = world.add(post).unwrap();
    // A capsule that is lower than its ends, and a place that is no number.
    let low = Shape::Capsule {
        radius: 1.0,
        height: 1.5,
    };
    let nowhere = Transform3::from_translation(f64::NAN, 0.0, 0.0);
    for solid in [
        Solid { shape: low, ..post },
        Solid {
            at: nowhere,
            ..post
        },
    ] {
        let error = world.add(solid).unwrap_err();
        // As text, for no NaN is like another.
        assert_eq!(error.to_string(), solid.validate().unwrap_err().to_string());
    }
    // The world is as it was.
    assert_eq!(world.solids().collect::<Vec<_>>(), [(id, &post)]);
    assert_eq!(world.solid(id), Some(&post));
    assert_eq!(world.solid(SolidId::GROUND), None);

    let (from, along) = (Point3::new(0.0, 0.0, 0.5), Vector3::x());
    let refused = |from, along, range| world.cast_ray(&from, &along, range).unwrap_err();
    let not_finite = |part, place, value| Error::Core(CoreError::NotFinite { part, place, value });
    let far = Point3::new(0.0, f64::INFINITY, 0.0);
    assert_eq!(
        refused(far, along, 9.0),
        not_finite("from", 2, f64::INFINITY)
    );
    let way = Vector3::new(1.0, 0.0, f64::INFINITY);
    assert_eq!(
        refused(from, way, 9.0),
        not_finite("direction", 3, f64::INFINITY)
    );
    assert_eq!(refused(from, Vector3::zeros(), 9.0), Error::NoDirection);
    assert_eq!(refused(from, along, -1.0), Error::NotARange { range: -1.0 });
    let text = refused(from, along, f64::NAN).to_string();
    assert!(text.ends_with("and this one NaN"), "{text}");
}

#[test]
fn an_f32_solid_is_held_as_it_was_given() {
    let turn = Rotation::<f32>::from_euler_angles(0.1, 0.2, 0.3);
    let solid = Solid {
        shape: Shape::Box {
            size: Vector3::new(0.1_f32, 0.2, 0.3),
        },
        at: Transform3::new(turn, Vector3::new(0.1, 0.2, 0.3)),
    };
    let mut world = World::new();
    let id = world.add(solid).unwrap();
    assert_eq!(world.solid(id), Some(&solid.cast::<f64>()));
}
