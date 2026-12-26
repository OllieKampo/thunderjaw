use std::f64::consts::{FRAC_PI_2, PI, TAU};
use thunderjaw_core::*;
use thunderjaw_sim::*;
use thunderjaw_sim::Error;

fn ms(n: i64) -> Duration { Duration::from_millis(n) }
fn order<T: Float>(f: f64, s: f64, u: f64, t: f64) -> Action<T> {
    Action::Velocity(VelocityCommand { forward: T::lit(f), sideways: T::lit(s), up: T::lit(u), turn: T::lit(t) })
}
fn run<T: Float>(robot: &mut dyn Robot<T>, world: &World, secs: f64, dt: Duration) -> Option<(f64, Touch<T>)> {
    for i in 0..Duration::from_secs(secs).div_steps(dt) {
        if let Some(t) = robot.advance(world, dt).unwrap() { return Some((i as f64 * dt.as_secs::<f64>(), t)); }
    }
    None
}
fn at(x: f64, y: f64, z: f64) -> Transform3 { Transform3::from_translation(x, y, z) }

#[test]
fn diff_drive_arc() {
    fn check<T: Float>(tolerance: f64) {
        let world = World::new();
        for dt in [ms(1), ms(10)] {
            let mut limits = Limits::<T>::default();
            limits.acceleration = T::lit(1e6);
            limits.turn_acceleration = T::lit(1e6);
            let mut r = Kinematic::new(DiffDrive { limits, ..DiffDrive::default() }, Transform3::<T>::identity());
            r.command(&order(0.5, 0.3, 0.1, 0.5)).unwrap();
            assert!(run(&mut r, &world, PI, dt).is_none());
            // radius 1, a quarter turn: to (1, 1)
            let steps = (PI / dt.as_secs::<f64>()).floor() * dt.as_secs::<f64>() * 0.5;
            let p = r.state().pose;
            let e = (p.translation.x.to_f64() - steps.sin()).abs().max((p.translation.y.to_f64() - (1.0 - steps.cos())).abs());
            println!("arc {:?} {} err {e:e}", std::any::type_name::<T>(), dt.as_nanos());
            assert!(e < tolerance);
        }
    }
    check::<f64>(1e-11);
    check::<f32>(1e-3);
}

#[test]
fn wheel_limit_keeps_curve() {
    let world = World::new();
    let mut r = Kinematic::new(DiffDrive::default(), at(0.0, 0.0, 0.0));
    r.command(&order(1.0, 0.0, 0.0, 2.0)).unwrap();
    run(&mut r, &world, 3.0, ms(1));
    let t = r.state().twist;
    println!("{t:?}");
    assert!((t.linear.x / t.angular.z - 0.5).abs() < 1e-9);
    assert!((t.linear.x + t.angular.z * 0.15 - 1.0).abs() < 1e-9);
}

#[test]
fn wall_stops() {
    let mut world = World::new();
    let wall = world.add(Solid::block([0.2, 4.0, 1.0], 2.0, 0.0, 0.0));
    let mut r = Kinematic::new(DiffDrive::default(), at(0.0, 0.0, 0.0));
    r.command(&order(1.0, 0.0, 0.0, 0.0)).unwrap();
    let (when, touch) = run(&mut r, &world, 5.0, ms(2)).unwrap();
    println!("{when} {touch:?} x {}", r.state().pose.translation.x);
    assert_eq!(touch.solid, wall);
    assert!((r.state().pose.translation.x - 1.7).abs() < 0.003);
    assert!((touch.normal - Vector3::new(-1.0, 0.0, 0.0)).norm() < 1e-6);
    assert_eq!(r.state().twist, Twist3::zero());
    r.command(&order(-1.0, 0.0, 0.0, 0.0)).unwrap();
    assert!(run(&mut r, &world, 1.0, ms(2)).is_none());
    assert!(r.state().pose.translation.x < 1.0);
    assert!(r.command(&Action::Thrusts([0.0; 4])).is_err());
}

#[test]
fn car_and_omni() {
    let world = World::new();
    let mut car = Kinematic::new(Ackermann::default(), at(0.0, 0.0, 0.0));
    car.command(&order(1.0, 0.0, 0.0, 9.0)).unwrap();
    run(&mut car, &world, 3.0, ms(1));
    let t = car.state().twist;
    assert!((t.linear.x / t.angular.z - 0.5 / 0.6f64.tan()).abs() < 1e-9, "minimum radius");
    car.command(&order(-0.5, 0.0, 0.0, 0.3)).unwrap();
    run(&mut car, &world, 3.0, ms(1));
    assert!((car.state().twist.angular.z - 0.3).abs() < 1e-9 && car.state().twist.linear.x == -0.5);
    car.command(&Action::Stop).unwrap();
    run(&mut car, &world, 3.0, ms(1));
    assert_eq!(car.state().twist, Twist3::zero());

    let mut omni = Kinematic::new(Omni::default(), at(0.0, 0.0, 0.0));
    omni.command(&order(0.0, 0.5, 0.0, 0.0)).unwrap();
    run(&mut omni, &world, 2.0, ms(1));
    let p = omni.state().pose.translation;
    println!("omni {p:?} acc {:?}", omni.state().acceleration);
    assert!(p.x == 0.0 && (p.y - (0.5 * 1.75 + 0.0625)).abs() < 1e-3);
}

#[test]
fn quadrotor() {
    fn fly<T: Float>(order: Action<T>, secs: f64, dt: Duration) -> BodyState<T> {
        let mut q = Flying::new(Quadrotor::default(), Transform3::from_translation(T::zero(), T::zero(), T::lit(5.0)));
        q.command(&order).unwrap();
        assert!(run(&mut q, &World::new(), secs, dt).is_none());
        *q.state()
    }
    fn check<T: Float>(tol: f64) {
        for dt in [1, 2, 5, 10] {
            let dt = ms(dt);
            let s = fly::<T>(order(0.0, 0.0, 0.0, 0.0), 5.0, dt);
            let z = s.pose.translation.z.to_f64();
            assert!((z - 5.0).abs() < tol, "hover {z}");
            let s = fly::<T>(order(0.0, 0.0, 1.0, 0.0), 4.0, dt);
            assert!((s.velocity().z.to_f64() - 1.0).abs() < tol, "climb {:?}", s.velocity());
            let s = fly::<T>(order(2.0, 1.0, 0.5, 0.0), 6.0, dt);
            let v = s.velocity().map(|v| v.to_f64());
            println!("{} dt {} v {v:?} z {}", std::any::type_name::<T>(), dt.as_nanos(), s.pose.translation.z);
            assert!((v - Vector3::new(2.0, 1.0, 0.5)).norm() < tol, "cruise {v:?}");
            let s = fly::<T>(order(1.0, 0.0, 0.0, 0.5), 6.0, dt);
            let yaw = s.pose.to_planar().angle.to_f64();
            let v = s.velocity().map(|v| v.to_f64());
            let speed = v.xy().norm();
            println!("   turning: yaw {yaw} rate {} speed {speed} side-slip {}", s.twist.angular.z, wrap_angle(v.y.atan2(v.x) - yaw));
            assert!((s.twist.angular.z.to_f64() - 0.5).abs() < 0.02 && (speed - 1.0).abs() < 0.01);
            assert!(wrap_angle(v.y.atan2(v.x) - yaw).abs() < 0.02);
        }
    }
    check::<f64>(1e-3);
    check::<f32>(1e-2);
    let hover = fly::<f64>(Action::Thrusts([9.81 / 4.0; 4]), 5.0, ms(2));
    assert!((hover.pose.translation.z - 5.0).abs() < 1e-9);
    // Free fall against the closed form with linear drag.
    let mut q = Flying::new(Quadrotor::default(), at(0.0, 0.0, 50.0));
    q.command(&Action::Thrusts([0.0; 4])).unwrap();
    run(&mut q, &World::new(), 1.0, ms(1));
    let k = 0.1; let v = 9.81 / k * (1.0 - (-k * 1.0f64).exp());
    println!("fall {} vs {v}", q.state().velocity().z);
    assert!((q.state().velocity().z + v).abs() < 1e-2);
    // One rotor stronger: which way does it tip?  front left up -> roll to the right, nose up
    let mut q = Flying::new(Quadrotor::default(), at(0.0, 0.0, 50.0));
    q.command(&Action::Thrusts([2.6, 2.45, 2.45, 2.45])).unwrap();
    run(&mut q, &World::new(), 0.05, ms(1));
    println!("front left stronger: {:?}", q.state().twist.angular);
    assert!(q.state().twist.angular.x > 0.0 && q.state().twist.angular.y < 0.0);
    // Lands and stays on the ground
    let mut q = Flying::new(Quadrotor::default(), at(0.0, 0.0, 1.0));
    q.command(&order(0.0, 0.0, -0.5, 0.0)).unwrap();
    let (when, touch) = run(&mut q, &World::new(), 5.0, ms(2)).unwrap();
    println!("landed {when} {touch:?} z {}", q.state().pose.translation.z);
    assert_eq!(touch.solid, SolidId::GROUND);
    // big upset recovers
    let mut q = Flying::new(Quadrotor::default(), Transform3::new(Rotation::from_euler_angles(2.5, 0.3, 1.0), Vector3::new(0.0, 0.0, 50.0)));
    q.command(&order(0.0, 0.0, 0.0, 0.0)).unwrap();
    run(&mut q, &World::new(), 6.0, ms(2));
    println!("upset: {:?} {:?}", q.state().velocity(), q.state().pose);
    assert!(q.state().velocity().norm() < 1e-3);
}

#[test]
fn world_queries() {
    let mut w = World::new();
    let b = w.add(Solid::block([1.0, 2.0, 1.0], 3.0, 0.0, 0.0));
    let c = w.add(Solid::new(Shape::Cylinder { radius: 0.5, height: 2.0 }, at(0.0, 4.0, 1.0)));
    let s = w.add(Solid::new(Shape::Sphere { radius: 0.5 }, at(0.0, -4.0, 0.5)));
    let k = w.add(Solid::new(Shape::Capsule { radius: 0.25, height: 2.0 }, at(-4.0, 0.0, 1.0)));
    let ray = |x: f64, y: f64, z: f64| w.cast_ray(&Point3::new(0.0, 0.0, 0.5), &Vector3::new(x, y, z), 20.0);
    let hit = |h: Option<RayHit>, id, r: f64| { let h = h.unwrap(); assert_eq!(h.solid, id); assert!((h.range - r).abs() < 1e-4, "{h:?}"); };
    hit(ray(1.0, 0.0, 0.0), b, 2.5);
    hit(ray(0.0, 1.0, 0.0), c, 3.5);
    hit(ray(0.0, -1.0, 0.0), s, 3.5);
    hit(ray(-1.0, 0.0, 0.0), k, 3.75);
    hit(ray(0.0, 0.0, -1.0), SolidId::GROUND, 0.5);
    assert!(ray(0.0, 0.0, 1.0).is_none());
    // cylinder stands up: seen at 1.9 m, not at 2.1 m
    let up = |z: f64| w.cast_ray(&Point3::new(-9.0, -9.0, z), &Vector3::new(0.0, 0.6, 0.8), 2.0);
    assert!(up(0.0).is_none() && up(-0.1).unwrap().solid == SolidId::GROUND);
    let high = |z: f64| w.cast_ray(&Point3::new(0.0, 0.0, z), &Vector3::y(), 20.0);
    assert!(high(1.9).is_some() && high(2.1).is_none());
    // f32 asks the same world
    let h = w.cast_ray(&Point3::new(0.0f32, 0.0, 0.5), &Vector3::x(), 20.0f32).unwrap();
    assert_eq!(h.range, 2.5f32);
    // 2D
    let p = |x: f64, y: f64| Point2::new(x, y);
    assert!((w.clearance(&p(0.0, 0.0)).unwrap() - 2.5).abs() < 1e-6);
    assert!(!w.is_free(&p(3.0, 0.0)) && w.is_free(&p(0.0, 0.0)));
    assert!(!w.is_segment_free(&p(0.0, 0.0), &p(6.0, 0.0)) && w.is_segment_free(&p(0.0, 0.0), &p(2.4, 0.0)));
    let f = w.first_hit(&p(0.0, 0.0), &p(6.0, 0.0)).unwrap();
    println!("2D first hit {f:?}");
    assert!((f.x - 2.5).abs() < 1e-3);
    let f = w.first_hit(&p(0.0, 0.0), &p(0.0, 8.0)).unwrap();
    println!("2D cylinder {f:?}"); assert!((f.y - 3.5).abs() < 1e-3);
    // 3D
    assert!((w.clearance(&Point3::new(0.0, 0.0, 0.5)).unwrap() - 0.5f64).abs() < 1e-12);
    assert!(!w.is_free(&Point3::new(0.0, 0.0, -0.1f64)));
    // a high beam does not block 2D travel under it
    w.add(Solid::new(Shape::Box { size: Vector3::new(1.0, 10.0, 0.2) }, at(-2.0, 0.0, 1.5)));
    assert!(w.is_segment_free(&p(0.0, 0.0), &p(-3.0, 0.0)));
    // moving
    w.place(b, at(10.0, 0.0, 0.5));
    let h = w.cast_ray(&Point3::new(0.0, 0.0, 0.5), &Vector3::x(), 20.0f64).unwrap();
    assert!((h.range - 9.5).abs() < 1e-9 && h.solid == b);
}

/// The tree gives what a look at every solid gives.
#[test]
fn tree_matches_brute_force() {
    let mut rng = Rng::new(3);
    let mut w = World::new();
    let mut one_by_one = vec![];
    for _ in 0..200 {
        let mut u = |a: f64, b: f64| a + (b - a) * rng.uniform::<f64>();
        let s = Solid::block([u(0.2, 1.5), u(0.2, 1.5), u(0.5, 2.0)], u(-20.0, 20.0), u(-20.0, 20.0), u(0.0, 3.0));
        w.add(s);
        let mut alone = World::new(); alone.add(s); one_by_one.push(alone);
    }
    let mut worst = 0.0f64;
    for _ in 0..300 {
        let mut u = |a: f64, b: f64| a + (b - a) * rng.uniform::<f64>();
        let p = Point2::new(u(-20.0, 20.0), u(-20.0, 20.0));
        let q = Point2::new(u(-20.0, 20.0), u(-20.0, 20.0));
        let best = one_by_one.iter().map(|o| o.clearance(&p).unwrap()).fold(f64::MAX, f64::min);
        worst = worst.max((best - w.clearance(&p).unwrap()).abs());
        if best > 0.0 {
            let all = w.first_hit(&p, &q).map_or(f64::MAX, |h| (h - p).norm());
            let each = one_by_one.iter().filter_map(|o| o.first_hit(&p, &q)).map(|h| (h - p).norm()).fold(f64::MAX, f64::min);
            assert!((all - each).abs() < 1e-9 || all == each, "{all} {each}");
        }
        let (o, d) = (Point3::new(p.x, p.y, 0.4), Vector3::new(q.x, q.y, 0.0).normalize());
        let all = w.cast_ray(&o, &d, 100.0).map(|h| h.range);
        let each = one_by_one.iter().filter_map(|w| w.cast_ray(&o, &d, 100.0)).map(|h| h.range).fold(f64::MAX, f64::min);
        assert!(all.unwrap_or(f64::MAX) == each);
    }
    assert!(worst < 1e-9, "{worst}");
}

#[test]
fn routes_targets_movers() {
    let c = |t, x, y| (ms(t), Point3::new(x, y, 0.0));
    let r = Route::Corners { corners: vec![c(0, 0.0, 0.0), c(1000, 1.0, 0.0), c(3000, 1.0, 1.0)], looped: false };
    assert!((r.at(ms(500)).0 - Point3::new(0.5, 0.0, 0.0)).norm() < 1e-12);
    assert!((r.at(ms(2000)).0 - Point3::new(1.0, 0.5, 0.0)).norm() < 1e-12 && (r.at(ms(2000)).1.y - 0.5f64).abs() < 1e-12);
    assert_eq!(r.at(ms(9000)), (Point3::new(1.0, 1.0, 0.0), Vector3::zeros()));
    // spread of the wander does not depend on the step
    for step in [1, 20] {
        let mut s = Simulation::<f64>::new(World::new(), ms(step), 5);
        for _ in 0..400 { s.add_target(Point3::origin(), Vector3::new(1.0, 0.0, 0.0), TargetMotion::Wander { turn: 0.0, push: 0.2 }); }
        s.run(ms(4000)).unwrap();
        let v = s.targets().iter().map(|t| (t.velocity.x - 1.0).powi(2)).sum::<f64>() / 400.0;
        println!("step {step}: velocity deviation {} (0.4 expected)", v.sqrt());
        assert!((v.sqrt() - 0.4).abs() < 0.05);
    }
    // a person walks toward a parked robot
    for (reactivity, meets) in [(0.0, true), (0.5, true), (1.0, false)] {
        let mut s = Simulation::<f64>::new(World::new(), ms(10), 5);
        s.add_robot("rover", Kinematic::new(DiffDrive::default(), at(5.0, 0.0, 0.0))).unwrap();
        s.add_mover(Figure::Person { height: 1.8 }, Route::Straight { from: Point3::origin(), velocity: Vector3::new(1.2, 0.0, 0.0) }, reactivity);
        let (mut hit, mut closest) = (None, f64::MAX);
        for _ in 0..1000 {
            let r = s.step().unwrap();
            if hit.is_none() && !r.collisions.is_empty() { hit = Some(r.time); }
            closest = closest.min((s.movers()[0].position.x - 5.0).abs());
        }
        println!("reactivity {reactivity}: first hit {hit:?}, closest {closest}");
        assert_eq!(hit.is_some(), meets);
        assert_eq!(s.world().solids().count(), 3);
    }
    // legs seen by a low beam, swinging
    let mut s = Simulation::<f64>::new(World::new(), ms(10), 5);
    s.add_mover(Figure::Person { height: 1.8 }, Route::Straight { from: Point3::new(3.0, 0.0, 0.0), velocity: Vector3::new(0.0, 0.0, 0.0) }, 0.0);
    let widths = |s: &Simulation| (-60..=60).map(|i| { let a = i as f64 * 0.005; s.world().cast_ray(&Point3::new(0.0, 0.0, 0.3), &Vector3::new(a.cos(), a.sin(), 0.0), 10.0).is_some() }).collect::<Vec<_>>();
    let seen = widths(&s); let runs = seen.windows(2).filter(|w| !w[0] && w[1]).count();
    println!("leg-high beam sees {runs} separate things"); assert_eq!(runs, 2);
}

#[test]
fn generated_worlds() {
    let kinds = [
        ("warehouse", Place::Warehouse { aisle_width: 2.0, shelf_depth: 1.0 }, [30.0, 20.0]),
        ("office", Place::Office { rooms: [5, 4], door_width: 1.0 }, [25.0, 20.0]),
        ("hall", Place::Hall { crates: 60 }, [20.0, 20.0]),
    ];
    for (name, place, size) in kinds {
        let started = std::time::Instant::now();
        let (mut ok, mut solids) = (0, 0);
        for seed in 0..50 {
            let g = WorldGen { place: place.clone(), size, seed, robot_radius: 0.3 };
            match (g.build(), g.build()) {
                (Ok(a), Ok(b)) => {
                    ok += 1; solids += a.world.solids().count();
                    assert!(a.world.solids().map(|s| *s.1).eq(b.world.solids().map(|s| *s.1)));
                    assert!(a.world.clearance(&a.start).unwrap() > 0.3 && a.world.clearance(&a.goal).unwrap() > 0.3);
                }
                (Err(Error::NoWayThrough { seed: s }), Err(_)) => assert_eq!(s, seed),
                _ => panic!(),
            }
        }
        println!("{name}: {ok}/50 seeds have a way through, {} solids each, {:?} per build", solids / ok.max(1), started.elapsed() / 100);
        assert!(ok > 25);
    }
}

#[test]
fn clock_and_pacer() {
    let c = Clock::new(ms(1));
    assert_eq!(c.steps_between(10.0).unwrap(), 100);
    assert!(c.steps_between(300.0).is_err() && c.steps_between(5000.0).is_err());
    let mut p = Pacer::default();
    let total: i64 = (0..60).map(|_| p.steps(Duration::from_nanos(16_666_667), ms(2))).sum();
    assert_eq!(total, 500);
    p.command(ClockCommand::Pause);
    assert_eq!(p.steps(ms(100), ms(2)), 0);
    p.command(ClockCommand::Advance(ms(6)));
    assert_eq!(p.steps(ms(100), ms(2)), 3);
    p.command(ClockCommand::Resume); p.command(ClockCommand::Speed(4.0));
    assert_eq!(p.steps(ms(100), ms(2)), 200);
}

#[test]
fn whole_run_repeats() {
    let a = thunderjaw_sim_check::busy_run(); let b = thunderjaw_sim_check::busy_run();
    println!("fingerprint {:016x} {:016x}", a.0, a.1);
    assert_eq!(a, b);
}

#[test]
fn simulation_api() {
    let mut s = Simulation::<f64>::new(World::new(), ms(2), 1);
    let r = s.add_robot("rover", Kinematic::new(DiffDrive::default(), at(1.0, 0.0, 0.0))).unwrap();
    assert!(s.add_robot("rover", Flying::new(Quadrotor::default(), at(0.0, 0.0, 1.0))).is_err());
    assert!(matches!(s.send(r, Action::Goal(at(0.0, 0.0, 0.0))), Err(Error::NeedsNavigator)));
    assert!(matches!(s.send(RobotId(9), Action::Stop), Err(Error::NoSuchRobot(_))));
    s.send(r, order(1.0, 0.0, 0.0, 0.0)).unwrap();
    s.run(ms(1000)).unwrap();
    assert_eq!(s.clock().now().as_nanos(), 1_000_000_000);
    let f = s.frames().between(FrameId::WORLD, FrameId::named("rover")).unwrap();
    assert_eq!(f, s.robot(r).unwrap().state().pose);
    let _ = FRAC_PI_2 + TAU;
}

#[test]
fn one_bump_one_report() {
    let mut w = World::new(); w.add(Solid::block([0.2, 4.0, 1.0], 1.0, 0.0, 0.0));
    let mut s = Simulation::<f64>::new(w, ms(2), 1);
    let r = s.add_robot("rover", Kinematic::new(DiffDrive::default(), at(0.0, 0.0, 0.0))).unwrap();
    let mut count = 0;
    for speed in [1.0, -0.5, 1.0] {
        s.send(r, order(speed, 0.0, 0.0, 0.0)).unwrap();
        for _ in 0..1500 { let n = s.step().unwrap().collisions.len(); count += n; }
    }
    assert_eq!(count, 2);
}
