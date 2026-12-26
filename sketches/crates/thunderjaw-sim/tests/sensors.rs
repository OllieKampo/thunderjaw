use thunderjaw_core::*;
use thunderjaw_sim::{
    BeaconReceiver, Beam, BodyState, DepthCamera, Detector, DiffDrive, Faults, FootSwitches, Gps,
    GpsDrift, Imu, ImuNoise, JointEncoders, Kinematic, Lidar2, Lidar3, OdometryNoise, Omni, Outage,
    Robot, Shape, Simulation, Slip, Solid, Touch, View, WheelOdometry, World,
};

fn ms(ms: i64) -> Duration { Duration::from_millis(ms) }
fn at<T: Float>(x: f64, y: f64, z: f64) -> Transform3<T> {
    Transform3::from_translation(T::lit(x), T::lit(y), T::lit(z))
}
fn turned(yaw: f64, x: f64, y: f64, z: f64) -> Transform3 {
    Transform3::new(Rotation::from_euler_angles(0.0, 0.0, yaw), Vector3::new(x, y, z))
}
fn go(forward: f64, turn: f64) -> Action { Action::Velocity(VelocityCommand { forward, turn, ..Default::default() }) }
/// Mean and standard deviation.
fn spread(v: &[f64]) -> (f64, f64) {
    let mean = v.iter().sum::<f64>() / v.len() as f64;
    (mean, (v.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / v.len() as f64).sqrt())
}
fn near(a: f64, b: f64, by: f64) { assert!((a - b).abs() <= by, "{a} is not within {by} of {b}"); }
fn still(world: World, seed: u64) -> (Simulation, RobotId) {
    let mut s = Simulation::new(world, ms(10), seed);
    let r = s.add_robot("rover", Kinematic::new(Omni::default(), at(0.0, 0.0, 0.0))).unwrap();
    (s, r)
}
/// Four walls whose inner faces stand at ±x and ±y.
fn room(x: f64, y: f64) -> World {
    let mut w = World::new();
    for (sx, sy, cx, cy) in [(0.2, 2.0 * y + 0.4, x + 0.1, 0.0), (0.2, 2.0 * y + 0.4, -x - 0.1, 0.0), (2.0 * x, 0.2, 0.0, y + 0.1), (2.0 * x, 0.2, 0.0, -y - 0.1)] {
        w.add(Solid::new(Shape::Box { size: Vector3::new(sx, sy, 3.0) }, at(cx, cy, 1.5)));
    }
    w
}

#[test]
fn odometry_drifts_with_distance_and_not_with_rate() {
    let mut s = Simulation::new(World::new(), ms(2), 5);
    let r = s.add_robot("rover", Kinematic::new(DiffDrive::default(), turned(0.7, 3.0, 1.0, 0.0))).unwrap();
    let none = OdometryNoise { distance_per_metre: 0.02, distance_per_radian: 0.0, turn_per_metre: 0.0, turn_per_radian: 0.0 };
    let mut ids = vec![];
    for (hz, k) in [(500.0, 0), (10.0, 1)] {
        for i in 0..300 {
            let o = WheelOdometry { noise: none, ..WheelOdometry::perfect() };
            ids.push((k, s.mount(r, &format!("o{k}-{i}"), at(0.0, 0.0, 0.0), hz, o).unwrap()));
        }
    }
    s.send(r, go(1.0, 0.0)).unwrap();
    let start = s.robot(r).unwrap().state().pose;
    for _ in 0..4999 { s.step().unwrap(); }
    let report = s.step().unwrap().clone();
    let gone = (s.robot(r).unwrap().state().pose.translation - start.translation).norm();
    let mut errors = [vec![], vec![]];
    for (k, id) in ids {
        let o = report.readings_of(id).next().unwrap().value;
        errors[k].push(o.pose.translation.x - gone);
    }
    let want = 0.02 * gone.sqrt();
    let (fast, slow) = (spread(&errors[0]).1, spread(&errors[1]).1);
    println!("after {gone:.2} m: want {want:.4}, at 500 Hz {fast:.4}, at 10 Hz {slow:.4}");
    near(fast, want, 0.15 * want);
    near(slow, want, 0.15 * want);
}

#[test]
fn perfect_odometry_is_the_truth_from_the_start() {
    let mut s = Simulation::new(World::new(), ms(2), 5);
    let r = s.add_robot("rover", Kinematic::new(DiffDrive::default(), turned(0.7, 3.0, 1.0, 0.0))).unwrap();
    let id = s.mount(r, "wheels", at(0.0, 0.0, 0.0), 50.0, WheelOdometry::perfect()).unwrap();
    let bent = WheelOdometry { base_error: 0.05, ..WheelOdometry::perfect() };
    let bent = s.mount(r, "bent", at(0.0, 0.0, 0.0), 50.0, bent).unwrap();
    s.send(r, go(0.8, 0.6)).unwrap();
    for _ in 0..1999 { s.step().unwrap(); }
    let report = s.step().unwrap().clone();
    let read = report.readings_of(id).next().unwrap();
    let truth = s.robot(r).unwrap().state();
    let placed = s.frames().between(FrameId::WORLD, read.frame).unwrap() * read.value.pose;
    assert!((placed.translation - truth.pose.translation).norm() < 1e-9);
    assert!((read.value.twist.linear - truth.twist.linear).norm() < 1e-9);
    let bent = report.readings_of(bent).next().unwrap().value.pose;
    assert!((bent.translation - read.value.pose.translation).norm() > 0.05);
}

#[test]
fn slip_counts_too_much() {
    let mut s = Simulation::new(World::new(), ms(2), 5);
    let r = s.add_robot("rover", Kinematic::new(DiffDrive::default(), at(0.0, 0.0, 0.0))).unwrap();
    let slip = Some(Slip { every: 5.0, length: 0.5, extra: 0.4 });
    let id = s.mount(r, "wheels", at(0.0, 0.0, 0.0), 50.0, WheelOdometry { slip, ..WheelOdometry::perfect() }).unwrap();
    s.send(r, go(1.0, 0.0)).unwrap();
    let mut last = 0.0;
    for _ in 0..50_000 {
        for o in s.step().unwrap().readings_of(id) { last = o.value.pose.translation.x; }
    }
    let gone = s.robot(r).unwrap().state().pose.translation.x;
    let extra = last / gone - 1.0; // one slip of 0.5 m in every 5.5 m, 40% too much
    println!("slip: {extra:.4} too much over {gone:.0} m");
    near(extra, 0.4 * 0.5 / 5.5, 0.015);
}

/// A wall 2 m ahead stops the robot dead. A 200 Hz IMU, off centre, on a 1 ms step.
#[test]
fn imu_readings_add_up_to_the_true_change() {
    let mut w = World::new();
    w.add(Solid::new(Shape::Box { size: Vector3::new(0.2, 9.0, 1.0) }, at(2.0, 0.0, 0.5)));
    let mut s = Simulation::new(w, ms(1), 5);
    let r = s.add_robot("rover", Kinematic::new(DiffDrive::default(), at(0.0, 0.0, 0.0))).unwrap();
    let mount = Transform3::new(Rotation::from_euler_angles(0.2, -0.1, 0.5), Vector3::new(0.15, 0.08, 0.1));
    let id = s.mount(r, "imu", mount, 200.0, Imu::perfect()).unwrap();
    s.send(r, go(1.0, 0.1)).unwrap();
    let (mut pose, mut v) = (mount, Vector3::zeros());
    let (mut sampled, mut stopped) = (Vector3::zeros(), None);
    for i in 1..=3000 {
        let report = s.step().unwrap();
        if let Some(c) = report.collisions.first() { stopped = Some((report.time, c.speed)); }
        let imu = report.readings_of(id).next().map(|r| *r.value);
        if let Some(read) = imu {
            let dt = 0.005;
            let next = pose.rotation * Rotation::from_scaled_axis(read.angular_velocity * dt);
            let middle = pose.rotation.slerp(&next, 0.5);
            let a = middle * read.acceleration - Vector3::z() * GRAVITY;
            pose.translation += (v + a * dt * 0.5) * dt;
            v += a * dt;
            pose.rotation = next;
        }
        if i % 5 == 0 { sampled += s.robot(r).unwrap().state().acceleration * 0.005; }
    }
    let truth = s.robot(r).unwrap().state();
    let sensor = truth.pose * mount;
    println!("stopped {stopped:?}; averaged: v {:.6} m/s, tilt {:.2e}, place {:.2e} m; sampled at one instant: v {:.3} m/s", v.norm(), pose.rotation.angle_to(&sensor.rotation), (pose.translation - sensor.translation).norm(), sampled.norm());
    assert!(stopped.is_some());
    let left = truth.pose.direction_to_parent(truth.twist.linear + truth.twist.angular.cross(&mount.translation));
    println!("true velocity at the end {:.2e}, error {:.2e}", left.norm(), (v - left).norm());
    assert!((v - left).norm() < 1e-7 && pose.rotation.angle_to(&sensor.rotation) < 1e-9);
    assert!((pose.translation - sensor.translation).norm() < 0.01);
}

#[test]
fn imu_at_rest_and_its_noise() {
    let (mut s, r) = still(World::new(), 9);
    let tilt = Transform3::new(Rotation::from_euler_angles(0.3, 0.0, 0.0), Vector3::zeros());
    let quiet = s.mount(r, "quiet", tilt, 100.0, Imu::perfect()).unwrap();
    let n = ImuNoise { density: 0.01, bias_walk: 0.0, start_bias: 0.0 };
    let noisy = s.mount(r, "noisy", tilt, 100.0, Imu { gyro: n, ..Imu::perfect() }).unwrap();
    let walk = ImuNoise { density: 0.0, bias_walk: 0.02, start_bias: 0.0 };
    let walkers: Vec<_> = (0..200).map(|i| s.mount(r, &format!("w{i}"), tilt, 100.0, Imu { gyro: walk, ..Imu::perfect() }).unwrap()).collect();
    let mut rates = vec![];
    let mut ends = vec![];
    for i in 0..3000 {
        let report = s.step().unwrap();
        let a = report.readings_of(quiet).next().unwrap().value.acceleration;
        assert!((a - Vector3::new(0.0, 0.3f64.sin(), 0.3f64.cos()) * GRAVITY).norm() < 1e-9);
        rates.extend(report.readings_of(noisy).flat_map(|r| r.value.angular_velocity.iter().copied().collect::<Vec<_>>()));
        if i == 2999 { ends = walkers.iter().flat_map(|w| report.readings_of(*w).next().unwrap().value.angular_velocity.iter().copied().collect::<Vec<_>>()).collect(); }
    }
    println!("density {:.4} (want 0.1), walk {:.4} (want {:.4})", spread(&rates).1, spread(&ends).1, 0.02 * 30f64.sqrt());
    near(spread(&rates).1, 0.01 * 10.0, 0.002);
    near(spread(&ends).1, 0.02 * 30f64.sqrt(), 0.01);
}

fn lidar_in_a_room<T: Float>(by: f64) {
    let mut s = Simulation::<T>::new(room(4.0, 3.0), ms(10), 3);
    let r = s.add_robot("rover", Kinematic::new(Omni::default(), at(1.0, 0.5, 0.0))).unwrap();
    let l = T::lit;
    let beam = Beam { min_range: l(0.1), max_range: l(4.5), noise: l(0.0) };
    let id = s.mount(r, "lidar", at(0.1, 0.0, 0.3), 10.0, Lidar2 { beam, ..Lidar2::default() }).unwrap();
    for _ in 0..9 { assert_eq!(s.step().unwrap().readings.len(), 0); }
    let report = s.step().unwrap();
    let scan = report.readings_of(id).next().unwrap();
    assert_eq!(scan.time, Time::from_nanos(100_000_000));
    assert_eq!(scan.frame, FrameId::named("rover/lidar"));
    let scan = scan.value;
    let mut beyond = 0;
    for (i, range) in scan.ranges.iter().enumerate() {
        let a = scan.start_angle.to_f64() + scan.angle_step.to_f64() * i as f64;
        let to = |wall: f64, from: f64, d: f64| if d * wall > 0.0 { (wall - from) / d } else { f64::INFINITY };
        let want = [to(4.0, 1.1, a.cos()), to(-4.0, 1.1, a.cos()), to(3.0, 0.5, a.sin()), to(-3.0, 0.5, a.sin())].into_iter().fold(f64::INFINITY, f64::min);
        if want > 4.5 { assert_eq!(range.to_f64(), f64::INFINITY); beyond += 1; } else { near(range.to_f64(), want, by); }
    }
    assert!(beyond > 10 && beyond < 350);
}

#[test]
fn lidar_measures_a_room() {
    lidar_in_a_room::<f64>(1e-9);
    lidar_in_a_room::<f32>(2e-5);
}

#[test]
fn lidar_too_near_and_noise() {
    let (mut s, r) = still(room(0.2, 5.0), 3);
    let beam = Beam { min_range: 0.3, max_range: 12.0, noise: 0.02 };
    let near_wall = s.mount(r, "a", at(0.0, 0.0, 0.3), 100.0, Lidar2 { beams: 2, width: std::f64::consts::PI, beam, ..Lidar2::default() }).unwrap();
    let mut errors = vec![];
    for _ in 0..4000 {
        for scan in s.step().unwrap().readings_of(near_wall) {
            assert_eq!(scan.value.ranges.len(), 2); // straight right and straight left, 5 m away
            errors.extend(scan.value.ranges.iter().map(|r| r - 5.0));
        }
    }
    near(spread(&errors).0, 0.0, 0.001);
    near(spread(&errors).1, 0.02, 0.001);
    let ahead = s.mount(r, "b", at(0.0, 0.0, 0.3), 100.0, Lidar2 { beam, ..Lidar2::default() }).unwrap();
    let report = s.step().unwrap();
    let scan = report.readings_of(ahead).next().unwrap().value;
    assert_eq!(scan.ranges[180], f64::NEG_INFINITY);
}

/// Turning at 1 rad/s under a sweep of 0.1 s bends the scan by up to 0.1 rad. A reader that
/// knows the sweep can undo it.
#[test]
fn a_swept_scan_can_be_straightened() {
    let mut s = Simulation::new(room(4.0, 3.0), ms(10), 3);
    let r = s.add_robot("rover", Kinematic::new(Omni::default(), at(0.0, 0.0, 0.0))).unwrap();
    let beam = Beam { min_range: 0.1, max_range: 12.0, noise: 0.0 };
    let id = s.mount(r, "lidar", at(0.1, 0.0, 0.3), 10.0, Lidar2 { beam, sweep: ms(100), ..Lidar2::default() }).unwrap();
    s.send(r, go(0.5, 1.0)).unwrap();
    for _ in 0..199 { s.step().unwrap(); }
    let report = s.step().unwrap().clone();
    let scan = report.readings_of(id).next().unwrap().value;
    let state = *s.robot(r).unwrap().state();
    let off_wall = |p: Point3<f64>| ((p.x.abs() - 4.0).abs()).min((p.y.abs() - 3.0).abs());
    let (mut bent, mut straight) = (0.0f64, 0.0f64);
    for (i, range) in scan.ranges.iter().enumerate() {
        let a = scan.start_angle + scan.angle_step * i as f64;
        let p = Point3::new(range * a.cos(), range * a.sin(), 0.0);
        let ago = scan.sweep.as_secs::<f64>() * (359 - i) as f64 / 359.0;
        let mount = at(0.1, 0.0, 0.3);
        bent = bent.max(off_wall((state.pose * mount).to_parent(p)));
        straight = straight.max(off_wall((state.pose.plus(&(state.twist * -ago)) * mount).to_parent(p)));
    }
    println!("bent by up to {bent:.3} m, straightened to {straight:.1e} m");
    assert!(bent > 0.1 && straight < 1e-9);
}

#[test]
fn points_of_a_cloud_lie_on_surfaces() {
    let (mut s, r) = still(room(4.0, 3.0), 3);
    let l3 = Lidar3 { beam: Beam { min_range: 0.1, max_range: 40.0, noise: 0.0 }, ..Lidar3::default() };
    let at = turned(0.4, 0.2, 0.0, 0.5);
    let id = s.mount(r, "lidar", at, 100.0, l3).unwrap();
    let report = s.step().unwrap();
    let cloud = report.readings_of(id).next().unwrap().value;
    cloud.validate().unwrap();
    assert_eq!(cloud.points.len(), 16 * 360);
    for p in &cloud.points {
        let p = at.to_parent(*p);
        assert!((p.x.abs() - 4.0).abs().min((p.y.abs() - 3.0).abs()).min(p.z.abs()) < 1e-9);
    }
}

#[test]
fn depth_is_along_the_axis_and_its_noise_grows() {
    let mut w = World::new();
    w.add(Solid::new(Shape::Box { size: Vector3::new(1.0, 50.0, 50.0) }, at(2.5, 0.0, 0.0)));
    let (mut s, r) = still(w, 3);
    let up = at(0.0, 0.0, 5.0);
    let flat = s.mount(r, "flat", up, 100.0, DepthCamera { noise: 0.0, ..DepthCamera::default() }).unwrap();
    let noisy = s.mount(r, "noisy", up, 100.0, DepthCamera { noise: 0.01, ..DepthCamera::default() }).unwrap();
    let report = s.step().unwrap();
    let image = report.readings_of(flat).next().unwrap().value;
    assert!(image.depths.iter().all(|d| (d - 2.0).abs() < 1e-9));
    near((image.camera.ray(-0.5, 0.0).y).atan(), 30f64.to_radians(), 1e-12);
    near(spread(&report.readings_of(noisy).next().unwrap().value.depths).1, 0.01 * 4.0, 0.002);
}

#[test]
fn detector_misses_invents_and_is_blocked() {
    use thunderjaw_sim::{Route, TargetMotion};
    let mut w = World::new();
    w.add(Solid::new(Shape::Box { size: Vector3::new(0.2, 2.0, 2.0) }, at(-3.0, 0.0, 1.0)));
    let (mut s, r) = still(w, 3);
    let stay = |x: f64, y: f64| { let p = Point3::new(x, y, 0.3); (p, Vector3::zeros(), TargetMotion::Route(Route::Straight { from: p, velocity: Vector3::zeros() })) };
    for (p, v, m) in [stay(5.0, 0.0), stay(0.0, 5.0), stay(-5.0, 0.0)] { s.add_target(p, v, m); }
    let view = View { range: 10.0, width: std::f64::consts::TAU };
    let d = Detector { view, detects: 0.8, false_alarms: 3.0, noise: 0.05 };
    near(d.clutter(), 3.0 / (std::f64::consts::PI * 100.0), 1e-12);
    let id = s.mount(r, "radar", at(0.0, 0.0, 0.3), 100.0, d).unwrap();
    let (mut a, mut b, mut hidden, mut others, mut inner, mut first) = (0, 0, 0, 0, 0, 0);
    let runs = 20_000;
    for _ in 0..runs {
        let report = s.step().unwrap();
        let seen = report.readings_of(id).next().unwrap().value;
        for (i, z) in seen.iter().enumerate() {
            let close = |x: f64, y: f64| (z.position.xy() - Point2::new(x, y)).norm() < 0.3;
            if close(5.0, 0.0) { a += 1; first += usize::from(i == 0); } else if close(0.0, 5.0) { b += 1 } else {
                hidden += usize::from(close(-5.0, 0.0));
                others += 1;
                inner += usize::from(z.position.xy().coords.norm() < 5.0);
            }
        }
    }
    let share = |n: usize| n as f64 / runs as f64;
    println!("seen {:.3} {:.3}, behind the wall {:.4}, false {:.3}, inner half {:.3}, first in the list {:.3}", share(a), share(b), share(hidden), share(others), inner as f64 / others as f64, first as f64 / a as f64);
    near(share(a), 0.8, 0.01); near(share(b), 0.8, 0.01);
    assert!(share(hidden) < 0.005);
    near(share(others), 3.0, 0.05);
    near(inner as f64 / others as f64, 0.25, 0.01);
    assert!((first as f64 / a as f64) < 0.5);
}

#[test]
fn beacons_give_range_and_bearing() {
    let mut w = World::new();
    w.add(Solid::new(Shape::Box { size: Vector3::new(0.2, 2.0, 2.0) }, at(-3.0, 0.0, 1.0)));
    let mut s = Simulation::new(w, ms(10), 3);
    let r = s.add_robot("rover", Kinematic::new(Omni::default(), turned(1.0, 0.5, 0.0, 0.0))).unwrap();
    for p in [[4.0, 3.0, 1.0], [-5.0, 0.0, 1.0], [-2.9, 0.0, 1.0], [40.0, 0.0, 1.0]] { s.add_landmark(p.into()); }
    let rx = BeaconReceiver { range_noise: 0.0, bearing_noise: 0.0, ..BeaconReceiver::default() };
    let id = s.mount(r, "ears", at(0.0, 0.0, 0.4), 100.0, rx).unwrap();
    let report = s.step().unwrap();
    let heard = report.readings_of(id).next().unwrap().value;
    // The second is behind the wall, the third is fixed to the wall, the fourth is too far.
    assert_eq!(heard.iter().map(|b| b.landmark).collect::<Vec<_>>(), [0, 2]);
    near(heard[0].range, 3.5f64.hypot(3.0), 1e-9);
    near(heard[0].bearing, 3.0f64.atan2(3.5) - 1.0, 1e-9);
}

#[test]
fn gps_noise_outages_and_drift() {
    let (mut s, r) = still(World::new(), 3);
    let out = vec![Outage::During { from: Time::from_nanos(1_000_000_000), to: Time::from_nanos(2_000_000_000) }];
    let gps = s.mount(r, "gps", at(0.2, 0.0, 1.0), 10.0, Gps { outages: out, ..Gps::default() }).unwrap();
    let drift = GpsDrift { size: 2.0, memory: Duration::from_secs(20.0), jump: 0.0, jump_every: Duration::from_secs(1e9) };
    let ids: Vec<_> = (0..300).map(|i| s.mount(r, &format!("d{i}"), at(0.0, 0.0, 0.0), 10.0, Gps { drift: Some(drift), ..Gps::perfect() }).unwrap()).collect();
    let (mut fixes, mut offsets) = (vec![], vec![]);
    for i in 1..=10_000 {
        let report = s.step().unwrap();
        for fix in report.readings_of(gps) {
            assert_eq!(fix.frame, FrameId::WORLD);
            let t = (fix.time - Time::ZERO).as_secs::<f64>();
            assert!(!(1.0..2.0).contains(&t));
            fixes.push(fix.value.position.x);
        }
        if i == 10_000 { offsets = ids.iter().flat_map(|id| report.readings_of(*id).map(|f| f.value.position.x).collect::<Vec<_>>()).collect(); }
    }
    assert_eq!(fixes.len(), 1000 - 10);
    near(spread(&fixes).0, 0.2, 0.1); near(spread(&fixes).1, 1.0, 0.07);
    println!("drift after 100 s: {:.3} (want 2)", spread(&offsets).1);
    near(spread(&offsets).1, 2.0, 0.25);
}

#[test]
fn late_readings_keep_their_time_and_their_order() {
    let (mut s, r) = still(room(4.0, 3.0), 3);
    let id = s.mount(r, "lidar", at(0.0, 0.0, 0.3), 50.0, Lidar2 { beams: 8, ..Lidar2::default() }).unwrap();
    s.set_faults(id, Faults { delay: ms(35), jitter: ms(60), loss: 0.1 });
    let (mut times, mut lags) = (vec![], vec![]);
    for _ in 0..20_000 {
        let report = s.step().unwrap();
        for read in report.readings_of(id) { times.push(read.time); lags.push((report.time - read.time).as_secs::<f64>()); }
    }
    assert!(times.is_sorted());
    let (least, most) = (lags.iter().copied().fold(9.0, f64::min), lags.iter().copied().fold(0.0, f64::max));
    println!("{} of 10000 arrived, {least:.3} to {most:.3} s late", times.len());
    assert!(least >= 0.035 && most <= 0.1 + 1e-9);
    near(times.len() as f64 / 10_000.0, 0.9, 0.01);
}

fn all_scans(faults_on: bool, extra: bool) -> Vec<Vec<f64>> {
    let (mut s, r) = still(room(4.0, 3.0), 3);
    if extra { s.mount(r, "imu", at(0.0, 0.0, 0.0), 100.0, Imu::default()).unwrap(); }
    let id = s.mount(r, "lidar", at(0.0, 0.0, 0.3), 50.0, Lidar2 { beams: 8, ..Lidar2::default() }).unwrap();
    s.set_faults(id, Faults { delay: ms(20), ..Default::default() });
    s.switch_faults(faults_on);
    let mut out = vec![];
    for _ in 0..100 { out.extend(s.step().unwrap().readings_of(id).map(|r| r.value.ranges.clone())); }
    out
}

#[test]
fn neither_faults_nor_other_sensors_change_the_noise() {
    let plain = all_scans(false, false);
    assert_eq!(plain, all_scans(false, true));
    let late = all_scans(true, false);
    assert_eq!(late.len(), plain.len() - 1); // the last one has not arrived yet
    assert_eq!(late[..], plain[..late.len()]);
}

/// A leg with one joint and one foot, to stand in for the jointed robot of chunk 14.
struct Leg(BodyState, JointState, FootContacts);
impl Robot for Leg {
    fn state(&self) -> &BodyState { &self.0 }
    fn command(&mut self, _: &Action) -> thunderjaw_sim::Result<()> { Ok(()) }
    fn advance(&mut self, _: &World, _: Duration) -> thunderjaw_sim::Result<Option<Touch>> { Ok(None) }
    fn joints(&self) -> Option<&JointState> { Some(&self.1) }
    fn feet(&self) -> Option<&FootContacts> { Some(&self.2) }
}

#[test]
fn joints_and_feet() {
    let (mut s, rover) = still(World::new(), 3);
    let encoders = JointEncoders { resolution: 0.01, velocity_noise: 0.0 };
    let error = s.mount(rover, "encoders", at(0.0, 0.0, 0.0), 100.0, encoders.clone()).unwrap_err();
    assert!(matches!(error, thunderjaw_sim::Error::NothingToSense("joints")));
    let joints = JointState { positions: vec![0.123], velocities: vec![1.5], efforts: vec![2.0] };
    let feet = FootContacts { touching: vec![true, true], forces: vec![Vector3::new(0.0, 0.0, 9.0), Vector3::new(0.0, 0.0, 0.5)] };
    let leg = s.add_robot("leg", Leg(BodyState::at_rest(at(0.0, 0.0, 0.0)), joints, feet)).unwrap();
    let e = s.mount(leg, "encoders", at(0.0, 0.0, 0.0), 100.0, encoders).unwrap();
    let f = s.mount(leg, "feet", at(0.0, 0.0, 0.0), 100.0, FootSwitches { threshold: 1.0 }).unwrap();
    let report = s.step().unwrap();
    near(report.readings_of(e).next().unwrap().value.positions[0], 0.12, 1e-12);
    assert_eq!(report.readings_of(f).next().unwrap().value.touching, [true, false]);
}

#[test]
fn a_rate_that_does_not_fit_is_refused() {
    let (mut s, r) = still(World::new(), 3); // a 10 ms step
    let mut try_at = |hz: f64| s.mount(r, &format!("imu at {hz}"), at(0.0, 0.0, 0.0), hz, Imu::perfect());
    assert!(try_at(100.0).is_ok() && try_at(33.0).is_ok() && try_at(1.0).is_ok());
    let error = try_at(40.0).unwrap_err().to_string();
    assert_eq!(error, "40 Hz does not fit the step: 33.3 Hz and 50.0 Hz do");
    assert!(try_at(1000.0).is_err());
}
