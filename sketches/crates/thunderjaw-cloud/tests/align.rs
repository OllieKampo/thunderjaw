//! ICP on what simulated lidars see, where the true motion is known.
mod common;
use common::*;
use thunderjaw_cloud::{Error, *};
use thunderjaw_core::*;
use thunderjaw_sim::{Kinematic, Lidar2, Lidar3, Omni, Simulation, World};

fn thin<T: Float>(cloud: &PointCloud<T>) -> PointCloud<T> { Voxels { size: T::lit(0.1) }.thin(cloud).unwrap() }
fn prepared<T: Float>(cloud: &PointCloud<T>) -> CloudIndex<T> {
    let mut index = CloudIndex::new(thin(cloud)).unwrap();
    Normals::default().add_to(&mut index).unwrap();
    index
}
/// m and rad
fn apart<T: Float>(a: &Transform3<T>, b: &Transform3<T>) -> (f64, f64) {
    let off = a.inverse() * *b;
    (off.translation.norm().to_f64(), off.rotation.angle().to_f64())
}
fn corridor() -> World {
    let mut world = World::new();
    for side in [-1.0, 1.0] { world.add(Solid::block([200.0, 0.2, 3.0], 0.0, side * 1.6, 0.0)); }
    world
}

fn in_a_hall<T: Float>() {
    for seed in 0..12u64 {
        let world = hall(12, seed).world;
        let from = at(5.0 + (seed % 10) as f64, 5.0 + (seed % 5) as f64, 0.5, 0.3);
        if !clear(&world, &from, 0.8) { continue }
        let (from, way) = (from.cast::<T>(), seed as f64 * 2.4);
        let motion: Transform3<T> = at(0.3 * way.cos(), 0.3 * way.sin(), 0.0, 0.1);
        let fixed = prepared(&look(&world, &from, Lidar3::default(), seed));
        let moving = thin(&look(&world, &(from * motion), Lidar3::default(), seed + 100));
        let guess = motion * at(0.7 * way.sin(), 0.7 * way.cos(), 0.05, 0.25);
        let found = Icp::default().align(&moving, &fixed, guess).unwrap();
        let (far, turned) = apart(&motion, &found.fixed_to_moving);
        assert!(found.settled && found.loose == 0 && found.steps < 25 && found.overlap > T::lit(0.5), "{seed} {found:?}");
        assert!(far < 0.006 && turned < 0.002 && found.error < T::lit(0.03), "{seed} {far} {turned}");
    }
}
#[test]
fn two_clouds_in_a_hall_f64() { in_a_hall::<f64>() }
#[test]
fn two_clouds_in_a_hall_f32() { in_a_hall::<f32>() }

#[test]
fn the_same_points_lie_on_themselves() {
    // Without noise the answer is exact, with either pairing. Points turned out of the plane too.
    let mut rng = Rng::new(1);
    let points = (0..2000).map(|i| {
        let mut at = [(); 3].map(|()| rng.uniform::<f64>() * 4.0);
        at[i % 3] = if i % 2 == 0 { 0.0 } else { 4.0 }; // on the six sides of a box
        Point3::from(at)
    }).collect();
    let cloud = PointCloud { seen_from: Point3::new(2.0, 2.0, 2.0), ..PointCloud::new(points) };
    let mut fixed = CloudIndex::new(cloud.clone()).unwrap();
    Normals::default().add_to(&mut fixed).unwrap();
    let motion = Transform3::exp(&Twist3 { linear: Vector3::new(0.05, -0.04, 0.03), angular: Vector3::new(0.02, -0.03, 0.04) });
    let moving = cloud.to_parent(&motion.inverse());
    for pairing in [Pairing::PointToPlane, Pairing::PointToPoint] {
        let found = Icp { pairing, tolerance: 1e-9, ..Default::default() }.align(&moving, &fixed, Transform3::identity()).unwrap();
        let (far, turned) = apart(&motion, &found.fixed_to_moving);
        assert!(found.settled && far < 1e-9 && turned < 1e-9 && found.error < 1e-9, "{pairing:?} {far} {turned} {found:?}");
        assert_eq!((found.overlap, found.loose), (1.0, 0));
    }
}

#[test]
fn a_corridor_keeps_the_guess_along_it() {
    let (world, from, motion) = (corridor(), at::<f64>(0.0, 0.1, 0.5, 0.0), at::<f64>(0.3, 0.02, 0.0, 0.03));
    let fixed = prepared(&look(&world, &from, Lidar3::default(), 1));
    let moving = thin(&look(&world, &(from * motion), Lidar3::default(), 2));
    let found = Icp::default().align(&moving, &fixed, motion * at(0.05, 0.05, 0.0, 0.02)).unwrap();
    let off = motion.inverse() * found.fixed_to_moving;
    assert_eq!(found.loose, 1);
    assert!((off.translation.x - 0.05).abs() < 0.01 && off.translation.y.abs() < 0.003, "{off:?}");
    assert_eq!(found.covariance(0.02), None);
    // An information matrix may still be made of it. It says nothing about the way along.
    let along = found.grip.fixed_view::<3, 3>(0, 0) * (motion.rotation.inverse() * Vector3::x());
    assert!(along.norm() < 0.02 * found.grip.fixed_view::<3, 3>(0, 0).norm(), "{along}");
}

#[test]
fn what_has_moved_on_does_not_pull() {
    for seed in 0..6u64 {
        let world = hall(12, seed).world;
        let from: Transform3 = at(9.0, 7.0, 0.5, 0.3);
        if !clear(&world, &from, 1.0) { continue }
        let crowd = |late: f64| {
            let mut world = world.clone();
            for i in 0..6 {
                let a = f64::from(i) * 1.05 + 0.3;
                world.add(Solid::block([0.5, 0.5, 1.8], 9.0 + 2.5 * a.cos() + late, 7.0 + 2.5 * a.sin(), 0.0));
            }
            world
        };
        let motion = at(0.2, -0.1, 0.0, 0.05);
        let fixed = prepared(&look(&crowd(0.0), &from, Lidar3::default(), seed));
        let moving = thin(&look(&crowd(0.25), &(from * motion), Lidar3::default(), seed + 100));
        let off = |icp: Icp| apart(&motion, &icp.align(&moving, &fixed, Transform3::identity()).unwrap().fixed_to_moving).0;
        let (narrow, wide) = (off(Icp::default()), off(Icp { close: 1.0, ..Default::default() }));
        assert!(narrow < 0.01 && wide > 2.0 * narrow, "{seed} {narrow} {wide}");
    }
}

#[test]
fn the_covariance_is_about_as_large_as_the_errors() {
    let (mut sum, mut count) = (0.0, 0);
    for seed in 0..40u64 {
        let world = hall(12, seed).world;
        let from: Transform3 = at(5.0 + (seed % 10) as f64, 5.0 + (seed % 5) as f64, 0.5, 0.3);
        if !clear(&world, &from, 0.8) { continue }
        let motion = at(0.2, 0.1, 0.0, 0.1);
        let fixed = prepared(&look(&world, &from, Lidar3::default(), seed));
        let moving = thin(&look(&world, &(from * motion), Lidar3::default(), seed + 100));
        let found = Icp::default().align(&moving, &fixed, motion).unwrap();
        let off = (found.fixed_to_moving.inverse() * motion).log();
        let off = Vector::<f64, 6>::from_iterator(off.linear.iter().chain(off.angular.iter()).copied());
        let covariance = found.covariance(0.02 * 2f64.sqrt()).unwrap(); // both clouds have noise
        sum += (off.transpose() * covariance.try_inverse().unwrap() * off)[0] / 6.0;
        count += 1;
    }
    let share = sum / f64::from(count);
    assert!(share > 0.3 && share < 2.0, "{share}");
}

fn flat<T: Float>() {
    for seed in 0..10u64 {
        let world = hall(12, seed).world;
        let from = at(5.0 + seed as f64, 5.0 + (seed % 5) as f64, 0.4, 0.3);
        if !clear(&world, &from, 0.8) { continue }
        let (from, motion) = (from.cast::<T>(), at::<T>(0.3, -0.1, 0.0, 0.1));
        let cloud = |pose, seed| scan_to_cloud(&look(&world, &pose, Lidar2 { beams: 720, ..Lidar2::default() }, seed), &Sampling::default()).unwrap();
        let mut fixed = CloudIndex::new(cloud(from, seed)).unwrap();
        Normals { flat: true, neighbours: 10, ..Default::default() }.add_to(&mut fixed).unwrap();
        let found = Icp::default().align(&cloud(from * motion, seed + 100), &fixed, Transform3::identity()).unwrap();
        let (far, turned) = apart(&motion, &found.fixed_to_moving);
        // It cannot tell how high it is or how it leans, and leaves both alone.
        assert_eq!((found.loose, found.fixed_to_moving.translation.z.to_f64().abs() < 1e-5), (3, true));
        assert!(far < 0.005 && turned < 0.001, "{seed} {far} {turned}");
        assert_eq!(found.covariance(T::lit(0.01)), None);
        let covariance = found.flat_covariance(T::lit(0.01)).unwrap();
        assert!((0..3).all(|i| covariance[(i, i)] > T::zero() && covariance[(i, i)] < T::lit(1e-5)));
    }
}
#[test]
fn flat_scans_match_too() { flat::<f64>(); flat::<f32>() }

#[test]
fn a_flat_scan_in_a_corridor_has_no_covariance() {
    let (world, from, motion) = (corridor(), at::<f64>(0.0, 0.1, 0.5, 0.0), at::<f64>(0.3, 0.02, 0.0, 0.0));
    let cloud = |pose, seed| scan_to_cloud(&look(&world, &pose, Lidar2::default(), seed), &Sampling::default()).unwrap();
    let mut fixed = CloudIndex::new(cloud(from, 1)).unwrap();
    Normals { flat: true, ..Default::default() }.add_to(&mut fixed).unwrap();
    let found = Icp::default().align(&cloud(from * motion, 2), &fixed, motion).unwrap();
    assert_eq!((found.loose, found.flat_covariance(0.01)), (4, None));
}

#[test]
fn a_sweep_is_made_straight() {
    // The robot stands, then drives and turns during sweeps of 0.1 s.
    let (world, start) = (hall(12, 3).world, at::<f64>(7.0, 8.0, 0.5, 0.3));
    let velocity = VelocityCommand { forward: 1.0, turn: 1.0, ..Default::default() };
    let mut sim = Simulation::<f64>::new(world, Duration::from_millis(5), 1);
    let robot = sim.add_robot("rover", Kinematic::new(Omni::default(), start)).unwrap();
    let id = sim.mount(robot, "eye", Transform3::identity(), 10.0, Lidar3 { sweep: Duration::from_millis(100), ..Lidar3::default() }).unwrap();
    let mut seen = vec![];
    for step in 0..300 {
        if step == 125 { sim.send(robot, Action::Velocity(velocity)).unwrap() }
        let cloud = sim.step().unwrap().readings_of(id).next().map(|reading| reading.value.clone());
        if let Some(cloud) = cloud { seen.push((sim.robot(robot).unwrap().state().pose, cloud)) }
    }
    let (first, second) = (&seen[5], &seen[13]);
    let motion = first.0.inverse() * second.0;
    let fixed = prepared(&first.1);
    let off = |cloud: &PointCloud| apart(&motion, &Icp::default().align(&thin(cloud), &fixed, motion).unwrap().fixed_to_moving).0;
    let still = steady(&second.1, &Twist3 { linear: Vector3::x(), angular: Vector3::z() }).unwrap();
    assert!(still.ages.is_none() && second.1.ages.is_some());
    let (bent, straight) = (off(&second.1), off(&still));
    assert!(bent > 0.03 && straight < 0.005, "{bent} {straight}");
}

#[test]
fn watching_step_by_step_gives_the_same() {
    let world = hall(12, 1).world;
    let from: Transform3 = at(8.0, 7.0, 0.5, 0.0);
    let (fixed, moving) = (prepared(&look(&world, &from, Lidar3::default(), 1)), thin(&look(&world, &from, Lidar3::default(), 2)));
    let guess = at(0.3, 0.2, 0.0, 0.1);
    let (icp, mut now) = (Icp::default(), Registration::new(guess));
    while !now.settled { icp.step(&moving, &fixed, &mut now).unwrap() }
    assert_eq!(icp.align(&moving, &fixed, guess).unwrap(), now);
    // It gives up after its steps, and says so.
    let short = Icp { steps: 2, ..icp }.align(&moving, &fixed, guess).unwrap();
    assert!(!short.settled && short.steps == 2);
}

#[test]
fn what_cannot_be_aligned() {
    let world = hall(12, 1).world;
    let cloud = look(&world, &at::<f64>(8.0, 7.0, 0.5, 0.0), Lidar3::default(), 1);
    let bare = CloudIndex::new(cloud.clone()).unwrap();
    let align = |icp: Icp, moving: &PointCloud, fixed: &CloudIndex, guess| icp.align(moving, fixed, guess).unwrap_err();
    let (icp, here) = (Icp::default(), Transform3::identity());
    assert_eq!(align(icp, &cloud, &bare, here), Error::NoNormals);
    let fixed = prepared(&cloud);
    assert_eq!(align(icp, &cloud, &fixed, at(500.0, 0.0, 0.0, 0.0)), Error::Apart);
    assert_eq!(align(icp, &PointCloud::default(), &fixed, here), Error::Apart);
    assert_eq!(align(icp, &cloud, &CloudIndex::new(PointCloud { normals: Some(vec![]), ..Default::default() }).unwrap(), here), Error::Apart);
    let mut broken = cloud.clone();
    broken.points[7].x = f64::NAN;
    assert_eq!(align(icp, &broken, &fixed, here), Error::Point(7));
    for bad in [Icp { close: 2.0, ..icp }, Icp { close: 0.0, ..icp }, Icp { tolerance: 0.0, ..icp }, Icp { hold: 1.0, ..icp }, Icp { reach: f64::NAN, ..icp }] {
        assert!(matches!(align(bad, &cloud, &fixed, here), Error::Setting(_)));
    }
    // A step that fails changes nothing.
    let mut now = Registration::new(here);
    assert!(icp.step(&broken, &fixed, &mut now).is_err());
    assert_eq!(now, Registration::new(here));
}
