//! Normals, planes and clusters, on shapes whose answers are known and in halls that a lidar sees.
mod common;
use common::*;
use thunderjaw_cloud::*;
use thunderjaw_core::*;
use thunderjaw_filters::ConstantVelocity;
use thunderjaw_sim::*;
use thunderjaw_tracking::{TrackStatus, Tracker, Tracks};

fn of_a_ball<T: Float>() {
    // Seen from outside, so half of the ball's normals would point the wrong way without a sensor.
    let mut rng = Rng::new(1);
    let points: Vec<Point3<T>> = (0..4000).map(|_| {
        let way = Vector3::from([(); 3].map(|()| rng.gaussian(T::zero(), T::one()))).normalize();
        Point3::from(way * T::lit(2.0) + Vector3::new(T::lit(5.0), T::zero(), T::zero()))
    }).collect();
    let mut index = CloudIndex::new(PointCloud::new(points)).unwrap();
    Normals::default().add_to(&mut index).unwrap();
    let cloud = index.cloud();
    let (mut given, mut worst) = (0, 1.0f64);
    for (point, normal) in cloud.points.iter().zip(cloud.normals.as_ref().unwrap()) {
        assert!(normal.dot(&(cloud.seen_from - point)) >= T::zero());
        if *normal == Vector3::zeros() { continue }
        let out = (point - Point3::new(T::lit(5.0), T::zero(), T::zero())).normalize();
        given += 1;
        worst = worst.min(normal.dot(&out).to_f64().abs());
    }
    assert!(given > 3900 && worst > 0.97, "{given} {worst}");
}
#[test]
fn normals_stand_on_the_surface_and_face_the_sensor() { of_a_ball::<f64>(); of_a_ball::<f32>() }

#[test]
fn points_on_a_line_have_no_normal() {
    let line = PointCloud::new((0..50).map(|i| Point3::new(1.0 + f64::from(i) * 0.05, 1.0, 0.0)).collect());
    let index = CloudIndex::new(line).unwrap();
    assert!(Normals::default().estimate(&index).unwrap().iter().all(|n| *n == Vector3::zeros()));
    // In a flat scan the same line is a wall, and it faces the sensor at the origin.
    let flat = Normals { flat: true, ..Default::default() }.estimate(&index).unwrap();
    assert!(flat.iter().all(|n| (n + Vector3::y()).norm() < 1e-9));
    assert!(Normals { neighbours: 2, ..Default::default() }.estimate(&index).is_err());
}

#[test]
fn a_lidars_normals_are_right_or_missing() {
    let world = hall(12, 1).world;
    let from: Transform3 = at(7.5, 7.0, 0.5, 0.3);
    let index = CloudIndex::new(look(&world, &from, Lidar3::default(), 1)).unwrap();
    let wrong = |settings: Normals| {
        let normals = settings.estimate(&index).unwrap();
        let given: Vec<bool> = normals.iter().zip(&index.cloud().points).filter(|(normal, _)| normal.norm() > 0.0).map(|(normal, point)| {
            let hit = world.cast_ray(&from.translation.into(), &from.direction_to_parent(point.coords.normalize()), 100.0).unwrap();
            normal.dot(&from.direction_to_child(hit.normal)) < 0.94
        }).collect();
        (given.len() as f64 / normals.len() as f64, given.iter().filter(|wrong| **wrong).count() as f64 / given.len() as f64)
    };
    let (given, bad) = wrong(Normals::default());
    assert!(given > 0.75 && bad < 0.02, "{given} {bad}");
    let (_, unchecked) = wrong(Normals { sure: f64::INFINITY, ..Default::default() });
    assert!(unchecked > 4.0 * bad, "{unchecked}");
}

fn the_floor<T: Float>() {
    for seed in 0..5 {
        let world = hall(12, seed).world;
        let cloud = look(&world, &at::<T>(6.0 + seed as f64, 7.0, 0.5, 0.3), fine(256), seed);
        let found = PlaneFit::ground().find(&cloud, &mut Rng::new(seed)).unwrap().unwrap();
        let OnPlane { plane, points } = &found;
        assert!((plane.height(&Point3::origin()) - T::lit(0.5)).abs() < T::lit(0.02), "{plane:?}");
        assert!(plane.normal.z > T::lit(0.999));
        assert!(points.iter().all(|&i| plane.height(&cloud.points[i as usize]).abs() <= T::lit(0.05)));
        // The same seed gives the same plane, bit by bit.
        assert_eq!(PlaneFit::ground().find(&cloud, &mut Rng::new(seed)).unwrap().unwrap(), found);
    }
}
#[test]
fn the_floor_is_found_among_walls_and_crates() { the_floor::<f64>(); the_floor::<f32>() }

#[test]
fn a_plane_of_another_kind_is_no_answer() {
    let wall: Vec<Point3<f64>> = (0..400).map(|i| Point3::new(3.0, f64::from(i % 20) * 0.1, f64::from(i / 20) * 0.1)).collect();
    let cloud = PointCloud::new(wall);
    assert_eq!(PlaneFit::ground().find(&cloud, &mut Rng::new(1)).unwrap(), None);
    let found = PlaneFit::default().find(&cloud, &mut Rng::new(1)).unwrap().unwrap();
    assert!((found.plane.normal + Vector3::x()).norm() < 1e-9 && found.points.len() == 400);
    for few in 0..3 { assert_eq!(PlaneFit::default().find(&cloud.select(&[0, 1, 2][..few]), &mut Rng::new(1)).unwrap(), None) }
    let nowhere = Facing { direction: Vector3::zeros(), within: 0.1 };
    assert!(PlaneFit { facing: Some(nowhere), ..Default::default() }.find(&cloud, &mut Rng::new(1)).is_err());
}

#[test]
fn a_group_is_what_short_steps_reach() {
    // Two rows whose points are 10 cm apart, and a gap of 30 cm between the rows.
    let row = |y: f64, count: i32| (0..count).map(move |i| Point3::new(f64::from(i) * 0.1, y, 0.0));
    let cloud = PointCloud { seen_from: Point3::new(0.0, 0.0, 5.0), ..PointCloud::new(row(0.0, 20).chain(row(0.3, 30)).chain(row(9.0, 2)).collect()) };
    let index = CloudIndex::new(cloud).unwrap();
    let sizes = |clusters: Clusters| clusters.find(&index).unwrap().iter().map(|c| c.points.len()).collect::<Vec<_>>();
    let settings = Clusters { step: 0.15, per_metre: 0.0, least: 5 };
    assert_eq!(sizes(settings), [30, 20]);
    assert_eq!(sizes(Clusters { step: 0.35, ..settings }), [50]);
    assert_eq!(sizes(Clusters { least: 1, ..settings }), [30, 20, 2]);
    assert_eq!(sizes(Clusters { per_metre: 0.04, ..settings }), [50]); // seen from 5 m away, 35 cm is near
    let first = &settings.find(&index).unwrap()[0];
    assert_eq!(first.points, (20..50).collect::<Vec<u32>>());
    assert!((first.bounds.high - Point3::new(2.9, 0.3, 0.0)).norm() < 1e-12);
}

#[test]
fn a_person_is_tracked_with_a_lidar() {
    let mut sim = Simulation::<f64>::new(World::new(), Duration::from_millis(10), 3);
    let robot = sim.add_robot("rover", Kinematic::new(Omni::default(), Transform3::identity())).unwrap();
    let eye = at(0.0, 0.0, 0.5, 0.4);
    let id = sim.mount(robot, "lidar", eye, 10.0, Lidar3 { beam: Beam { min_range: 0.3, max_range: 15.0, noise: 0.02 }, ..Lidar3::default() }).unwrap();
    let corner = |at, x, y| (Duration::from_secs(at), Point3::new(x, y, 0.0));
    let route = Route::Corners { corners: vec![corner(0.0, -4.0, 4.0), corner(5.0, 1.0, 5.0), corner(10.0, 5.0, 1.0)], looped: false };
    sim.add_mover(Figure::Person { height: 1.75 }, route, 0.0);
    let (tracker, mut tracks, mut rng) = (Tracker::new(ConstantVelocity::<2> { wander: 0.3 }), Tracks::new(), Rng::new(1));
    let (mut squares, mut count, mut names) = (0.0, 0, std::collections::BTreeSet::new());
    for _ in 0..1000 {
        let report = sim.step().unwrap();
        let Some(reading) = report.readings_of(id).next() else { continue };
        let cloud = &reading.value;
        let ground = PlaneFit::ground().find(cloud, &mut rng).unwrap().unwrap();
        let above = CloudIndex::new(cloud.without(&ground.points)).unwrap();
        let seen: Vec<Detection> = Clusters::default().find(&above).unwrap().iter().map(|c| c.detection.to_parent(&eye)).collect();
        tracker.step(&mut tracks, reading.time, &seen).unwrap();
        for track in tracks.iter().filter(|track| track.status == TrackStatus::Confirmed) {
            names.insert(track.object.id);
            let off = track.object.position - sim.movers()[0].position;
            squares += off.x * off.x + off.y * off.y;
            count += 1;
        }
    }
    let off = (squares / f64::from(count)).sqrt();
    assert!(names.len() == 1 && count > 80 && off < 0.12, "{names:?} {count} {off}");
}
