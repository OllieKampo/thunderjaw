//! From scans and depth images to clouds, and from a cloud back to a flat scan.
mod common;
use common::*;
use thunderjaw_cloud::{Error, *};
use thunderjaw_core::*;
use thunderjaw_sim::{DepthCamera, Lidar2, Lidar3, Place, RayHit, WorldGen};

fn scan<T: Float>() -> LaserScan<T> {
    let l = T::lit;
    let ranges = vec![l(1.0), l(2.0), T::INFINITY, -T::INFINITY, l(0.5), T::INFINITY - T::INFINITY, l(9.0)];
    LaserScan { start_angle: l(-0.6), angle_step: l(0.2), min_range: l(0.1), max_range: l(10.0), ranges, sweep: Duration::ZERO }
}

fn beams<T: Float>() {
    let scan = scan::<T>();
    let cloud = scan_to_cloud(&scan, &Sampling::default()).unwrap();
    assert_eq!((cloud.len(), cloud.ages.is_none()), (4, true));
    for (point, beam) in cloud.points.iter().zip([0, 1, 4, 6]) {
        let wanted = Vector3::new(scan.angle(beam).cos(), scan.angle(beam).sin(), T::zero()) * scan.ranges[beam];
        assert!((point.coords - wanted).norm() < T::lit(1e-6));
    }
    let some = |every, nearest, furthest| scan_to_cloud(&scan, &Sampling { every, nearest: T::lit(nearest), furthest: T::lit(furthest) }).unwrap().len();
    assert_eq!((some(2, 0.0, 100.0), some(1, 0.8, 100.0), some(1, 0.0, 1.5)), (3, 3, 2));
    // The last beam is the newest.
    let cloud = scan_to_cloud(&LaserScan { sweep: Duration::from_millis(60), ..scan }, &Sampling::default()).unwrap();
    let ages: Vec<i32> = cloud.ages.unwrap().iter().map(|age| (age.to_f64() * 1000.0).round() as i32).collect();
    assert_eq!(ages, [60, 50, 20, 0]);
}
#[test]
fn a_beam_becomes_a_point_where_it_hit() { beams::<f64>(); beams::<f32>() }

#[test]
fn a_pixel_becomes_a_point_on_its_ray() {
    let world = hall(12, 1).world;
    let from: Transform3 = at(8.0, 7.0, 0.5, 0.4);
    let image = look(&world, &from, DepthCamera { noise: 0.0, max_depth: 30.0, ..Default::default() }, 1);
    let cloud = depth_to_cloud(&image, &Sampling::default()).unwrap();
    assert!(cloud.len() > 2500);
    // Every point lies on something in the world.
    for point in &cloud.points {
        let hit: RayHit = world.cast_ray(&from.translation.into(), &from.direction_to_parent(point.coords.normalize()), 50.0).unwrap();
        assert!((hit.range - point.coords.norm()).abs() < 1e-9);
    }
    assert!(depth_to_cloud(&image, &Sampling { every: 4, ..Default::default() }).unwrap().len() * 14 < cloud.len());
    let short = DepthImage { depths: image.depths[1..].to_vec(), ..image };
    assert!(matches!(depth_to_cloud(&short, &Sampling::default()), Err(Error::Cloud(_))));
    assert!(matches!(scan_to_cloud(&scan::<f64>(), &Sampling { every: 0, ..Default::default() }), Err(Error::Setting(_))));
}

#[test]
fn what_stands_up_is_seen_as_a_flat_lidar_would() {
    let world = hall(12, 1).world;
    let from: Transform3 = at(8.0, 7.0, 0.5, 0.0);
    let flat = look(&world, &from, Lidar2 { beam: thunderjaw_sim::Beam { min_range: 0.1, max_range: 20.0, noise: 0.0 }, ..Lidar2::default() }, 1);
    let made = ToScan::default().scan(&look(&world, &from, Lidar3::default(), 1), &at(0.0, 0.0, 0.5, 0.0)).unwrap();
    assert_eq!((made.ranges.len(), made.start_angle, made.angle_step), (flat.ranges.len(), flat.start_angle, flat.angle_step));
    let far = |(a, b): (&f64, &f64)| (a - b).abs() > 0.15;
    let different = made.ranges.iter().zip(&flat.ranges).filter(|(a, b)| far((a, b))).count();
    assert!(different < 15, "{different}"); // only beams that just miss a corner
}

#[test]
fn a_hill_is_not_a_wall() {
    let field = WorldGen { place: Place::Field { height: 1.0, spacing: 3.0 }, size: [20.0, 14.0], seed: 4, robot_radius: 0.3 }.build().unwrap().world;
    let ground = |x: f64, y: f64| field.ground_at(&Point2::new(x, y)).0;
    let from: Transform3 = at(10.0, 7.0, ground(10.0, 7.0) + 0.5, 0.0);
    let to_sensor = at(0.0, 0.0, 0.5, 0.0);
    let see = |world| ToScan::default().scan(&look(world, &from, Lidar3::default(), 1), &to_sensor).unwrap().ranges;
    let empty = see(&field);
    assert!(empty.iter().filter(|range| range.is_finite()).count() < 8, "{empty:?}");
    // A crate on the hill in front, and a bar that hangs above it to the left.
    let mut world = field.clone();
    world.add(Solid { at: at(13.0, 7.0, ground(13.0, 7.0) + 0.3, 0.0), ..Solid::block([0.6, 1.0, 1.2], 0.0, 0.0, 0.0) });
    world.add(Solid { at: at(10.0, 9.0, ground(10.0, 9.0) + 1.6, 0.0), ..Solid::block([1.0, 0.2, 0.2], 0.0, 0.0, 0.0) });
    let ranges = see(&world);
    assert!(ranges[175..=185].iter().all(|range| (range - 2.7).abs() < 0.1), "{:?}", &ranges[175..=185]);
    assert!(ranges[265..=275].iter().filter(|range| **range < 3.0).count() == 0, "{:?}", &ranges[265..=275]);
}

#[test]
fn a_scan_asks_for_a_band_that_makes_sense() {
    let cloud = PointCloud::<f64>::new(vec![Point3::new(1.0, 0.0, f64::NAN)]);
    let up = Transform3::identity();
    assert_eq!(ToScan::default().scan(&cloud, &up).unwrap_err(), Error::Point(0));
    for bad in [ToScan { beams: 0, ..Default::default() }, ToScan { low: 0.9, ..Default::default() }, ToScan { low: 0.0, ..Default::default() }, ToScan { steepest: -1.0, ..Default::default() }] {
        assert!(matches!(bad.scan(&PointCloud::default(), &up), Err(Error::Setting(_))));
    }
    let nothing = ToScan { beams: 90, ..Default::default() }.scan(&PointCloud::<f64>::default(), &up).unwrap();
    assert!(nothing.ranges.len() == 90 && nothing.ranges.iter().all(|range| *range == f64::INFINITY));
}

/// Noise puts the upper points of a wall in front of its foot, and between two rings that meet the
/// floor far apart there is room for a slope that leads up to them.
#[test]
fn a_far_wall_is_not_a_slope() {
    let world = hall(0, 1).world;
    for seed in 0..10 {
        let from: Transform3 = at(1.0 + seed as f64 * 0.3, 7.0, 0.45, 0.0);
        let scan = ToScan::default().scan(&look(&world, &from, Lidar3::default(), seed), &at(0.0, 0.0, 0.45, 0.0)).unwrap();
        for (beam, range) in scan.ranges.iter().enumerate() {
            let way = Vector3::new(scan.angle(beam).cos(), scan.angle(beam).sin(), 0.0);
            let truth = world.cast_ray(&from.translation.into(), &way, 30.0).unwrap().range;
            assert!((range - truth).abs() < 0.15 || truth > 18.5, "beam {beam}: {range}, but {truth}");
        }
    }
}
