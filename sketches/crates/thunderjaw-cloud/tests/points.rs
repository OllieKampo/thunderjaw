//! The index against a plain search, and what keeps, drops and joins points.
mod common;
use common::*;
use thunderjaw_cloud::{Error, *};
use thunderjaw_core::*;
use thunderjaw_sim::Lidar3;

fn scattered<T: Float>(count: usize, seed: u64) -> Vec<Point3<T>> {
    let mut rng = Rng::new(seed);
    (0..count).map(|i| {
        let mut at = [(); 3].map(|()| rng.uniform::<T>() * T::lit(10.0));
        if i % 3 == 0 { at[i % 2] = T::lit(4.0) } // on a wall, with one coordinate the same
        if i % 7 == 0 { at = [T::one(); 3] } // in one place
        at.into()
    }).collect()
}

fn as_a_plain_search_does<T: Float>() {
    for count in [0, 1, 15, 16, 17, 33, 1000, 5000] {
        let points = scattered::<T>(count, 1);
        let index = CloudIndex::new(PointCloud::new(points.clone())).unwrap();
        for to in scattered::<T>(60, 2) {
            let square = |i: usize| { let off = points[i] - to; off.x * off.x + off.y * off.y + off.z * off.z };
            let mut all: Vec<(T, u32)> = (0..count).map(|i| (square(i), i as u32)).collect();
            all.sort_by(|a, b| a.partial_cmp(b).unwrap());
            let is = |found: Vec<Near<T>>, wanted: &[(T, u32)]| {
                let wanted: Vec<_> = wanted.iter().map(|&(far, point)| Near { point, distance: far.sqrt() }).collect();
                assert_eq!(found, wanted);
            };
            let near = T::lit(1.3);
            let inside = all.partition_point(|(far, _)| *far <= near * near);
            is(index.nearest(&to, T::INFINITY).into_iter().collect(), &all[..count.min(1)]);
            is(index.nearest(&to, near).into_iter().collect(), &all[..inside.min(1)]);
            is(index.nearest_few(&to, 12, T::INFINITY), &all[..count.min(12)]);
            is(index.nearest_few(&to, 12, near), &all[..inside.min(12)]);
            is(index.within(&to, near), &all[..inside]);
            assert!(index.nearest_few(&to, 0, near).is_empty());
        }
    }
}
#[test]
fn the_index_finds_what_a_plain_search_does() { as_a_plain_search_does::<f64>(); as_a_plain_search_does::<f32>() }

#[test]
fn a_cloud_that_makes_no_sense_is_refused() {
    let mut cloud = PointCloud::<f64>::new(scattered(10, 1));
    cloud.points[4].y = f64::NAN;
    assert_eq!(CloudIndex::new(cloud.clone()).unwrap_err(), Error::Point(4));
    assert_eq!(Voxels::default().thin(&cloud).unwrap_err(), Error::Point(4));
    cloud.points[4].y = f64::INFINITY;
    assert_eq!(CloudIndex::new(cloud.clone()).unwrap_err(), Error::Point(4));
    cloud.points[4].y = 1.0;
    cloud.intensity = Some(vec![0.0; 9]);
    assert!(matches!(CloudIndex::new(cloud.clone()), Err(Error::Cloud(_))));
    cloud.intensity = None;
    let mut index = CloudIndex::new(cloud).unwrap();
    assert!(index.set_normals(vec![Vector3::z(); 9]).is_err());
    assert!(index.cloud().normals.is_none());
    for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert!(matches!(Voxels { size: bad }.thin(index.cloud()), Err(Error::Setting(_))));
    }
    assert!(RadiusOutliers { radius: f64::NAN, ..Default::default() }.keep(&index).is_err());
    assert!(StatisticalOutliers { neighbours: 0, spread: 1.0 }.keep(&index).is_err());
}

fn cubes<T: Float>(far: f64) {
    // Far from the origin as well as near it, and on both sides of zero.
    let shift = Vector3::new(T::lit(far), T::lit(-far), T::zero());
    let mut cloud = PointCloud::new(scattered::<T>(4000, 3).iter().map(|p| p + shift - Vector3::repeat(T::lit(5.0))).collect());
    cloud.intensity = Some((0..4000).map(|i| T::lit(f64::from(i))).collect());
    let size = T::lit(0.5);
    let thin = Voxels { size }.thin(&cloud).unwrap();
    let cube = |p: &Point3<T>| [0, 1, 2].map(|i| (p[i] / size).floor().to_f64() as i64);
    let mut kept: Vec<([i64; 3], Vec<usize>)> = vec![];
    for (i, p) in cloud.points.iter().enumerate() {
        match kept.iter_mut().find(|(c, _)| *c == cube(p)) { Some((_, all)) => all.push(i), None => kept.push((cube(p), vec![i])) }
    }
    assert_eq!(kept.len(), thin.len());
    let exact = 1e-9_f64.max(8.0 * far * T::default_epsilon().to_f64()).max(20.0 * T::default_epsilon().to_f64());
    for (place, (_, all)) in kept.iter().enumerate() {
        for axis in 0..3 {
            let mean = all.iter().map(|&i| cloud.points[i][axis].to_f64()).sum::<f64>() / all.len() as f64;
            assert!((thin.points[place][axis].to_f64() - mean).abs() < exact);
        }
        let mean = all.iter().map(|&i| i as f64).sum::<f64>() / all.len() as f64;
        assert!((thin.intensity.as_ref().unwrap()[place].to_f64() - mean).abs() < 1e-3);
    }
}
#[test]
fn a_cube_gives_its_average() { cubes::<f64>(0.0); cubes::<f64>(1000.0); cubes::<f32>(0.0); cubes::<f32>(1000.0) }

#[test]
fn both_sides_of_a_thin_wall_leave_no_normal() {
    let mut cloud = PointCloud::<f64>::new(vec![[0.1, 0.1, 0.1].into(), [0.12, 0.1, 0.1].into(), [0.6, 0.1, 0.1].into()]);
    cloud.normals = Some(vec![Vector3::x(), -Vector3::x(), Vector3::y()]);
    let thin = Voxels { size: 0.5 }.thin(&cloud).unwrap();
    assert_eq!(thin.normals.unwrap(), [Vector3::zeros(), Vector3::y()]);
}

#[test]
fn a_cloud_keeps_what_it_knows_about_its_points() {
    let mut cloud = PointCloud::<f64>::new(scattered(6, 1));
    cloud.intensity = Some((0..6).map(f64::from).collect());
    cloud.normals = Some(vec![Vector3::x(); 6]);
    let some = cloud.select(&[5, 2]);
    assert_eq!((some.points[0], some.intensity.clone().unwrap()), (cloud.points[5], vec![5.0, 2.0]));
    assert_eq!(cloud.without(&[5, 2]).intensity.unwrap(), [0.0, 1.0, 3.0, 4.0]);
    let pose = at(1.0, 2.0, 3.0, 0.5);
    let moved = cloud.to_parent(&pose);
    assert!((moved.points[3] - pose.to_parent(cloud.points[3])).norm() < 1e-14);
    assert!((moved.normals.as_ref().unwrap()[0] - pose.direction_to_parent(Vector3::x())).norm() < 1e-14);
    assert_eq!(moved.seen_from, Point3::new(1.0, 2.0, 3.0));
    // What only one of two clouds knows is lost.
    let mut both = cloud.clone();
    both.append(&PointCloud { normals: None, ..some });
    assert_eq!((both.len(), both.intensity.as_ref().unwrap().len(), both.normals.clone()), (8, 8, None));
    both.validate().unwrap();
    let mut none = PointCloud::default();
    none.append(&cloud);
    assert_eq!(none, cloud);
}

#[test]
fn stray_points_go_and_far_ones_stay() {
    let world = hall(12, 2).world;
    let mut cloud = look(&world, &at::<f64>(8.0, 7.0, 0.5, 0.3), Lidar3::default(), 1);
    let real = cloud.len();
    let mut rng = Rng::new(5);
    for i in 0..100 { cloud.points.push(Point3::from(cloud.points[i * 40].coords * (0.2 + 0.6 * rng.uniform::<f64>()))) }
    let index = CloudIndex::new(cloud).unwrap();
    let count = |kept: Vec<u32>| (kept.iter().filter(|&&i| i as usize >= real).count(), kept.iter().filter(|&&i| (i as usize) < real).count());
    let (stray, kept) = count(RadiusOutliers::default().keep(&index).unwrap());
    assert!(stray <= 8 && kept as f64 > 0.97 * real as f64, "{stray} {kept} of {real}");
    // One limit for the whole cloud does worse at both.
    let (more, less) = count(StatisticalOutliers::default().keep(&index).unwrap());
    assert!(more > 3 * stray && less < kept, "{more} {less}");
}
