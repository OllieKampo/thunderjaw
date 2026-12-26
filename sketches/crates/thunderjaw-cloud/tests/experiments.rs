//! The comparisons behind the choices. `cargo test --release -p thunderjaw-cloud --test experiments -- --ignored --nocapture`
mod common;
use common::*;
use std::time::Instant;
use thunderjaw_cloud::*;
use thunderjaw_core::*;
use thunderjaw_sim::{Kinematic, Lidar2, Lidar3, Omni, Place, Simulation, WorldGen};

fn ms<R>(name: &str, f: impl Fn() -> R) -> R {
    let mut best = f64::INFINITY;
    let mut out = None;
    for _ in 0..3 { let t = Instant::now(); out = Some(f()); best = best.min(t.elapsed().as_secs_f64() * 1e3); }
    println!("  {name:34} {best:9.2} ms");
    out.unwrap()
}

#[test]
#[ignore]
fn what_each_part_costs() {
    fn go<T: Float>(name: &str, lidar: Lidar3<T>) {
        let world = hall(12, 3).world;
        let a = look(&world, &at::<T>(9.0, 7.0, 0.5, 0.2), lidar.clone(), 1);
        let b = look(&world, &at::<T>(9.2, 7.1, 0.5, 0.25), lidar, 2);
        println!("{name}: {} points", a.len());
        let index = ms("index", || CloudIndex::new(a.clone()).unwrap());
        let mut index2 = index.clone();
        ms("nearest, all points", || b.points.iter().filter_map(|p| index.nearest(p, T::lit(0.5))).count());
        ms("statistical outliers", || StatisticalOutliers::default().keep(&index).unwrap());
        ms("radius outliers", || RadiusOutliers::default().keep(&index).unwrap());
        let normals = ms("normals", || Normals::default().estimate(&index).unwrap());
        index2.set_normals(normals).unwrap();
        let thin = ms("voxels 0.1", || Voxels::default().thin(&a).unwrap());
        println!("  thinned to {}", thin.len());
        let ground = ms("ground", || PlaneFit::ground().find(&a, &mut Rng::new(1)).unwrap().unwrap());
        let above = CloudIndex::new(a.without(&ground.points)).unwrap();
        let found = ms("clusters", || Clusters::default().find(&above).unwrap());
        println!("  {} clusters", found.len());
        ms("to scan", || ToScan::default().scan(&a, &at(0.0, 0.0, 0.5, 0.0)).unwrap());
        let r = ms("icp point to plane", || Icp::default().align(&b, &index2, Transform3::identity()).unwrap());
        println!("  steps {} overlap {:.3} error {:.4} at {:?}", r.steps, r.overlap.to_f64(), r.error.to_f64(), r.fixed_to_moving.translation);
        let r = ms("icp point to point", || Icp { pairing: Pairing::PointToPoint, ..Icp::default() }.align(&b, &index2, Transform3::identity()).unwrap());
        println!("  steps {} overlap {:.3} error {:.4} at {:?}", r.steps, r.overlap.to_f64(), r.error.to_f64(), r.fixed_to_moving.translation);
        let mut small = CloudIndex::new(Voxels::default().thin(&a).unwrap()).unwrap();
        Normals::default().add_to(&mut small).unwrap();
        let thin = Voxels::default().thin(&b).unwrap();
        let r = ms("icp on thinned clouds", || Icp::default().align(&thin, &small, Transform3::identity()).unwrap());
        println!("  steps {} overlap {:.3} error {:.4} at {:?}", r.steps, r.overlap.to_f64(), r.error.to_f64(), r.fixed_to_moving.translation);
    }
    println!("true motion {:?}", (at::<f64>(9.0, 7.0, 0.5, 0.2).inverse() * at(9.2, 7.1, 0.5, 0.25)).translation);
    go::<f64>("16 rings, f64", Lidar3::default());
    go::<f64>("64 rings, f64", fine(1024));
    go::<f32>("64 rings, f32", fine(1024));
}

/// The true surface normal at a point of a cloud, from the world itself: cast a ray at it.
fn truth(world: &thunderjaw_sim::World, from: &Transform3, point: &Point3<f64>) -> Vector3<f64> {
    let hit = world.cast_ray(&from.translation.into(), &from.direction_to_parent(point.coords.normalize()), 100.0).unwrap();
    from.direction_to_child(hit.normal)
}

#[test]
#[ignore]
fn which_normals_to_trust() {
    for (name, lidar) in [("16 rings", Lidar3::default()), ("64 rings", fine(512))] {
        for thinned in [false, true] {
            for neighbours in [6, 12, 20] {
                for sure in [f64::INFINITY, 0.3, 0.2, 0.1, 0.05] {
                    let (mut all, mut given, mut wrong, mut square) = (0, 0, 0, 0.0);
                    for seed in 0..6 {
                        let world = hall(12, seed).world;
                        let from = at(6.0 + seed as f64 * 1.5, 7.0, 0.5, 0.3);
                        let mut cloud = look(&world, &from, lidar.clone(), seed);
                        if thinned { cloud = Voxels { size: 0.1 }.thin(&cloud).unwrap() }
                        let index = CloudIndex::new(cloud).unwrap();
                        let normals = Normals { neighbours, sure, ..Normals::default() }.estimate(&index).unwrap();
                        for (normal, point) in normals.iter().zip(&index.cloud().points) {
                            all += 1;
                            if normal.norm() == 0.0 { continue }
                            given += 1;
                            let off = normal.dot(&truth(&world, &from, point)).clamp(-1.0, 1.0).acos();
                            if off > 0.35 { wrong += 1 } else { square += off * off }
                        }
                    }
                    println!("{name} thinned {thinned:5} neighbours {neighbours:2} sure {sure:4}: {:5.1} % have one, {:4.1} % of them wrong by over 20 degrees, others off by {:.1} degrees",
                        100.0 * given as f64 / all as f64, 100.0 * wrong as f64 / given as f64, (square / (given - wrong) as f64).sqrt().to_degrees());
                }
            }
        }
    }
}

#[test]
#[ignore]
fn is_the_largest_plane_the_ground() {
    for (name, lidar) in [("16 rings", Lidar3::default()), ("64 rings", fine(512))] {
        let (mut any, mut level, mut share, mut off, mut times) = (0, 0, 0.0, 0.0f64, 0);
        let mut places = 0;
        for seed in 0..80 {
            let world = hall(12, seed).world;
            let from: Transform3 = at(4.0 + (seed % 12) as f64, 4.0 + (seed % 7) as f64, 0.5, 0.3);
            if !clear(&world, &from, 0.2) { continue }
            places += 1;
            let cloud = look(&world, &from, lidar.clone(), seed);
            let up = |found: &Option<OnPlane>| found.as_ref().is_some_and(|f| f.plane.normal.z > 0.9 && (f.plane.offset + 0.5).abs() < 0.1);
            any += usize::from(up(&PlaneFit::default().find(&cloud, &mut Rng::new(seed)).unwrap()));
            let found = PlaneFit::ground().find(&cloud, &mut Rng::new(seed)).unwrap();
            level += usize::from(up(&found));
            if !up(&found) { println!("   seed {seed}: {:?}", found.as_ref().map(|f| (f.plane, f.points.len(), cloud.len()))) }
            if let Some(f) = found { share += f.points.len() as f64 / cloud.len() as f64; off = off.max(f.plane.normal.z.min(1.0).acos()); times += 1 }
        }
        println!("{name}: the largest plane is the floor in {any} of {places} places, the largest level one in {level}; it has {:.0} % of the points and is tilted by at most {:.2} degrees", 100.0 * share / times as f64, off.to_degrees());
    }
}

#[test]
#[ignore]
fn which_outliers_go() {
    // Stray points anywhere in the air, as rain or dust gives them.
    println!("kept: stray points | real ones nearer than 5 m, 5 to 10 m, further");
    for (name, lidar) in [("16 rings", Lidar3::default()), ("64 rings", fine(512))] {
        let judge = |what: &str, keep: &dyn Fn(&CloudIndex) -> Vec<u32>| {
            let mut kept = [0usize; 4]; let mut all = [0usize; 4];
            for seed in 0..6 {
                let world = hall(12, seed).world;
                let mut cloud = look(&world, &at(8.0 + seed as f64, 7.0, 0.5, 0.3), lidar.clone(), seed);
                let real = cloud.len();
                let mut rng = Rng::new(seed);
                for i in 0..real / 50 {
                    // Along a beam, so before the thing the beam would have hit.
                    let point = cloud.points[(i * 50 + 7) % real];
                    cloud.points.push(Point3::from(point.coords * (0.1 + 0.8 * rng.uniform::<f64>())));
                }
                let class = |i: usize| if i >= real { 0 } else { match cloud.points[i].coords.norm() { r if r < 5.0 => 1, r if r < 10.0 => 2, _ => 3 } };
                for i in 0..cloud.len() { all[class(i)] += 1 }
                let index = CloudIndex::new(cloud.clone()).unwrap();
                for i in keep(&index) { kept[class(i as usize)] += 1 }
            }
            let s: Vec<String> = kept.iter().zip(all).map(|(k, a)| format!("{:5.1} %", 100.0 * *k as f64 / a as f64)).collect();
            println!("{name} {what:42} {}", s.join("  "));
        };
        for spread in [1.0, 2.0] { judge(&format!("statistical, 10 neighbours, spread {spread}"), &|i| StatisticalOutliers { neighbours: 10, spread }.keep(i).unwrap()) }
        for (radius, per_metre) in [(0.2, 0.0), (0.3, 0.0), (0.5, 0.0), (0.1, 0.03), (0.1, 0.04), (0.1, 0.06), (0.05, 0.04)] {
            judge(&format!("radius {radius} + {per_metre} a metre, 3 others"), &|i| RadiusOutliers { radius, per_metre, least: 3 }.keep(i).unwrap())
        }
    }
}

/// How far two poses are apart, in mm and in milliradians.
fn apart(a: &Transform3, b: &Transform3) -> (f64, f64) {
    let off = a.inverse() * *b;
    (off.translation.norm() * 1e3, off.rotation.angle() * 1e3)
}

fn prepared(cloud: &PointCloud) -> CloudIndex {
    let mut index = CloudIndex::new(Voxels { size: 0.1 }.thin(cloud).unwrap()).unwrap();
    Normals::default().add_to(&mut index).unwrap();
    index
}

#[test]
#[ignore]
fn how_good_a_guess_icp_needs() {
    for (name, lidar) in [("16 rings", Lidar3::default()), ("64 rings", fine(512))] {
        for pairing in [Pairing::PointToPlane, Pairing::PointToPoint] {
            for reach in [1.0, 2.0] {
                for (shift, turn) in [(0.1, 0.02), (0.3, 0.05), (1.0, 0.2), (1.5, 0.35), (2.0, 0.5)] {
                    let (mut good, mut runs, mut worst, mut steps, mut sum) = (0, 0, 0.0f64, 0, 0.0);
                    for seed in 0..12u64 {
                        let world = hall(12, seed).world;
                        let from: Transform3 = at(5.0 + (seed % 10) as f64, 5.0 + (seed % 5) as f64, 0.5, 0.3);
                        if !clear(&world, &from, 1.8) { continue }
                        let way = seed as f64 * 2.4;
                        let motion = at(shift * way.cos(), shift * way.sin(), 0.0, turn);
                        let to = from * motion;
                        let fixed = prepared(&look(&world, &from, lidar.clone(), seed));
                        let moving = Voxels { size: 0.1 }.thin(&look(&world, &to, lidar.clone(), seed + 100)).unwrap();
                        let icp = Icp { pairing, reach, steps: 100, ..Icp::default() };
                        let Ok(found) = icp.align(&moving, &fixed, Transform3::identity()) else { runs += 1; continue };
                        let (mm, _) = apart(&found.fixed_to_moving, &motion);
                        runs += 1; steps += found.steps;
                        if mm < 100.0 { good += 1; worst = worst.max(mm); sum += mm }
                    }
                    println!("{name} {pairing:?} reach {reach} moved {shift} m, {turn} rad: {good} of {runs} found, off by {:.1} mm on average and {worst:.1} at most, {:.0} steps", sum / good as f64, steps as f64 / runs as f64);
                }
            }
        }
    }
}

#[test]
#[ignore]
fn along_an_empty_corridor() {
    use thunderjaw_core::Solid;
    let mut world = thunderjaw_sim::World::new();
    for side in [-1.0, 1.0] { world.add(Solid::block([200.0, 0.2, 3.0], 0.0, side * 1.6, 0.0)); }
    for hold in [1e-9, 0.001, 0.01, 0.1] {
        let (mut along, mut other, mut loose, mut share) = (0.0f64, 0.0f64, [0; 7], 0.0f64);
        for seed in 0..20 {
            let motion: Transform3 = at(0.3, 0.02, 0.0, 0.03);
            let from = at(0.0, 0.1, 0.5, 0.0);
            let fixed = prepared(&look(&world, &from, Lidar3::default(), seed));
            let moving = Voxels { size: 0.1 }.thin(&look(&world, &(from * motion), Lidar3::default(), seed + 100)).unwrap();
            // Odometry is off by 5 cm along the corridor and across it.
            let guess = motion * at(0.05, 0.05, 0.0, 0.02);
            let found = Icp { hold, ..Icp::default() }.align(&moving, &fixed, guess).unwrap();
            let off = motion.inverse() * found.fixed_to_moving;
            along = along.max((off.translation.x).abs()); other = other.max(off.translation.y.abs());
            loose[found.loose as usize] += 1;
            share = share.max(found.error);
        }
        println!("hold {hold}: off by at most {:.1} cm along and {:.1} mm across; loose directions 0 to 6: {loose:?}", along * 100.0, other * 1e3);
    }
}

#[test]
#[ignore]
fn when_things_have_moved() {
    // A third of what one cloud shows is not in the other: a crowd of boxes that has moved on.
    for (name, lidar) in [("16 rings", Lidar3::default()), ("64 rings", fine(512))] {
        for (reach, close) in [(1.0, 1.0), (1.0, 0.3), (1.0, 0.2), (1.0, 0.12), (2.0, 0.2)] {
            for shift in [0.1, 0.5, 1.0] {
                let (mut sum, mut worst, mut runs, mut steps, mut lost) = (0.0, 0.0f64, 0, 0, 0);
                for seed in 0..20u64 {
                    let world = hall(12, seed).world;
                    let from: Transform3 = at(5.0 + (seed % 10) as f64, 5.0 + (seed % 5) as f64, 0.5, 0.3);
                    let way = seed as f64 * 2.4;
                    let motion = at(shift * way.cos(), shift * way.sin(), 0.0, 0.05);
                    let to = from * motion;
                    if !clear(&world, &from, 1.0) { continue }
                    let crowd = |world: &thunderjaw_sim::World, late: f64| {
                        let mut world = world.clone();
                        for i in 0..6 {
                            let a = i as f64 * 1.05 + 0.3;
                            world.add(Solid::block([0.5, 0.5, 1.8], from.translation.x + 2.5 * a.cos() + late, from.translation.y + 2.5 * a.sin(), 0.0));
                        }
                        world
                    };
                    let fixed = prepared(&look(&crowd(&world, 0.0), &from, lidar.clone(), seed));
                    let moving = Voxels { size: 0.1 }.thin(&look(&crowd(&world, 0.25), &to, lidar.clone(), seed + 100)).unwrap();
                    let found = Icp { reach, close, ..Icp::default() }.align(&moving, &fixed, Transform3::identity()).unwrap();
                    let (mm, _) = apart(&found.fixed_to_moving, &motion);
                    if mm > 150.0 { lost += 1; continue }
                    runs += 1; steps += found.steps; sum += mm; worst = worst.max(mm);
                }
                println!("{name} reach {reach} close {close} moved {shift}: off by {:.1} mm on average, {worst:.1} at most, {:.1} steps, {lost} lost of {}", sum / runs as f64, steps as f64 / runs as f64, runs + lost);
            }
        }
    }
}

#[test]
#[ignore]
fn how_sure_a_pose_is() {
    // Whether the covariance says what the errors are: the sum of six squares, each worth one.
    let world = hall(12, 4).world;
    let from: Transform3 = at(9.0, 6.0, 0.5, 0.3);
    assert!(clear(&world, &from, 1.0));
    let motion = at(0.2, 0.1, 0.0, 0.05);
    for (name, lidar) in [("16 rings", Lidar3::default()), ("64 rings", fine(512))] {
        for thinned in [true, false] {
            let (mut sum, mut runs, mut errors) = (0.0, 0.0, vec![]);
            let mut square = Matrix::<f64, 6, 6>::zeros();
            let mut said = Matrix::<f64, 6, 6>::zeros();
            for seed in 0..60 {
                let mut fixed = CloudIndex::new(look(&world, &from, lidar.clone(), seed)).unwrap();
                let mut moving = look(&world, &(from * motion), lidar.clone(), seed + 1000);
                if thinned { fixed = CloudIndex::new(Voxels { size: 0.1 }.thin(fixed.cloud()).unwrap()).unwrap(); moving = Voxels { size: 0.1 }.thin(&moving).unwrap() }
                Normals::default().add_to(&mut fixed).unwrap();
                let found = Icp::default().align(&moving, &fixed, motion).unwrap();
                let off = found.fixed_to_moving.minus(&motion).to_vector();
                let covariance = found.covariance(found.error).unwrap();
                sum += (off.transpose() * covariance.try_inverse().unwrap() * off)[0] / 6.0;
                square += off * off.transpose(); said += covariance; errors.push(found.error); runs += 1.0;
            }
            let root = |m: &Matrix<f64, 6, 6>| (0..6).map(|i| format!("{:.2}", (m[(i, i)] / runs).sqrt() * 1e3)).collect::<Vec<_>>().join(" ");
            println!("{name} thinned {thinned:5}: squared error over covariance {:.1}; true spread {} (mm, mrad); said {}; error {:.4}", sum / runs, root(&square), root(&said), errors.iter().sum::<f64>() / runs);
        }
    }
}

#[test]
#[ignore]
fn where_the_middle_of_a_thing_is() {
    // A sensor sees only the near side. How far behind the seen points is the middle, as a share of the width seen?
    let things: [(&str, Shape); 5] = [
        ("post 0.3", Shape::Cylinder { radius: 0.15, height: 1.7 }), ("person 0.5", Shape::Cylinder { radius: 0.25, height: 1.7 }),
        ("crate 0.5", Shape::Box { size: Vector3::new(0.5, 0.5, 0.8) }), ("crate 1.0", Shape::Box { size: Vector3::new(1.0, 1.0, 0.8) }),
        ("shelf 2 x 0.5", Shape::Box { size: Vector3::new(2.0, 0.5, 1.8) }),
    ];
    for (name, lidar) in [("16 rings", Lidar3::default()), ("64 rings", fine(512))] {
        for (thing, shape) in things {
            let (mut behind, mut across, mut share, mut runs, mut missed, mut pieces) = (vec![], vec![], vec![], 0, 0, 0);
            let (mut left, mut squares) = (0.0, 0.0);
            for seed in 0..80u64 {
                let mut rng = Rng::new(seed);
                let (far, way, yaw) = (2.0 + 6.0 * rng.uniform::<f64>(), 6.28 * rng.uniform::<f64>(), 3.14 * rng.uniform::<f64>());
                let height = match shape { Shape::Box { size } => size.z, Shape::Cylinder { height, .. } => height, _ => 0.0 };
                let middle = Point3::new(far * way.cos(), far * way.sin(), height * 0.5);
                let mut world = thunderjaw_sim::World::new();
                world.add(Solid::new(shape, at(middle.x, middle.y, middle.z, yaw)));
                let mut lidar = lidar.clone(); lidar.beam.max_range = 12.0;
                let cloud = look(&world, &at(0.0, 0.0, 0.5, 0.0), lidar, seed);
                let ground = PlaneFit::ground().find(&cloud, &mut rng).unwrap().unwrap();
                let above = CloudIndex::new(cloud.without(&ground.points)).unwrap();
                let found = Clusters::default().find(&above).unwrap();
                let Some(cluster) = found.first() else { missed += 1; continue };
                pieces += found.len() - 1;
                let points = || cluster.points.iter().map(|&i| above.cloud().points[i as usize].coords);
                let mean = points().sum::<Vector3<f64>>() / cluster.points.len() as f64;
                let view = Vector3::new(mean.x, mean.y, 0.0).normalize();
                let side = Vector3::new(-view.y, view.x, 0.0);
                let (low, high) = points().map(|p| p.dot(&side)).fold((f64::MAX, f64::MIN), |(l, h), v| (l.min(v), h.max(v)));
                let off = middle.coords - mean;
                behind.push(off.dot(&view)); across.push(off.dot(&side)); share.push(off.dot(&view) / (high - low)); runs += 1;
                let (flat, said) = (middle - cluster.detection.position, cluster.detection.covariance.try_inverse().unwrap());
                let flat = Vector3::new(flat.x, flat.y, 0.0);
                left += flat.norm(); squares += (flat.transpose() * said * flat)[0] / 2.0;
            }
            let mean = |v: &[f64]| v.iter().sum::<f64>() / v.len() as f64;
            let spread = |v: &[f64]| { let m = mean(v); (v.iter().map(|x| (x - m) * (x - m)).sum::<f64>() / v.len() as f64).sqrt() };
            println!("{name} {thing:14} found {runs}, missed {missed}, extra pieces {pieces}: middle lies {:.2} ± {:.2} m behind, {:.2} ± {:.2} of the width seen, and {:.2} ± {:.2} m aside; as given off by {:.2} m, squared error over covariance {:.1}", mean(&behind), spread(&behind), mean(&share), spread(&share), mean(&across), spread(&across), left / runs as f64, squares / runs as f64);
        }
    }
}

#[test]
#[ignore]
fn a_corridor_with_something_in_it() {
    let mut world = thunderjaw_sim::World::new();
    for side in [-1.0, 1.0] { world.add(Solid::block([200.0, 0.2, 3.0], 0.0, side * 1.6, 0.0)); }
    world.add(Solid::block([0.3, 0.3, 1.0], 4.0, 1.2, 0.0));
    for (name, lidar) in [("16 rings", Lidar3::default()), ("64 rings", fine(512))] {
        for hold in [1e-9, 0.001, 0.003, 0.01, 0.03] {
            let (mut along, mut loose) = (0.0f64, [0; 7]);
            for seed in 0..20 {
                let motion: Transform3 = at(0.3, 0.02, 0.0, 0.03);
                let from = at(0.0, 0.1, 0.5, 0.0);
                let fixed = prepared(&look(&world, &from, lidar.clone(), seed));
                let moving = Voxels { size: 0.1 }.thin(&look(&world, &(from * motion), lidar.clone(), seed + 100)).unwrap();
                let found = Icp { hold, ..Icp::default() }.align(&moving, &fixed, motion * at(0.05, 0.05, 0.0, 0.02)).unwrap();
                along = along.max((motion.inverse() * found.fixed_to_moving).translation.x.abs());
                loose[found.loose as usize] += 1;
            }
            println!("{name} hold {hold}: off by at most {:.1} cm along; loose {loose:?}", along * 100.0);
        }
    }
}

/// Hills with crates and walls on them, seen from a robot whose body stays level, or from one that
/// leans as the ground under it does.
#[test]
#[ignore]
fn a_scan_on_hills() {
    for (name, lidar) in [("16 rings", Lidar3::default()), ("64 rings", fine(720))] {
        for (height, spacing, lean) in [(0.0, 3.0, 0.0), (1.0, 3.0, 0.0), (1.0, 3.0, 0.05), (1.5, 3.0, 0.0), (2.0, 3.0, 0.0)] {
            for steepest in [0.0, 0.5] {
                let (mut rises, mut ghosts, mut walls, mut missed, mut late, mut off) = (0, 0, 0, 0, 0, vec![]);
                for seed in 0..20u64 {
                    let field = WorldGen { place: Place::Field { height, spacing }, size: [20.0, 14.0], seed, robot_radius: 0.3 }.build().unwrap().world;
                    let ground = |x: f64, y: f64| field.ground_at(&Point2::new(x, y)).0;
                    let mut world = field.clone();
                    for i in 0..8 {
                        let (x, y) = (2.0 + 2.2 * i as f64, 3.0 + ((i * 7 + seed as usize) % 5) as f64 * 2.0);
                        world.add(Solid { at: at(x, y, ground(x, y) + 0.4, i as f64), ..Solid::block([0.6, 0.6, 1.2], 0.0, 0.0, 0.0) });
                    }
                    let (x, y) = (10.0 + (seed % 5) as f64, 6.0 + (seed % 3) as f64);
                    let from: Transform3 = at(x, y, ground(x, y) + 0.5, 0.4 * seed as f64);
                    if !clear(&world, &from, 0.6) { continue }
                    let cloud = look(&world, &from, lidar.clone(), seed);
                    let way = &Transform3::new(Rotation::from_euler_angles(0.0, lean, 0.0), Vector3::new(0.0, 0.0, 0.5));
                    let mut scan = ToScan { steepest, ..Default::default() }.scan(&cloud, way).unwrap();
                    if steepest == 0.0 { // a plain band above the robot's own feet
                        scan.ranges = vec![f64::INFINITY; 360];
                        for point in cloud.to_parent(way).points.iter().filter(|p| p.z > 0.15 && p.z < 0.8) {
                            let beam = ((point.y.atan2(point.x) + std::f64::consts::PI).to_degrees()).round() as usize % 360;
                            scan.ranges[beam] = scan.ranges[beam].min(point.x.hypot(point.y));
                        }
                    }
                    for beam in 0..360 {
                        // The truth: where a line that follows the ground 40 cm above it meets a crate.
                        let way = from.direction_to_parent(Vector3::new(scan.angle(beam).cos(), scan.angle(beam).sin(), 0.0));
                        let met = (4..160).map(|i| i as f64 * 0.05).find(|&far| {
                            let (x, y) = (x + way.x * far, y + way.y * far);
                            world.solids().any(|(_, solid)| {
                                let near = solid.at.to_child(Point3::new(x, y, ground(x, y) + 0.4));
                                near.x.abs() < 0.3 && near.y.abs() < 0.3 && near.z.abs() < 0.6
                            })
                        });
                        let told = scan.ranges[beam];
                        rises += 1;
                        match met {
                            Some(far) => {
                                walls += 1;
                                if told > 8.0 { missed += 1 } else if told > far + 0.3 { late += 1 } else if told < far - 0.3 { ghosts += 1 } else { off.push((told - far).abs()) }
                            }
                            None if told < 8.0 => ghosts += 1,
                            None => {}
                        }
                    }
                }
                off.sort_by(f64::total_cmp);
                println!("{name}, bumps {height} m every {spacing} m, tilt wrong by {lean}, steepest {steepest}: {:.1} % of {rises} beams stop at ground, {:.1} % of {walls} at crates see nothing, {:.1} % something behind; off by {:.3} m in the middle",
                    100.0 * ghosts as f64 / rises as f64, 100.0 * missed as f64 / walls as f64, 100.0 * late as f64 / walls as f64, off[off.len() / 2]);
            }
        }
    }
}

/// Two sweeps of a robot that drives and turns, aligned as they are and made steady first.
#[test]
#[ignore]
fn while_the_robot_turns() {
    for (speed, turn) in [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (1.0, 1.0)] {
        for wrong in [None, Some(0.0), Some(0.05)] {
            let (mut sum, mut angle, mut runs) = (0.0, 0.0, 0);
            for seed in 0..20u64 {
                let world = hall(12, seed).world;
                let start: Transform3 = at(5.0 + (seed % 10) as f64, 5.0 + (seed % 5) as f64, 0.5, 0.3);
                if !clear(&world, &start, 1.5) { continue }
                let velocity = VelocityCommand { forward: speed, turn, ..Default::default() };
                let mut sim = Simulation::<f64>::new(world, Duration::from_millis(5), seed);
                let robot = sim.add_robot("rover", Kinematic::new(Omni::default(), start)).unwrap();
                let id = sim.mount(robot, "eye", Transform3::identity(), 10.0, Lidar3 { sweep: Duration::from_millis(100), ..Lidar3::default() }).unwrap();
                let mut seen = vec![];
                for step in 0..300 {
                    if step == 125 { sim.send(robot, Action::Velocity(velocity)).unwrap() } // still at first
                    let now = sim.step().unwrap().readings_of(id).next().map(|r| r.value.clone());
                    if let Some(cloud) = now { seen.push((sim.robot(robot).unwrap().state().pose, cloud)) }
                }
                let moving = Twist3 { linear: Vector3::new(speed, 0.0, 0.0), angular: Vector3::new(0.0, 0.0, turn) };
                let (first, second) = (&seen[5], &seen[13]);
                let made = |cloud: &PointCloud, moving: Twist3| match wrong { None => PointCloud { ages: None, ..cloud.clone() }, Some(share) => steady(cloud, &(moving * (1.0 + share))).unwrap() };
                let motion = first.0.inverse() * second.0;
                let found = Icp::default().align(&Voxels { size: 0.1 }.thin(&made(&second.1, moving)).unwrap(), &prepared(&made(&first.1, Twist3::zero())), motion).unwrap();
                let (far, turned) = apart(&motion, &found.fixed_to_moving);
                sum += far; angle += turned; runs += 1;
            }
            let how = match wrong { None => "as they are".into(), Some(share) => format!("steady, speed off by {:.0} %", share * 100.0) };
            println!("{speed} m/s and {turn} rad/s, {how}: off by {:.1} mm and {:.2} mrad", sum / runs as f64, angle / runs as f64);
        }
    }
}

/// The same alignment for the flat scans of a 2D lidar, as scan matching will use it.
#[test]
#[ignore]
fn flat_scans() {
    for pairing in [Pairing::PointToPlane, Pairing::PointToPoint] {
        for (shift, turn) in [(0.05, 0.02), (0.2, 0.1), (0.5, 0.2), (1.0, 0.35)] {
            let (mut sum, mut angle, mut good, mut runs, mut loose, mut tilt, mut steps) = (0.0, 0.0, 0, 0, 0, 0.0f64, 0);
            let mut spent = 0.0;
            for seed in 0..40u64 {
                let world = hall(12, seed).world;
                let from: Transform3 = at(5.0 + (seed % 10) as f64, 5.0 + (seed % 5) as f64, 0.4, 0.3);
                if !clear(&world, &from, 0.8) { continue }
                let way = seed as f64 * 2.4;
                let motion = at(0.3 * way.cos(), 0.3 * way.sin(), 0.0, 0.1);
                let cloud = |pose, seed| scan_to_cloud(&look(&world, &pose, Lidar2 { beams: 720, ..Lidar2::default() }, seed), &Sampling::default()).unwrap();
                let clock = std::time::Instant::now();
                let mut fixed = CloudIndex::new(cloud(from, seed)).unwrap();
                Normals { flat: true, neighbours: 10, ..Default::default() }.add_to(&mut fixed).unwrap();
                let guess = motion * at(shift * (way * 2.0).cos(), shift * (way * 2.0).sin(), 0.0, turn);
                let found = Icp { pairing, ..Default::default() }.align(&cloud(from * motion, seed + 100), &fixed, guess).unwrap();
                spent += clock.elapsed().as_secs_f64();
                let (far, turned) = apart(&motion, &found.fixed_to_moving);
                runs += 1; loose += found.loose; steps += found.steps;
                tilt = tilt.max(found.fixed_to_moving.translation.z.abs());
                if far < 50.0 { good += 1; sum += far; angle += turned }
            }
            println!("{pairing:?}, guess off by {shift} m and {turn} rad: {good} of {runs} right, off by {:.1} mm and {:.2} mrad, {:.1} loose, {:.0} steps, out of the plane by {tilt:.1e} m, {:.1} ms",
                sum / good as f64, angle / good as f64, loose as f64 / runs as f64, steps as f64 / runs as f64, 1e3 * spent / runs as f64);
        }
    }
}
