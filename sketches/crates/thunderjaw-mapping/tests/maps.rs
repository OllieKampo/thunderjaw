mod common;
use common::*;
use thunderjaw_core::*;
use thunderjaw_mapping::{Error, *};

fn l<T: Float>(value: f64) -> T { T::lit(value) }
fn p2<T: Float>(x: f64, y: f64) -> Point2<T> { Point2::new(l(x), l(y)) }
fn grid<T: Float>() -> OccupancyGrid<T> { OccupancyGrid::new(MapSettings::default()).unwrap() }
/// A wall straight ahead, a beam in each of its cells.
fn wall<T: Float>(x: f64) -> Vec<Point2<T>> { (-20..=20).map(|i| p2(x, f64::from(i) * 0.05 + 0.02)).collect() }

fn beams<T: Float>() {
    let mut map = grid::<T>();
    assert_eq!((map.state(&p2(1.0, 0.0)), map.grid().len()), (CellState::Unknown, 0));
    assert!(map.chance(&p2(1.0, 0.0)) == l(0.5));
    map.add(p2(0.02, 0.02), &wall(2.02), &[p2(-3.0, 0.02)]).unwrap();
    assert_eq!(map.state(&p2(1.0, 0.02)), CellState::Free);
    assert_eq!(map.state(&p2(2.02, 0.5)), CellState::Occupied);
    assert_eq!(map.state(&p2(2.2, 0.02)), CellState::Unknown);
    // Beams stop clearing two cells before their end, unless nothing ended them.
    assert_eq!(map.state(&p2(1.97, 0.02)), CellState::Unknown);
    assert_eq!(map.state(&p2(1.87, 0.02)), CellState::Free);
    assert_eq!(map.state(&p2(-2.97, 0.02)), CellState::Free);
    let near = |a: T, b: f64| (a - l(b)).abs() < l(1e-3);
    assert!(near(map.chance(&p2(2.02, 0.5)), 0.7) && near(map.chance(&p2(1.0, 0.02)), 0.4), "{} {}", map.chance(&p2(2.02, 0.5)), map.chance(&p2(1.0, 0.02)));
    // It answers planners: what nobody has seen is in the way, unless one is hopeful.
    let (from, to) = (p2(0.0, 0.02), p2(5.0, 0.02));
    assert!(!map.is_free(&p2(3.0, 0.02)) && map.hopeful().is_free(&p2(3.0, 0.02)));
    assert!(near(map.first_hit(&from, &to).unwrap().x, 1.95) && near(map.hopeful().first_hit(&from, &to).unwrap().x, 2.0));
    assert!(near(map.hopeful().clearance(&p2(1.5, 0.02)).unwrap(), 0.5));
    assert!(map.hopeful().is_segment_free(&p2(0.0, 0.0), &p2(0.0, 9.0)) && !map.is_segment_free(&p2(0.0, 0.0), &p2(0.0, 9.0)));
    // A beam that hit nothing clears its way as far as the lidar can see, or as far as beams count.
    let scan = |max_range| LaserScan { start_angle: l(0.0), angle_step: l(1.0), min_range: l(0.0), max_range, ranges: vec![T::INFINITY, -T::INFINITY], sweep: Duration::ZERO };
    for (max_range, reach, cells) in [(l(8.0), l(30.0), 161), (T::INFINITY, l(30.0), 601), (T::INFINITY, T::INFINITY, 0)] {
        let mut map = OccupancyGrid::<T>::new(MapSettings { reach, ..Default::default() }).unwrap();
        map.add_scan(&scan(max_range), &at(0.02, 0.02, 0.3, 0.0)).unwrap();
        assert_eq!((0..800).filter(|i| map.is_free(&p2(f64::from(*i) * 0.05 + 0.04, 0.02))).count(), cells);
    }
}
#[test] fn beams_clear_their_way_and_mark_their_end() { beams::<f64>(); beams::<f32>() }

fn once<T: Float>() {
    // A thousand beams that end in one cell say no more than one, and those that pass through the
    // end of another say nothing.
    let mut map = grid::<T>();
    let mut hits = vec![p2(2.02, 0.02); 1000];
    hits.extend((0..500).map(|_| p2(4.02, 0.02)));
    map.add(p2(0.02, 0.02), &hits, &[]).unwrap();
    assert!((map.chance(&p2(2.02, 0.02)) - l(0.7)).abs() < l(1e-3) && (map.chance(&p2(1.0, 0.02)) - l(0.4)).abs() < l(1e-3));
    // However sure it was, a door that opens is free after ten scans, and one that closes shut after four.
    let (closed, open): (Vec<Point2<T>>, _) = (wall(2.02), [p2(4.0, 0.02)]);
    for _ in 0..200 { map.add(p2(0.02, 0.02), &closed, &[]).unwrap(); }
    let mut scans = |hits: &[Point2<T>], want| (1..).find(|_| { map.add(p2(0.02, 0.02), hits, &open[hits.len().min(1)..]).unwrap(); map.state(&p2(2.02, 0.02)) == want }).unwrap();
    assert_eq!((scans(&[], CellState::Free), (0..200).map(|_| scans(&[], CellState::Free)).max()), (10, Some(1)));
    assert_eq!(scans(&closed, CellState::Occupied), 4);
}
#[test] fn a_cell_changes_once_in_a_scan() { once::<f64>(); once::<f32>() }

fn changes<const D: usize, T: Float>() {
    // Whatever a scan changes lies in the boxes it gives back, and an updated field is a new one.
    let mut rng = Rng::new(5);
    let mut map = OccupancyMap::<D, T>::new(MapSettings { cell: l(0.1), reach: l(2.0), ..Default::default() }).unwrap();
    let mut any = |far: f64| Point::<T, D>::from(std::array::from_fn(|_| l((rng.uniform::<f64>() - 0.5) * far)));
    let area = map.grid_over(&Bounds { low: [l(-1.5); D].into(), high: [l(1.5); D].into() });
    let mut field = DistanceField::new(&map.hopeful(), area, l(0.6)).unwrap();
    for _ in 0..40 {
        let before = map.clone();
        let (from, hits, open): (_, Vec<_>, Vec<_>) = (any(2.0), (0..30).map(|_| any(5.0)).collect(), (0..5).map(|_| any(5.0)).collect());
        let boxes = map.add(from, &hits, &open).unwrap();
        for index in 0..area.len() {
            let at = area.center(area.cell(index));
            assert!(before.state(&at) == map.state(&at) || boxes.iter().any(|area| area.contains(&at)));
        }
        field.update(&map.hopeful(), &boxes);
        assert!(field == DistanceField::new(&map.hopeful(), area, l(0.6)).unwrap());
    }
}
#[test] fn the_boxes_hold_every_change() { changes::<2, f64>(); changes::<2, f32>(); changes::<3, f64>(); changes::<3, f32>() }

fn refused<T: Float>() {
    let d = MapSettings::<T>::default;
    let bad = [
        MapSettings { cell: l(0.0), ..d() }, MapSettings { cell: T::INFINITY, ..d() }, MapSettings { hit: l(0.5), ..d() }, MapSettings { hit: l(1.0), ..d() },
        MapSettings { miss: l(0.5), ..d() }, MapSettings { least: l(0.5), ..d() }, MapSettings { most: l(1.0), ..d() }, MapSettings { free: l(0.6), ..d() },
        MapSettings { occupied: l(0.4), ..d() }, MapSettings { reach: l(-1.0), ..d() }, MapSettings { cell: l::<T>(0.0) / l(0.0), ..d() },
    ];
    for settings in bad { assert!(matches!(OccupancyGrid::new(settings), Err(Error::Setting(_))), "{settings:?}") }
    let mut map = grid::<T>();
    map.add(p2(0.0, 0.0), &wall(1.0), &[]).unwrap();
    let before = map.clone();
    let nowhere = T::INFINITY - T::INFINITY;
    assert_eq!(map.add(p2(0.0, 0.0), &[p2(1.0, 0.0), Point2::new(nowhere, l(0.0))], &[]), Err(Error::Point(1)));
    assert_eq!(map.add(p2(0.0, 0.0), &[p2(1.0, 0.0)], &[Point2::new(l(0.0), T::INFINITY)]), Err(Error::Point(1)));
    assert_eq!(map.add(p2(1e12, 0.0), &[], &[]), Err(Error::Pose));
    let cloud = PointCloud { points: vec![Point3::origin(); 3], intensity: Some(vec![]), ..Default::default() };
    assert!(matches!(map.add_cloud(&cloud, &Transform3::identity()), Err(Error::Cloud(_))));
    let area = map.grid();
    for index in 0..area.len() { let at = area.center(area.cell(index)); assert!(map.chance(&at) == before.chance(&at)) }
    assert!(DistanceField::new(&map, area, l(0.0)).is_err());
}
#[test] fn what_makes_no_sense_leaves_the_map_as_it_was() { refused::<f64>(); refused::<f32>() }

fn field<T: Float>() {
    let made = hall(25, 3);
    let from = at::<T>(made.start.x, made.start.y, 0.3, 0.7);
    let mut map = grid::<T>();
    map.add_scan(&Eye::new(&made.world, flat::<T>()).look(&from), &from).unwrap();
    let area = map.grid_over(&Bounds::new([l(0.0), l(0.0)], [l(20.0), l(14.0)]));
    let field = DistanceField::new(&map.hopeful(), area, l(1.0)).unwrap();
    let mut rng = Rng::new(1);
    let (mut more, mut wrong) = (0, 0);
    for _ in 0..20_000 {
        let p = p2(1.0 + 18.0 * rng.uniform::<f64>(), 1.0 + 12.0 * rng.uniform::<f64>());
        let to = p + Vector2::new(l::<T>(rng.uniform::<f64>() - 0.5), l(rng.uniform::<f64>() - 0.5));
        let (truth, told) = (map.hopeful().clearance(&p).unwrap(), field.clearance(&p).unwrap());
        // Never beyond what the field knows, else the same as the map but in very few places.
        if told > truth + l(1e-4) { more += 1; assert!(told - truth < l(0.25 * 0.05)) }
        if told + l(1e-4) < truth.min(l(1.0 - 0.036)) { wrong += 1 }
        assert_eq!(map.hopeful().is_free(&p), field.is_free(&p));
        assert_eq!(map.hopeful().is_segment_free(&p, &to), field.is_segment_free(&p, &to));
        assert_eq!(map.hopeful().first_hit(&p, &to).map(|p| p.map(|v| (v.to_f64() * 1e3).round())), field.first_hit(&p, &to).map(|p| p.map(|v| (v.to_f64() * 1e3).round())));
        // The slope leads away from what is near.
        if told > l(0.1) && told < l(0.8) {
            let (far, slope) = field.slope(&p).unwrap();
            assert!((far - truth).abs() < l(0.05), "{far} {truth}");
            assert!(slope.norm() < l(1.5));
        }
    }
    assert!(more < 20 && wrong == 0, "{more} {wrong}");
    assert!(field.clearance(&p2(0.0, -1.0)) == Some(l(0.0)) && field.slope(&p2(0.0, -1.0)).is_none() && !field.is_free(&p2(0.0, -1.0)));
}
#[test] fn a_field_answers_like_its_map() { field::<f64>(); field::<f32>() }

fn drawn<T: Float>() {
    let made = hall(10, 4);
    let mut map = grid::<T>();
    let area = map.grid_over(&Bounds::new([l(0.0), l(0.0)], [l(20.0), l(14.0)]));
    let truth = |cell| { let p = area.center(cell); if Occupancy::<3, f64>::is_free(&made.world, &Point3::new(p.x.to_f64(), p.y.to_f64(), 0.3)) { CellState::Free } else { CellState::Occupied } };
    map.draw(&area, truth);
    assert!((0..area.len()).all(|index| map.state(&area.center(area.cell(index))) == truth(area.cell(index))));
    // And it goes on learning.
    let p = p2::<T>(10.0, 7.0);
    for _ in 0..4 { map.add(p, &[p + Vector2::new(l(0.5), l(0.0))], &[]).unwrap(); }
    assert_eq!(map.state(&(p + Vector2::new(l(0.5), l(0.0)))), CellState::Occupied);
}
#[test] fn a_floor_plan_can_be_drawn_in() { drawn::<f64>(); drawn::<f32>() }

fn space<T: Float>() {
    // A table in a room: a flat view between its top and the floor sees a way through.
    let mut world = hall(0, 1).world;
    world.add(Solid { at: Transform3::from_translation(10.0, 7.0, 0.9), ..Solid::block([1.0, 2.0, 0.1], 0.0, 0.0, 0.0) });
    let mut map = VoxelMap::<T>::new(MapSettings::default()).unwrap();
    let mut eye = Eye::new(&world, rings::<T>());
    for i in 0..8 {
        let from = at::<T>(7.0 + 0.2 * f64::from(i), 7.0, 0.5, 0.1 * f64::from(i));
        map.add_cloud(&eye.look(&from), &from).unwrap();
    }
    let p3 = |x: f64, y: f64, z: f64| Point3::new(l::<T>(x), l(y), l(z));
    assert_eq!(map.state(&p3(8.5, 7.0, 0.6)), CellState::Free);
    assert_eq!(map.state(&p3(9.52, 7.0, 0.92)), CellState::Occupied);
    let (under, all) = (map.flatten(l(0.15), l(0.8)), map.flatten(l(0.15), l(1.5)));
    let row = |map: &OccupancyGrid<T>, x: f64| (0..20).filter(|i| map.state(&p2(x, 6.5 + 0.05 * f64::from(*i))) == CellState::Occupied).count();
    assert_eq!(row(&under, 9.52), 0);
    assert!(row(&all, 9.52) > 10, "{}", row(&all, 9.52));
    assert_eq!(under.state(&p2(10.0, 7.02)), CellState::Free);
}
#[test] fn a_flat_view_of_space_can_look_under_a_table() { space::<f64>(); space::<f32>() }

#[cfg(feature = "serde")]
fn saved<T: Float>() {
    let made = hall(10, 4);
    let from = at::<T>(made.start.x, made.start.y, 0.3, 0.7);
    let scan = Eye::new(&made.world, flat::<T>()).look(&from);
    let mut map = grid::<T>();
    map.add_scan(&scan, &from).unwrap();
    let file = toml::to_string(&map).unwrap();
    let mut again: OccupancyGrid<T> = toml::from_str(&file).unwrap();
    assert_eq!(toml::to_string(&again).unwrap(), file);
    map.add_scan(&scan, &from).unwrap();
    again.add_scan(&scan, &from).unwrap();
    assert_eq!(toml::to_string(&map).unwrap(), toml::to_string(&again).unwrap());
    assert!(toml::from_str::<VoxelMap<T>>(&file).is_err());
    assert!(toml::from_str::<OccupancyGrid<T>>(&file.replacen("cells = [0", "cells = [0, 0", 1)).is_err());
}
#[cfg(feature = "serde")]
#[test] fn a_map_can_be_put_away_and_gone_on_with() { saved::<f64>(); saved::<f32>() }

/// The gate of 0.9.0: scans register against each other, and make a map from known poses.
#[test]
fn scans_register_and_make_a_map() {
    use thunderjaw_cloud::{CloudIndex, Icp, Normals, Sampling, scan_to_cloud};
    let made = office(1).unwrap();
    let request = thunderjaw_planning::Request::new([made.start.x, made.start.y], [made.goal.x, made.goal.y], Bounds::new([0.0, 0.0], [30.0, 20.0]));
    let world = thunderjaw_planning::Inflated::new(&made.world, 0.3);
    let plan = thunderjaw_planning::Planner::plan(&thunderjaw_planning::AStar { cell: 0.1, weight: 1.0 }, &request, &world, &thunderjaw_planning::Budget::default()).unwrap();
    let places = along(&plan.points, 0.2);
    let mut eye = Eye::new(&made.world, flat::<f64>());
    let mut map = grid::<f64>();
    let mut last: Option<(Transform3, CloudIndex)> = None;
    let mut worst = 0.0_f64;
    for p in &places {
        let pose = at::<f64>(p.0, p.1, 0.3, p.2);
        let scan = eye.look(&pose);
        map.add_scan(&scan, &pose).unwrap();
        let cloud = scan_to_cloud(&scan, &Sampling::default()).unwrap();
        if let Some((before, target)) = &last {
            let truth = before.inverse() * pose;
            let guess = truth * at(0.05, -0.05, 0.0, 0.03);
            let found = Icp::default().align(&cloud, target, guess).unwrap();
            let off = truth.inverse() * found.fixed_to_moving;
            worst = worst.max(off.translation.norm());
        }
        let mut index = CloudIndex::new(cloud).unwrap();
        Normals { flat: true, ..Default::default() }.add_to(&mut index).unwrap();
        last = Some((pose, index));
    }
    let got = score(&map, &made.world, &places, 12.0, 0.3);
    println!("worst match {worst}, {got:?}");
    assert!(worst < 0.03 && got.found > 0.9 && got.ghosts < 0.001 && got.open > 0.95);
}
