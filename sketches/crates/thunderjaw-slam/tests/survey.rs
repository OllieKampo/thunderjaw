//! Whole drives through places that the robot does not know.
mod common;
use common::*;
use std::time::Instant;
use thunderjaw_core::*;
use thunderjaw_slam::{Error, *};
use thunderjaw_sim::*;

#[derive(Debug, Default, Clone, Copy)]
pub struct Told { long: f64, wheels: f64, rms: f64, worst: f64, end: f64, turned: f64, nodes: usize, closed: usize, wrong: usize, strain: f64, off: f64, ms: f64, slowest: f64, lost: f64, node_rms: f64, laid: f64 }

pub fn run(d: &Driven, slam: &Slam2d) -> (Told, Survey) {
    let mut survey = slam.start().unwrap();
    let mut told = Told { long: d.long(), lost: 1.0, ..Default::default() };
    let mut first: Option<(Transform3, Transform3)> = None;
    let mut wheels = Transform3::identity();
    let (mut n, mut kept) = (0.0, vec![]);
    for reading in &d.readings {
        if let Reading::Odometry(o) = &reading.value { wheels = o.pose }
        let clock = Instant::now();
        let news = slam.hear(&mut survey, reading).unwrap();
        let took = clock.elapsed().as_secs_f64() * 1e3;
        let (Reading::Scan(_) | Reading::Cloud(_)) = &reading.value else { continue };
        told.ms += took; told.slowest = told.slowest.max(took);
        if news.kept.is_some() { kept.push(reading.time) }
        told.closed += usize::from(news.closed.is_some());
        if let Some(overlap) = news.overlap { told.lost = told.lost.min(overlap) }
        let truth = d.at(reading.time);
        let (first, start) = *first.get_or_insert((truth, wheels));
        let truth = (first.inverse() * truth).to_planar();
        let off = survey.pose().minus(&truth);
        let far = off.linear.norm();
        told.rms += far * far; told.worst = told.worst.max(far); told.end = far; told.turned = off.angular.abs().to_degrees();
        told.wheels += ((start.inverse() * wheels).to_planar().translation - truth.translation).norm_squared();
        n += 1.0;
    }
    (told.rms, told.wheels, told.ms, told.nodes) = ((told.rms / n).sqrt(), (told.wheels / n).sqrt(), told.ms / n, kept.len());
    let at = |k: usize| d.at(kept[k]).to_planar();
    for k in 0..kept.len() { told.node_rms += (at(0).inverse() * at(k)).minus(&survey.graph().poses[k]).linear.norm_squared() }
    told.node_rms = (told.node_rms / kept.len() as f64).sqrt();
    let pairs: Vec<_> = (0..kept.len()).map(|k| (survey.graph().poses[k].translation, at(k).translation)).collect();
    told.laid = laid(&pairs);
    for edge in survey.graph().edges.iter().filter(|e| e.doubted) {
        let off = edge.measured.minus(&(at(edge.from).inverse() * at(edge.to)));
        if (edge.information * off.to_vector()).dot(&off.to_vector()) * (slam.noise / 0.05).powi(2) > 40.0 && off.linear.norm() > 0.25 { told.wrong += 1 } else {
            told.off += off.linear.norm(); told.strain += (edge.information * off.to_vector()).dot(&off.to_vector());
        }
    }
    let right = (told.closed - told.wrong).max(1) as f64;
    (told.off, told.strain) = (told.off / right, told.strain / right);
    (told, survey)
}

/// The error that is left once one way is laid onto the other as well as it goes.
pub fn laid(pairs: &[(Vector2<f64>, Vector2<f64>)]) -> f64 {
    let n = pairs.len() as f64;
    let (a, b) = pairs.iter().fold((Vector2::zeros(), Vector2::zeros()), |(a, b), p| (a + p.0 / n, b + p.1 / n));
    let (mut sin, mut cos) = (0.0f64, 0.0);
    for p in pairs { let (u, v) = (p.0 - a, p.1 - b); cos += u.dot(&v); sin += u.perp(&v) }
    let turn = Transform2::new(sin.atan2(cos), 0.0, 0.0);
    (pairs.iter().map(|p| (turn.direction_to_parent(p.0 - a) - (p.1 - b)).norm_squared()).sum::<f64>() / n).sqrt()
}

pub fn line(name: &str, t: &Told) -> String {
    format!("{name:26} {:.0} m: wheels {:.0} cm, rms {:.1}, nodes {:.1}, laid {:.2}, worst {:.1}, end {:.1} cm {:.2}°; {} nodes, {} closed ({} wrong, off {:.1} cm, strain {:.1}); {:.1} ms, slowest {:.0}, least overlap {:.2}\n", t.long, t.wheels * 100.0, t.rms * 100.0, t.node_rms * 100.0, t.laid * 100.0, t.worst * 100.0, t.end * 100.0, t.turned, t.nodes, t.closed, t.wrong, t.off * 100.0, t.strain, t.ms, t.slowest, t.lost)
}

pub fn slam() -> Slam2d { Slam2d { rig: rig(), ..Default::default() } }

/// The same drives for several settings, each kind of place on its own thread.
pub fn compare(trip: &Trip, seeds: std::ops::Range<u64>, ways: &[(&str, Slam2d)]) {
    std::thread::scope(|threads| {
        let jobs: Vec<_> = (0..3u64).map(|kind| { let seeds = seeds.clone(); threads.spawn(move || {
            let mut text = String::new();
            for seed in seeds {
                let Some((made, size)) = made(kind, seed) else { continue };
                let d = drive(&made, size, seed, trip);
                for (name, slam) in ways { text += &line(&format!("{kind}/{seed} {name}"), &run(&d, slam).0) }
            }
            text
        }) }).collect();
        for job in jobs { print!("{}", job.join().unwrap()) }
    });
}

fn no_loops() -> Slam2d { Slam2d { closing: None, ..slam() } }

/// One drive in each kind of place, side by side.
fn each(trip: &Trip, seeds: [u64; 3], keep: [bool; 2], check: impl Fn(u64, &Driven) + Sync) {
    std::thread::scope(|threads| for kind in 0..3 { let check = &check; threads.spawn(move || {
        let (made, size) = made(kind, seeds[kind as usize]).unwrap();
        let mut d = drive(&made, size, seeds[kind as usize], trip);
        d.readings.retain(|reading| match reading.value { Reading::Odometry(_) => keep[0], Reading::Imu(_) => keep[1], _ => true });
        check(kind, &d);
    }); });
}

/// What 0.10.0 asks for: less error than the wheels alone.
#[test]
fn it_maps_an_unknown_place() {
    each(&Trip::default(), [0; 3], [true; 2], |kind, d| {
        let (told, survey) = run(d, &slam());
        assert!(told.closed > 5 && told.wrong == 0, "{kind} {told:.3?}");
        assert!(told.rms < 0.12 && told.rms < told.wheels / 5.0 && told.end < 0.1, "{kind} {told:.3?}");
        assert!(told.slowest < 1000.0);
        // The map has walls where the world does, and is free where it is.
        let origin = d.at(survey_start(d)).to_planar();
        let (mut right, mut all) = (0, 0);
        for pose in d.truth.iter().step_by(200) {
            let here = pose.1.to_planar();
            for k in 0..8 {
                let from = here.translation;
                let along = Vector2::new((k as f64 * 0.785).cos(), (k as f64 * 0.785).sin());
                let spatial = |p: Vector2<f64>| Point3::new(p.x, p.y, 0.45);
                let Some(hit) = d.world.first_hit(&spatial(from), &spatial(from + along * 6.0)) else { continue };
                let (from, to) = (origin.to_child(from.into()), origin.to_child((hit.xy().coords + along * 0.3).into()));
                all += 1;
                right += usize::from(survey.map().hopeful().first_hit(&from, &to).is_some_and(|seen| (seen - origin.to_child(hit.xy())).norm() < 0.2));
            }
        }
        assert!(all > 100 && right * 100 > all * 90, "{kind}: {right} of {all} walls");
    });
}

fn survey_start(d: &Driven) -> Time { d.readings.iter().find(|reading| matches!(reading.value, Reading::Scan(_))).unwrap().time }

/// A lidar that sees 5 m, with half the beams and three times the noise.
#[test]
fn closed_loops_mend_what_a_poor_lidar_does() {
    each(&hard(), [0; 3], [true; 2], |kind, d| {
        let (open, closed) = (run(d, &no_loops()).0, run(d, &slam()).0);
        assert!(closed.wrong == 0 && closed.end < 0.1 && closed.end < open.end, "{kind} {open:.3?} {closed:.3?}");
        assert!(closed.laid < open.laid * 1.1 && closed.laid < 0.25, "{kind} {open:.3?} {closed:.3?}");
    });
}

#[test]
fn it_does_without_wheels_or_an_imu() {
    let trip = Trip { goals: 4, ..Trip::default() };
    for keep in [[false, true], [true, false], [false, false]] {
        each(&trip, [0; 3], keep, |kind, d| { let told = run(d, &slam()).0; assert!(told.laid < 0.12 && told.end < 0.15, "{kind} {keep:?} {told:.3?}") });
    }
}

#[test]
fn a_crowd_does_not_drag_it_along() {
    each(&Trip { goals: 4, people: 12, ..Trip::default() }, [1; 3], [true; 2], |kind, d| {
        let told = run(d, &slam()).0;
        assert!(told.laid < 0.1 && told.end < 0.15, "{kind} {told:.3?}");
    });
}

/// The robot moves half a metre and turns while its lidar turns once.
#[test]
fn it_unbends_the_scans_of_a_slow_lidar() {
    let mut trip = Trip { goals: 4, top: 2.0, ..Trip::default() };
    trip.lidar.sweep = Duration::from_millis(100);
    each(&trip, [0; 3], [true; 2], |kind, d| { let told = run(d, &slam()).0; assert!(told.laid < 0.06, "{kind} {told:.3?}") });
}

/// Aisles that look the same are 3 m apart, and the search looks 5 m around.
#[test]
fn aisles_that_look_alike_close_no_false_loops() {
    std::thread::scope(|threads| for seed in 0..3 { threads.spawn(move || {
        let (made, size) = made(1, seed).unwrap();
        let d = drive(&made, size, seed, &hard());
        let mut slam = slam();
        slam.closing.as_mut().unwrap().drift = 0.1;
        let told = run(&d, &slam).0;
        assert!(told.closed > 5 && told.wrong == 0 && told.end < 0.1, "{told:.3?}");
    }); });
}

#[test]
fn f32_does_as_well() {
    each(&Trip { goals: 4, ..Trip::default() }, [0; 3], [true; 2], |kind, d| {
        let slam = Slam2d::<f32> { rig: Rig { lidar: rig().lidar.cast(), ..Rig::default() }, ..Slam2d::default() };
        let mut survey = slam.start().unwrap();
        for reading in &d.readings { slam.hear(&mut survey, &narrow(reading)).unwrap(); }
        let last = d.readings[d.readings.len() - 1].time;
        let truth = d.at(survey_start(d)).to_planar().inverse() * d.at(last).to_planar();
        let off = survey.pose().cast::<f64>().minus(&truth);
        assert!(off.linear.norm() < 0.15 && off.angular.abs() < 0.02, "{kind} {off:?}");
    });
}

fn narrow(reading: &Stamped<Reading>) -> Stamped<Reading<f32>> {
    let v = |v: Vector3<f64>| v.map(|v| v as f32);
    let value = match &reading.value {
        Reading::Scan(s) => Reading::Scan(LaserScan { start_angle: s.start_angle as f32, angle_step: s.angle_step as f32, min_range: s.min_range as f32, max_range: s.max_range as f32, ranges: s.ranges.iter().map(|r| *r as f32).collect(), sweep: s.sweep }),
        Reading::Odometry(o) => Reading::Odometry(Odometry { pose: o.pose.cast(), twist: Twist3 { linear: v(o.twist.linear), angular: v(o.twist.angular) }, twist_covariance: o.twist_covariance.map(|v| v as f32) }),
        Reading::Imu(i) => Reading::Imu(ImuSample { angular_velocity: v(i.angular_velocity), acceleration: v(i.acceleration) }),
        _ => unreachable!(),
    };
    Stamped { time: reading.time, frame: reading.frame, value }
}

/// A lidar with sixteen rings, made into a flat scan.
#[test]
fn a_cloud_does_as_well() {
    let (made, size) = made(2, 0).unwrap();
    let trip = Trip { goals: 3, rings: true, ..Trip::default() };
    let told = run(&drive(&made, size, 0, &trip), &slam()).0;
    assert!(told.laid < 0.08 && told.nodes > 50, "{told:.3?}");
}

/// Whichever way the body leans, a wall is where it is, and the floor is no wall.
#[test]
fn it_levels_a_scan() {
    let (made, _) = made(0, 0).unwrap();
    let mut s = Simulation::<f64>::new(made.world.clone(), Duration::from_millis(10), 1);
    let lean = Rotation::from_euler_angles(0.08, -0.1, 0.0);
    let body = Transform3::new(lean, Vector3::new(made.start.x, made.start.y, 0.4));
    let robot = s.add_robot("rover", Kinematic::new(Omni::default(), Transform3::identity())).unwrap();
    let eye = Transform3::from_translation(0.1, 0.0, 0.1);
    let id = s.mount(robot, "eye", body * eye, 100.0, Lidar2::default()).unwrap();
    let report = s.step().unwrap();
    let scan = report.readings_of(id).next().unwrap().value.clone();
    let level = Transform3::new(lean, Vector3::new(0.0, 0.0, 0.4)) * eye;
    let flat = Level::default().flatten(&scan, &level, &Twist3::zero()).unwrap();
    assert!(flat.walls.points.len() > 100 && flat.walls.points.len() < 358, "{}", flat.walls.points.len());
    for point in &flat.walls.points {
        assert_eq!(point.z, 0.0);
        // Straight above or below it there is a wall.
        let near = (1..8).map(|k| Occupancy::<3>::clearance(&made.world, &Point3::new(made.start.x + point.x, made.start.y + point.y, 0.15 * f64::from(k))).unwrap()).fold(9.0, f64::min);
        assert!(near < 0.06, "{point} {near}");
    }
}

#[test]
fn settings_that_make_no_sense_are_refused() {
    for slam in [Slam2d { window: 0, ..slam() }, Slam2d { every: 0.0, ..slam() }, Slam2d { noise: 0.0, ..slam() }] { assert!(matches!(slam.start(), Err(Error::Setting(_)))) }
}

/// How far edges are off, for each kind, and how much that is in their own deviations.
#[test]
#[ignore]
fn edges() {
    std::thread::scope(|threads| for kind in 0..3u64 { threads.spawn(move || {
        let (made, size) = made(kind, 1).unwrap();
        let mut trip = Trip::default();
        if let Ok(noise) = std::env::var("BEAM") { trip.lidar.beam.noise = noise.parse().unwrap() }
        if let Ok(beams) = std::env::var("BEAMS") { trip.lidar.beams = beams.parse().unwrap() }
        let d = drive(&made, size, 1, &trip);
        let mut slam = slam();
        if let Ok(count) = std::env::var("NEIGHBOURS") { slam.rig.level.normals.neighbours = count.parse().unwrap() }
        if let Ok(reach) = std::env::var("REACH") { slam.rig.level.normals.reach = reach.parse().unwrap() }
        if let Ok(sure) = std::env::var("SURE") { slam.rig.level.normals.sure = sure.parse().unwrap() }
        if let Ok(close) = std::env::var("CLOSE") { slam.icp.close = close.parse().unwrap() }
        let mut survey = slam.start().unwrap();
        let mut kept = vec![];
        for reading in &d.readings { if slam.hear(&mut survey, reading).unwrap().kept.is_some() { kept.push(d.at(reading.time).to_planar()) } }
        for doubted in [false, true] {
            let mut all: Vec<_> = survey.graph().edges.iter().filter(|e| e.doubted == doubted).map(|e| {
                let off = e.measured.minus(&(kept[e.from].inverse() * kept[e.to]));
                (off.linear.norm() * 1e3, off.angular.abs().to_degrees(), (e.information * off.to_vector()).dot(&off.to_vector()), (e.information.try_inverse().unwrap().trace()).sqrt() * 1e3, e.to - e.from)
            }).collect();
            let mean = |f: fn(&(f64, f64, f64, f64, usize)) -> f64| all.iter().map(f).sum::<f64>() / all.len() as f64;
            println!("{kind} loops {doubted}: {} edges, off {:.1} mm, {:.3} degrees, strain {:.1}, say {:.1} mm", all.len(), mean(|e| e.0), mean(|e| e.1), mean(|e| e.2), mean(|e| e.3));
            all.sort_by(|a, b| b.0.total_cmp(&a.0));
            println!("   worst {:.1?}\n   middle {:.1?}", &all[..3], &all[all.len() / 2]);
        }
    }); });
}

fn sum(name: &str, all: &[Told]) -> String {
    let mean = |f: fn(&Told) -> f64| all.iter().map(f).sum::<f64>() / all.len() as f64;
    let max = |f: fn(&Told) -> f64| all.iter().map(f).fold(0.0, f64::max);
    format!("{name:22} {:.0} m, wheels {:.0}, rms {:.2}, laid {:.2} (most {:.2}), end {:.1}; closed {:.0} wrong {:.2}, strain {:.1}, {:.1} ms, slowest {:.0}", mean(|t| t.long), mean(|t| t.wheels) * 100.0, mean(|t| t.rms) * 100.0, mean(|t| t.laid) * 100.0, max(|t| t.laid) * 100.0, mean(|t| t.end) * 100.0, mean(|t| t.closed as f64), mean(|t| t.wrong as f64), mean(|t| t.strain), mean(|t| t.ms), max(|t| t.slowest))
}

/// The mean over many drives, for several settings.
pub fn means(trip: &Trip, seeds: std::ops::Range<u64>, ways: &[(&str, Slam2d)]) { means_of(trip, seeds, ways, [true; 2]) }

/// `keep` is whether the robot has wheels and an IMU to go by.
pub fn means_of(trip: &Trip, seeds: std::ops::Range<u64>, ways: &[(&str, Slam2d)], keep: [bool; 2]) {
    let all: Vec<Vec<Told>> = std::thread::scope(|threads| {
        let jobs: Vec<_> = (0..4u64).map(|worker| { let seeds = seeds.clone(); threads.spawn(move || {
            let mut rows = vec![];
            for job in seeds.start * 3..seeds.end * 3 {
                if job % 4 != worker { continue }
                let (kind, seed) = (job % 3, job / 3);
                let Some((made, size)) = made(kind, seed) else { continue };
                let mut d = drive(&made, size, seed, trip);
                d.readings.retain(|reading| match reading.value { Reading::Odometry(_) => keep[0], Reading::Imu(_) => keep[1], _ => true });
                let row = ways.iter().map(|(_, slam)| run(&d, slam).0).collect::<Vec<_>>();
                if row.iter().any(|t| t.laid > 0.2) { println!("  {kind}/{seed}: {:.1?} cm", row.iter().map(|t| t.laid * 100.0).collect::<Vec<_>>()) }
                rows.push(row);
            }
            rows
        }) }).collect();
        jobs.into_iter().flat_map(|job| job.join().unwrap()).collect()
    });
    println!("{} drives", all.len());
    for (k, (name, _)) in ways.iter().enumerate() { println!("{}", sum(name, &all.iter().map(|row| row[k]).collect::<Vec<_>>())) }
}

fn hard() -> Trip {
    let mut trip = Trip::default();
    trip.lidar.beam = Beam { max_range: 5.0, noise: 0.03, ..trip.lidar.beam };
    trip.lidar.beams = 180;
    trip
}

#[test]
#[ignore]
fn weights() {
    let with = |noise: f64, doubt: f64, every: f64| { let mut slam = slam(); slam.noise = noise; slam.solve.doubt = doubt; slam.closing.as_mut().unwrap().every = every; slam };
    let ways = [
        ("no loops", Slam2d { closing: None, ..slam() }), ("0.02", with(0.02, 3.0, 1.0)), ("0.05", with(0.05, 3.0, 1.0)), ("0.1", with(0.1, 3.0, 1.0)),
        ("0.05, every scan", with(0.05, 3.0, 0.1)), ("0.05, 3 m", with(0.05, 3.0, 3.0)), ("0.05 trusting", with(0.05, 1e3, 1.0)),
    ];
    means(&if std::env::var("HARD").is_ok() { hard() } else { Trip::default() }, 0..2, &ways);
}

/// Every closed loop that is off, with what there was to know it by.
#[test]
#[ignore]
fn wrong() {
    let reach: f64 = std::env::var("REACH").map_or(5.0, |v| v.parse().unwrap());
    let trip = if std::env::var("HARD").is_ok() { hard() } else { Trip::default() };
    let seeds: u64 = std::env::var("SEED").map_or(0, |v| v.parse().unwrap());
    std::thread::scope(|threads| for job in 0..4u64 { let trip = &trip; threads.spawn(move || for all in (seeds * 3..seeds * 3 + 18).filter(|all| all % 4 == job) {
        let (kind, seed) = (all % 3, all / 3);
        let Some((made, size)) = made(kind, seed) else { continue };
        let d = drive(&made, size, seed, trip);
        let mut slam = slam();
        let closing = slam.closing.as_mut().unwrap();
        closing.search.reach = reach;
        if let Ok(drift) = std::env::var("DRIFT") { closing.drift = drift.parse().unwrap() }
        if let Ok(near) = std::env::var("NEAR") { closing.near = near.parse().unwrap() }
        if let Ok(rival) = std::env::var("RIVAL") { closing.rival = rival.parse().unwrap() }
        let mut survey = slam.start().unwrap();
        let mut kept = vec![];
        for reading in &d.readings { if slam.hear(&mut survey, reading).unwrap().kept.is_some() { kept.push(d.at(reading.time).to_planar()) } }
        let mut text = String::new();
        let (mut n, mut most) = (0, 0.0f64);
        for e in survey.graph().edges.iter().filter(|e| e.doubted) {
            n += 1;
            let off = e.measured.minus(&(kept[e.from].inverse() * kept[e.to]));
            if (e.information * off.to_vector()).dot(&off.to_vector()) < 40.0 { most = most.max(off.linear.norm()); continue }
            text += &format!("   {}-{} off {:.2} {:.2} m {:.2}°, dirs {:.1?}\n", e.from, e.to, off.linear.x, off.linear.y, off.angular.to_degrees(), e.information.symmetric_eigenvalues().map(|v| 1e3 / v.sqrt()).as_slice());
        }
        println!("{kind}/{seed} {n} closed, {} wrong, others at most {:.0} mm off\n{}", text.lines().count(), most * 1e3, if std::env::var("SHOW").is_ok() { &text } else { "" });
    }); });
}

/// What the pipeline makes of a robot that lacks a sensor, or has a crowd around it.
#[test]
#[ignore]
fn lacking() {
    let all = || Trip { goals: 4, ..Trip::default() };
    for (name, trip, keep) in [("everything", all(), [true; 2]), ("poor lidar", Trip { goals: 4, ..hard() }, [true; 2]), ("no wheels", all(), [false, true]), ("no IMU", all(), [true, false]), ("lidar alone", all(), [false, false]), ("12 people", Trip { people: 12, ..all() }, [true, true]), ("fast, sweep 100 ms", { let mut t = all(); t.top = 2.0; t.lidar.sweep = Duration::from_millis(100); t }, [true, true])] {
        println!("{name}");
        means_of(&trip, 0..2, &[("no loops", Slam2d { closing: None, ..slam() }), ("loops", slam())], keep);
    }
}

#[test]
#[ignore]
fn noises() {
    let with = |noise: f64| Slam2d { noise, ..slam() };
    for people in [0, 12] {
        println!("{people} people");
        means(&Trip { goals: 4, people, ..Trip::default() }, 0..3, &[("0.01", with(0.01)), ("0.02", with(0.02)), ("0.03", with(0.03)), ("0.05", with(0.05)), ("0.02, no loops", Slam2d { closing: None, ..with(0.02) }), ("0.03, no loops", Slam2d { closing: None, ..with(0.03) }), ("0.05, no loops", Slam2d { closing: None, ..with(0.05) })]);
    }
}

/// An IMU on a level floor: a tilt that is wrong by half a degree moves what a lidar sees by 4 mm,
/// if it sits 0.45 m high.
#[test]
#[ignore]
fn lever() {
    let mut low = slam();
    (low.rig.height, low.rig.lidar.translation.z) = (low.rig.lidar.translation.z, 0.0);
    let trip = Trip { goals: 4, ..Trip::default() };
    means_of(&trip, 0..2, &[("as it is", slam()), ("no lever", low.clone())], [true, true]);
    means_of(&trip, 0..2, &[("no IMU", slam())], [true, false]);
}
