//! Recordings of real robots, in the plain format of tools/bag2bin.py: BAGS=folder.
use std::time::Instant;
use thunderjaw_core::*;
use thunderjaw_slam::*;

fn read(name: &str, gravity: f64) -> Vec<Stamped<Reading>> {
    let bytes = std::fs::read(format!("{}/{name}", std::env::var("BAGS").unwrap())).unwrap();
    let mut rest = &bytes[..];
    let mut all = vec![];
    while !rest.is_empty() {
        let time = Time::from_nanos(i64::from_le_bytes(rest[..8].try_into().unwrap()));
        let count = u32::from_le_bytes(rest[9..13].try_into().unwrap()) as usize;
        let v: Vec<f64> = rest[13..13 + 8 * count].chunks(8).map(|b| f64::from_le_bytes(b.try_into().unwrap())).collect();
        let value = match rest[8] {
            0 => Reading::Scan(LaserScan { start_angle: v[0], angle_step: v[1], min_range: v[2], max_range: v[3], sweep: Duration::from_secs(v[4]), ranges: v[5..].iter().map(|r| if r.is_nan() || *r == 0.0 { f64::NEG_INFINITY } else { *r }).collect() }),
            1 => Reading::Imu(ImuSample { angular_velocity: Vector3::new(v[0], v[1], v[2]), acceleration: Vector3::new(v[3], v[4], v[5]) * gravity }),
            _ => {
                let mut covariance = Matrix::<f64, 6, 6>::zeros();
                for (i, s) in [(0, 0.02 + 0.05 * v[3].abs()), (1, 0.02), (5, 0.02 + 0.05 * v[5].abs())] { covariance[(i, i)] = s * s * 5.0 }
                Reading::Odometry(Odometry { pose: Transform2::new(v[2], v[0], v[1]).to_spatial(0.0), twist: Twist3::planar(v[3], v[4], v[5]), twist_covariance: covariance })
            }
        };
        all.push(Stamped { time, frame: FrameId::named("body"), value });
        rest = &rest[13 + 8 * count..];
    }
    all
}

fn picture(survey: &Survey, name: &str) {
    let map = survey.map();
    let grid = map.grid();
    let mut out = format!("P6\n{} {}\n255\n", grid.size[0], grid.size[1]).into_bytes();
    let mut path = std::collections::HashSet::new();
    for pose in &survey.graph().poses { if let Some(cell) = grid.cell_at(&Point2::from(pose.translation)) { path.insert(cell); } }
    for y in (0..grid.size[1]).rev() { for x in 0..grid.size[0] {
        out.extend(if path.contains(&[x, y]) { [220, 0, 80] } else { match map.state(&grid.center([x, y])) { CellState::Free => [250; 3], CellState::Occupied => [0; 3], CellState::Unknown => [190, 200, 205] } });
    } }
    std::fs::write(format!("/tmp/w/map_{name}.ppm"), out).unwrap();
}

fn go(name: &str, gravity: f64, slam: Slam2d) {
    let readings = read(name, gravity);
    for (way, slam) in [("open", Slam2d { closing: None, ..slam.clone() }), ("closed", slam)] {
        if std::env::var("WAY").is_ok_and(|only| only != way) { continue }
        let mut survey = slam.start().unwrap();
        let (mut n, mut ms, mut slowest, mut closed, mut low, mut least, mut lost) = (0, 0.0, 0.0f64, 0, 0, 1.0f64, 0);
        for reading in &readings {
            let clock = Instant::now();
            let before = survey.pose();
            let news = match slam.hear(&mut survey, reading) { Ok(news) => news, Err(error) => { println!("{name} {way} {n}: {error:?}, {before:?}"); break } };
            if std::env::var("SHOW").is_ok() && matches!(reading.value, Reading::Scan(_)) && n % 25 == 0 { println!("{n} {:?} {:.2?} {:.2} {:.2} {:.2} {:.2}", news.kept, news.overlap, survey.pose().translation.x, survey.pose().translation.y, survey.pose().angle, survey.pose().minus(&before).linear.norm()) }
            let took = clock.elapsed().as_secs_f64() * 1e3;
            if matches!(reading.value, Reading::Scan(_)) { n += 1; ms += took; slowest = slowest.max(took) }
            closed += usize::from(news.closed.is_some()); lost += usize::from(news.lost);
            if std::env::var("BAD").is_ok() && (news.lost || news.overlap.is_some_and(|o| o < 0.7)) { println!("  {way} {n} lost {} overlap {:.2?} kept {:?} closed {:?} moved {:.2?}", news.lost, news.overlap, news.kept, news.closed, survey.pose().minus(&before).to_vector().as_slice()) }
            if let Some(overlap) = news.overlap { least = least.min(overlap); low += usize::from(overlap < 0.6) }
        }
        let graph = survey.graph();
        let long: f64 = graph.poses.windows(2).map(|p| (p[1].translation - p[0].translation).norm()).sum();
        let strain: Vec<f64> = graph.edges.iter().filter(|e| e.doubted).map(|e| graph.strain(e)).collect();
        println!("{name} {way}: {n} scans, {long:.0} m, {} nodes, {closed} closed, {} strained, {ms:.0} ms in all, {:.2} each, slowest {slowest:.0}; overlap least {least:.2}, {low} low, {lost} lost; end {:?}", graph.poses.len(), strain.iter().filter(|s| **s > 40.0).count(), ms / n as f64, survey.pose());
        picture(&survey, &format!("{name}_{way}"));
    }
}

#[test] #[ignore]
fn mir() {
    let lidar = Transform3::new(Rotation::from_euler_angles(0.0, 0.0, 2.0 * 0.3897075f64.atan2(0.9209387)), Vector3::new(0.419636, 0.240427, 0.2));
    go("mir", 9.81, Slam2d { rig: Rig { lidar, ..Default::default() }, ..Default::default() });
}
#[test] #[ignore]
fn revo() { go("revo", 1.0, Slam2d { rig: Rig { height: 0.3, ..Default::default() }, ..Default::default() }); }
fn pack() -> Slam2d { Slam2d { rig: Rig { lidar: Transform3::from_translation(0.1007, 0.0, 0.0558), height: 1.0, ..Default::default() }, ..Default::default() } }
#[test] #[ignore]
fn b0() { go("b0", 1.0, pack()); }
#[test] #[ignore]
fn b2() { go("b2", 1.0, pack()); }
