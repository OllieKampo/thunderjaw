use std::collections::{BTreeMap, BTreeSet};
use thunderjaw_core::*;
use thunderjaw_filters::*;
use thunderjaw_sim::{Detector, Kinematic, Omni, Simulation, TargetMotion, View, World};
use thunderjaw_tracking::{Error, *};

fn ms(ms: i64) -> Duration { Duration::from_millis(ms) }
fn at(ms: i64) -> Time { Time::from_nanos(ms * 1_000_000) }
fn seen<T: Float>(x: f64, y: f64, z: f64) -> Detection<T> {
    Detection { position: Point3::new(T::lit(x), T::lit(y), T::lit(z)), covariance: Matrix::identity() * T::lit(0.01) }
}
fn walker() -> Tracker<ConstantVelocity<2>> { Tracker::new(ConstantVelocity::<2> { wander: 0.3 }) }

/// Two that pass each other, with every number and each status along the way.
#[test]
fn a_life() {
    let (tracker, mut tracks) = (walker(), Tracks::new());
    let mut ids = vec![];
    let mut confirmed = None;
    for i in 0..30 {
        let x = i as f64 * 0.1;
        let found = tracker.step(&mut tracks, at(i * 100), &[seen(x, 0.0, 0.0), seen(3.0 - x, 1.0, 0.0)]).unwrap();
        ids.push(found);
        if confirmed.is_none() && tracks.objects().count() == 2 { confirmed = Some(i); }
    }
    assert!(ids.iter().all(|pair| *pair == [TrackId(1), TrackId(2)]), "{ids:?}");
    println!("confirmed at look {}", confirmed.unwrap() + 1);
    assert_eq!(confirmed, Some(2));
    let object = tracks.objects().next().unwrap();
    assert!((object.velocity.x - 1.0).abs() < 0.05 && object.velocity.z == 0.0 && object.covariance[(5, 5)] == 0.0);
    // Out of sight. They glide on, are lost after more than a second, and gone the step after.
    let mut last = vec![];
    for i in 30..43 {
        tracker.step(&mut tracks, at(i * 100), &[]).unwrap();
        last.push((tracks.objects().count(), tracks.iter().filter(|t| t.status == TrackStatus::Lost).count()));
    }
    println!("{last:?}");
    assert_eq!(last, [vec![(2, 0); 10], vec![(0, 2), (0, 0), (0, 0)]].concat());
    // A new thing gets a new number.
    assert_eq!(tracker.step(&mut tracks, at(4300), &[seen(4.3, 0.0, 0.0)]).unwrap(), [TrackId(3)]);
    assert_eq!(tracks.time(), Some(at(4300)));
}

/// An error leaves the tracks exactly as they were.
#[test]
fn errors_change_nothing() {
    let (tracker, mut tracks) = (walker(), Tracks::new());
    for i in 0..5 { tracker.step(&mut tracks, at(i * 100), &[seen(0.0, 0.0, 0.0)]).unwrap(); }
    let before = format!("{tracks:?}");
    assert!(matches!(tracker.step(&mut tracks, at(300), &[]), Err(Error::Backwards)));
    for bad in [seen(f64::NAN, 0.0, 0.0), seen(f64::INFINITY, 0.0, 0.0), Detection { covariance: Matrix::identity() * f64::NAN, ..seen(0.0, 0.0, 0.0) }, Detection { covariance: -Matrix::<f64, 3, 3>::identity(), ..seen(0.0, 0.0, 0.0) }] {
        let told = tracker.step(&mut tracks, at(500), &[seen(0.0, 0.0, 0.0), bad]);
        assert!(matches!(told, Err(Error::Detection(1))), "{told:?} for {bad:?}");
    }
    // The same when nobody is being followed yet.
    assert!(tracker.step(&mut Tracks::new(), at(0), &[seen(f64::NAN, 0.0, 0.0)]).is_err());
    let wrong = [Tracker { gate: 1.0, ..tracker }, Tracker { detects: 1.0, ..tracker }, Tracker { clutter: 0.0, ..tracker }, Tracker { speed: -1.0, ..tracker }, Tracker { confirm: 1.0, ..tracker }, Tracker { drop: 0.0, ..tracker }];
    for tracker in wrong { println!("{}", tracker.step(&mut tracks, at(500), &[]).unwrap_err()); }
    assert_eq!(before, format!("{tracks:?}"));
    // Two looks at the same time are fine, from two sensors for one.
    tracker.step(&mut tracks, at(400), &[seen(0.0, 0.0, 0.0)]).unwrap();
}

/// Four in the simulator, followed for 20 s, with each filter.
fn watch<const D: usize>(seed: u64, height: f64) -> (Detector, Vec<(Time, Vec<Detection>, Vec<(u32, Point3<f64>)>)>) {
    let radar = Detector { view: View { range: 20.0, width: std::f64::consts::TAU }, detects: 0.9, false_alarms: 5.0, noise: 0.1 };
    let mut s = Simulation::<f64>::new(World::new(), ms(20), seed);
    let post = s.add_robot("post", Kinematic::new(Omni::default(), Transform3::identity())).unwrap();
    for i in 0..4 {
        let (x, y) = (i as f64 * 3.0 - 6.0, i as f64 * 2.0 - 3.0);
        s.add_target(Point3::new(x, y, i as f64 * height), Vector3::new(0.8 - 0.4 * i as f64, 0.5, 0.0), TargetMotion::Wander { turn: 0.0, push: 0.3 });
    }
    let eye = s.mount(post, "radar", Transform3::identity(), 10.0, radar.clone()).unwrap();
    let mut all = vec![];
    for _ in 0..1000 {
        let found = s.step().unwrap().readings_of(eye).next().map(|r| (r.time, r.value.clone()));
        if let Some((time, detections)) = found {
            all.push((time, detections, s.targets().iter().enumerate().map(|(i, t)| (i as u32, t.position)).filter(|(_, p)| p.coords.norm() < 20.0).collect()));
        }
    }
    (radar, all)
}
fn follow<const N: usize, const D: usize, P: TargetModel<N, D> + Copy, F: Filter<N> + Copy>(name: &str, tracker: Tracker<P, F>, height: f64) -> Score {
    let mut sum = Score::new(1.0);
    let start = std::time::Instant::now();
    let mut steps = 0;
    for seed in 0..10 {
        let (radar, all) = watch::<D>(seed, height);
        let clutter = if D == 2 { radar.clutter() } else { 5.0 / (4.0 / 3.0 * std::f64::consts::PI * 8000.0) };
        let mut one = Score::new(1.0);
        let mut tracks = Tracks::new();
        for (i, (time, detections, truth)) in all.iter().enumerate() {
            let ids = Tracker { clutter, ..tracker }.step(&mut tracks, *time, detections).unwrap();
            assert_eq!(ids.iter().collect::<BTreeSet<_>>().len(), detections.len(), "no two detections share a track");
            steps += 1;
            let truth: Vec<_> = truth.iter().map(|(i, p)| (*i, if D == 2 { Point3::new(p.x, p.y, 0.0) } else { *p })).collect();
            if i >= 10 { one.add(&truth, tracks.objects()); }
        }
        sum.merge(&one);
    }
    println!("{name:<40} swaps {} | found {} missed {} ghosts {} | {:.3} m | {:.0} us a step with the simulator", sum.swaps, sum.found, sum.missed, sum.ghosts, sum.error(), start.elapsed().as_secs_f64() / steps as f64 * 1e6);
    sum
}

#[test]
fn any_filter_will_do() {
    let line = ConstantVelocity::<2> { wander: 0.3 };
    let base = Tracker::new(line);
    for score in [
        follow::<4, 2, _, _>("KalmanFilter", base.with_filter(KalmanFilter), 0.0),
        follow::<4, 2, _, _>("Ekf", base, 0.0),
        follow::<4, 2, _, _>("Ukf", base.with_filter(Ukf::default()), 0.0),
        follow::<5, 2, _, _>("Ekf, coordinated turn", Tracker::new(CoordinatedTurn { wander: 0.3, turn_wander: 0.1 }), 0.0),
        follow::<6, 2, _, _>("Ekf, constant acceleration", Tracker::new(ConstantAcceleration::<2> { wander: 0.5 }), 0.0),
        follow::<6, 3, _, _>("Ekf, in space", Tracker::new(ConstantVelocity::<3> { wander: 0.3 }), 1.0),
        follow::<9, 3, _, _>("Ekf, constant acceleration in space", Tracker::new(ConstantAcceleration::<3> { wander: 0.5 }), 1.0),
        follow::<4, 2, _, _>("ParticleFilter, 300", base.with_filter(ParticleFilter { count: 300, ..Default::default() }), 0.0),
    ] {
        assert!(score.swaps <= 5 && score.missed * 100 < score.found && score.ghosts * 20 < score.found && score.error() < 0.16);
    }
}

/// The detector rides on a rover that drives a circle. The tracks live in the odometry frame.
#[test]
fn from_a_moving_robot() {
    let run = |bring: bool| {
        let radar = Detector { view: View { range: 20.0, width: std::f64::consts::TAU }, detects: 0.9, false_alarms: 2.0, noise: 0.1 };
        let mut s = Simulation::<f64>::new(World::new(), ms(20), 5);
        let rover = s.add_robot("rover", Kinematic::new(Omni::default(), Transform3::identity())).unwrap();
        s.send(rover, Action::Velocity(VelocityCommand { forward: 0.8, turn: 0.6, ..Default::default() })).unwrap();
        for i in 0..3 { s.add_target(Point3::new(4.0 * i as f64 - 4.0, 5.0, 0.0), Vector3::zeros(), TargetMotion::Wander { turn: 0.0, push: 0.0 }); }
        let mount = Transform3::from_translation(0.3, 0.0, 0.5);
        let eye = s.mount(rover, "radar", mount, 10.0, radar.clone()).unwrap();
        let tracker = Tracker { clutter: radar.clutter(), ..walker() };
        let (mut tracks, mut speed, mut ids) = (Tracks::new(), 0.0_f64, BTreeSet::new());
        for step in 0..1500 {
            let found = s.step().unwrap().readings_of(eye).next().map(|r| (r.time, r.value.clone()));
            let Some((time, detections)) = found else { continue };
            let world_to_radar = s.robot(rover).unwrap().state().pose * mount;
            let there: Vec<_> = detections.iter().map(|d| if bring { d.to_parent(&world_to_radar) } else { *d }).collect();
            tracker.step(&mut tracks, time, &there).unwrap();
            if step > 500 { for object in tracks.objects() { speed = speed.max(object.velocity.norm()); ids.insert(object.id); } }
        }
        (speed, ids.len())
    };
    let ((still, few), (turning, many)) = (run(true), run(false));
    println!("things that stand still: in the world {still:.2} m/s and {few} numbers, left in the radar's frame {turning:.2} m/s and {many} numbers");
    assert!(still < 0.6 && few == 3 && turning > 2.0);
}

/// f32 gives the same answer as f64, as far as it can.
#[test]
fn both_types_agree() {
    fn run<T: Float>() -> (Vec<Vec<TrackId>>, Vec<[f64; 4]>) {
        let tracker = Tracker::<_, Ekf, Hungarian, T> { clutter: T::lit(4e-3), ..Tracker::new(ConstantVelocity::<2, T> { wander: T::lit(0.3) }) };
        let mut tracks = Tracks::new();
        let mut ids = vec![];
        for (time, detections, _) in watch::<2>(3, 0.0).1 {
            let detections: Vec<_> = detections.iter().map(|d| Detection { position: d.position.map(T::lit), covariance: d.covariance.map(T::lit) }).collect();
            ids.push(tracker.step(&mut tracks, time, &detections).unwrap());
        }
        (ids, tracks.objects().map(|o| [o.position.x, o.position.y, o.velocity.x, o.velocity.y].map(|v| v.to_f64())).collect())
    }
    let (a, b) = (run::<f64>(), run::<f32>());
    let far = a.1.iter().flatten().zip(b.1.iter().flatten()).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
    println!("{} tracks apart by {far:.1e} at most", a.1.len());
    assert!(a.0 == b.0, "the numbers differ");
    assert!(a.1.len() == b.1.len() && far < 1e-4);
}

/// A number is given out once and stays with one thing.
#[test]
fn numbers_are_never_reused() {
    let (tracker, mut tracks) = (walker(), Tracks::new());
    let (mut rng, mut alive) = (Rng::new(1), BTreeMap::<TrackId, i64>::new());
    for i in 0..2000 {
        let noise: Vec<_> = (0..rng.below(8)).map(|_| seen(rng.uniform::<f64>() * 40.0, rng.uniform::<f64>() * 40.0, 0.0)).collect();
        for id in tracker.step(&mut tracks, at(i * 100), &noise).unwrap() {
            if let Some(last) = alive.insert(id, i) { assert!(i - last < 12, "{id:?} came back"); }
        }
    }
    println!("{} numbers given out", alive.len());
}
