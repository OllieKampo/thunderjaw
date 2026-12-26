//! Experiments behind the choices, run by hand:
//! cargo test --release -p thunderjaw-tracking --test experiments -- --ignored --nocapture
use thunderjaw_core::*;
use thunderjaw_filters::*;
use thunderjaw_sim::{Detector, Kinematic, Omni, Simulation, TargetMotion, View, World};
use thunderjaw_tracking::*;

static FIRST: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
pub struct Scene { pub detector: Detector, pub targets: fn(&mut Rng) -> Vec<(Point3<f64>, Vector3<f64>, TargetMotion)>, pub seconds: i64 }

/// What the detector saw, ten times a second, and where the targets were.
pub fn watch(scene: &Scene, seed: u64) -> Vec<(Time, Vec<Detection>, Vec<(u32, Point3<f64>)>)> {
    let mut s = Simulation::<f64>::new(World::new(), Duration::from_millis(20), seed);
    let r = s.add_robot("post", Kinematic::new(Omni::default(), Transform3::identity())).unwrap();
    for (position, velocity, motion) in (scene.targets)(&mut Rng::new(seed + 1000)) { s.add_target(position, velocity, motion); }
    let radar = s.mount(r, "radar", Transform3::identity(), 10.0, scene.detector.clone()).unwrap();
    let mut seen = vec![];
    for _ in 0..scene.seconds * 50 {
        let found = s.step().unwrap().readings_of(radar).next().map(|r| (r.time, r.value.clone()));
        if let Some((time, detections)) = found {
            let inside = |p: &Point3<f64>| p.coords.norm() < scene.detector.view.range;
            let truth = s.targets().iter().enumerate().filter(|(_, t)| inside(&t.position)).map(|(i, t)| (i as u32, t.position)).collect();
            seen.push((time, detections, truth));
        }
    }
    seen
}

pub fn follow<const N: usize, P: TargetModel<N, 2>, F: Filter<N>, A: Assignment>(tracker: &Tracker<P, F, A>, seen: &[(Time, Vec<Detection>, Vec<(u32, Point3<f64>)>)], score: &mut Score) {
    let mut tracks = Tracks::new();
    let mut one = Score::new(1.0);
    let mut first = std::collections::BTreeMap::new();
    for (i, (time, detections, truth)) in seen.iter().enumerate() {
        tracker.step(&mut tracks, *time, detections).unwrap();
        for (t, p) in truth { if tracks.objects().any(|o| (o.position - p).norm() < 1.0) { first.entry(*t).or_insert(i); } }
        if i >= 10 { one.add(truth, tracks.objects()); }
    }
    score.merge(&one);
    FIRST.fetch_add(first.values().sum::<usize>() as u64 * 1000 / first.len() as u64, std::sync::atomic::Ordering::Relaxed);
}

pub fn detector(detects: f64, false_alarms: f64) -> Detector { Detector { view: View { range: 20.0, width: std::f64::consts::TAU }, detects, false_alarms, noise: 0.1 } }
fn wander(push: f64) -> TargetMotion { TargetMotion::Wander { turn: 0.0, push } }

/// Six walkers whose straight ways all cross near the middle, about ten seconds in.
pub fn crossing(rng: &mut Rng) -> Vec<(Point3<f64>, Vector3<f64>, TargetMotion)> {
    (0..6).map(|i| {
        let way = i as f64 * 0.35 + rng.gaussian(0.0, 0.05);
        let v = Vector3::new(way.cos(), way.sin(), 0.0) * (1.3 + rng.gaussian(0.0, 0.1));
        let middle = Point3::new(rng.gaussian(0.0, 0.4), rng.gaussian(0.0, 0.4), 0.0);
        (middle - v * 10.0, v, wander(0.1))
    }).collect()
}
/// Two side by side, 0.6 m apart, for the whole time.
pub fn pairs(rng: &mut Rng) -> Vec<(Point3<f64>, Vector3<f64>, TargetMotion)> {
    (0..3).flat_map(|i| {
        let start = Point3::new(-12.0, 6.0 * i as f64 - 6.0 + rng.gaussian(0.0, 0.1), 0.0);
        let v = Vector3::new(1.2, 0.0, 0.0);
        [(start, v, wander(0.03)), (start + Vector3::new(0.0, 0.6, 0.0), v, wander(0.03))]
    }).collect()
}
/// Twenty that wander about.
pub fn crowd(rng: &mut Rng) -> Vec<(Point3<f64>, Vector3<f64>, TargetMotion)> {
    (0..20).map(|_| {
        let p = Point3::new(rng.uniform::<f64>() * 16.0 - 8.0, rng.uniform::<f64>() * 16.0 - 8.0, 0.0);
        (p, Vector3::new(rng.gaussian(0.0, 0.7), rng.gaussian(0.0, 0.7), 0.0), wander(0.3))
    }).collect()
}
/// Four that drive in circles of about 5 m at 4 m/s.
pub fn turning(rng: &mut Rng) -> Vec<(Point3<f64>, Vector3<f64>, TargetMotion)> {
    (0..4).map(|i| {
        let way = i as f64 * 1.6 + rng.gaussian(0.0, 0.1);
        let middle = Point3::new([-7.0, 7.0][i % 2], [-7.0, 7.0][i / 2], 0.0);
        let v = Vector3::new(way.cos(), way.sin(), 0.0) * 4.0;
        (middle + Vector3::new(v.y, -v.x, 0.0) / 0.8, v, TargetMotion::Wander { turn: 0.8, push: 0.2 })
    }).collect()
}

pub fn show(name: &str, s: &Score, runs: u64) {
    let targets = (s.found + s.missed) as f64;
    println!("{name:<66} swaps {:5.2} a run | missed {:5.2}% | ghosts {:5.2}% | error {:.3} m | known after {:.2} steps", s.swaps as f64 / runs as f64, s.missed as f64 / targets * 100.0, s.ghosts as f64 / targets * 100.0, s.error(), FIRST.swap(0, std::sync::atomic::Ordering::Relaxed) as f64 / 1000.0 / runs as f64);
}

const RUNS: u64 = 60;
type Seen = Vec<(Time, Vec<Detection>, Vec<(u32, Point3<f64>)>)>;
/// Every run of a scene, made on all the cores at once.
fn all(scene: &Scene) -> Vec<Seen> {
    std::thread::scope(|scope| {
        let work: Vec<_> = (0..4).map(|core| scope.spawn(move || (0..RUNS).filter(|seed| seed % 4 == core).map(|seed| watch(scene, seed)).collect::<Vec<_>>())).collect();
        work.into_iter().flat_map(|w| w.join().unwrap()).collect()
    })
}
fn score<const N: usize, P: TargetModel<N, 2> + Sync, F: Filter<N> + Sync, A: Assignment + Sync>(name: &str, tracker: &Tracker<P, F, A>, runs: &[Seen]) {
    let mut sum = Score::new(1.0);
    std::thread::scope(|scope| {
        let work: Vec<_> = runs.chunks(RUNS as usize / 4).map(|part| scope.spawn(move || { let mut s = Score::new(1.0); for seen in part { follow(tracker, seen, &mut s); } s })).collect();
        for w in work { sum.merge(&w.join().unwrap()); }
    });
    show(name, &sum, RUNS);
}

#[test]
#[ignore]
fn defaults() {
    for (name, targets, far) in [("crossing", crossing as fn(&mut Rng) -> _, 5.0), ("crossing, clutter", crossing, 60.0), ("pairs", pairs, 5.0), ("crowd", crowd, 5.0)] {
        let d = detector(0.9, far);
        let best = Tracker { clutter: d.clutter(), ..Tracker::new(ConstantVelocity::<2> { wander: 0.3 }) };
        let runs = all(&Scene { detector: d, targets, seconds: 20 });
        score(&format!("{name}, greedy"), &best.with_solver(Greedy), &runs);
        score(&format!("{name}, Hungarian"), &best, &runs);
        score(&format!("{name}, clutter left at 0.001"), &Tracker { clutter: 1e-3, ..best }, &runs);
    }
}

/// The recipe as the design had it before this chunk: pairs priced by their distance in
/// deviations, one choice for all tracks together, and a track confirmed once seen in 3 of 5
/// steps. Each of the three can be put right on its own.
#[derive(Clone, Copy)]
struct Textbook { gate: f64, by_likelihood: bool, sure_first: bool, confirm: (u32, u32) }

fn textbook(recipe: Textbook, wander: f64, seen: &Seen, score: &mut Score) {
    struct One { id: u32, belief: Gaussian<4>, looks: u32, hits: u32, sure: bool, last: Time }
    let (model, mut list, mut next, mut before) = (ConstantVelocity::<2> { wander }, Vec::<One>::new(), 1, None);
    let limit = gate(recipe.gate, 2);
    let mut run = Score::new(1.0);
    for (i, (time, detections, truth)) in seen.iter().enumerate() {
        let dt = before.map_or(Duration::ZERO, |b| *time - b);
        before = Some(*time);
        for one in &mut list { Ekf.predict(&mut one.belief, &model, &(), dt).unwrap(); }
        let reading = |d: &Detection| (Position::<2> { covariance: d.covariance.fixed_view::<2, 2>(0, 0).into_owned() }, d.position.coords.xy());
        let mut pairs = vec![None; list.len()];
        for round in if recipe.sure_first { [Some(true), Some(false)].as_slice() } else { &[None] } {
            let mut costs = Costs::new(list.len(), detections.len(), |t, d| {
                if round.is_some_and(|sure| sure != list[t].sure) || pairs.contains(&Some(d)) { return f64::INFINITY; }
                let (sensor, z) = reading(&detections[d]);
                let told = Innovation::new(&Ekf.expect(&list[t].belief, &sensor).unwrap(), &z, Angles::NONE).unwrap();
                if told.distance_squared > limit { f64::INFINITY } else if recipe.by_likelihood { -2.0 * told.log_likelihood } else { told.distance_squared }
            });
            costs.skip = Some(if recipe.by_likelihood { 20.0 } else { limit });
            for (pair, found) in pairs.iter_mut().zip(Hungarian.solve(&costs)) { *pair = pair.or(found); }
        }
        for (one, pair) in list.iter_mut().zip(&pairs) {
            one.looks += 1;
            if let Some(d) = pair {
                let (sensor, z) = reading(&detections[*d]);
                Ekf.update(&mut one.belief, &sensor, &z).unwrap();
                (one.hits, one.last) = (one.hits + 1, *time);
            }
            one.sure |= one.hits >= recipe.confirm.0;
        }
        let spare = recipe.confirm.1 - recipe.confirm.0;
        list.retain(|o| if o.sure { *time - o.last <= Duration::from_millis(1000) } else { o.looks - o.hits <= spare });
        for (d, detection) in detections.iter().enumerate().filter(|(d, _)| !pairs.contains(&Some(*d))) {
            let _ = d;
            let mut covariance = Matrix::<f64, 4, 4>::identity() * 9.0;
            covariance.fixed_view_mut::<2, 2>(0, 0).copy_from(&detection.covariance.fixed_view::<2, 2>(0, 0));
            let p = detection.position;
            list.push(One { id: next, belief: Gaussian { mean: [p.x, p.y, 0.0, 0.0].into(), covariance }, looks: 1, hits: 1, sure: false, last: *time });
            next += 1;
        }
        let objects: Vec<_> = list.iter().filter(|o| o.sure).map(|o| TrackedObject {
            id: TrackId(o.id), position: Point3::new(o.belief.mean[0], o.belief.mean[1], 0.0), velocity: Vector3::zeros(), covariance: Matrix::zeros(),
        }).collect();
        if i >= 10 { run.add(truth, &objects); }
    }
    score.merge(&run);
}

#[test]
#[ignore]
fn recipes() {
    let old = Textbook { gate: 0.99, by_likelihood: false, sure_first: false, confirm: (3, 5) };
    for (name, targets, far) in [("crossing", crossing as fn(&mut Rng) -> _, 5.0), ("crossing, clutter", crossing, 60.0), ("pairs", pairs, 5.0), ("crowd", crowd, 5.0)] {
        let d = detector(0.9, far);
        let best = Tracker { clutter: d.clutter(), ..Tracker::new(ConstantVelocity::<2> { wander: 0.3 }) };
        let runs = all(&Scene { detector: d, targets, seconds: 20 });
        for (what, recipe) in [
            ("as planned", old), ("gate 0.999", Textbook { gate: 0.999, ..old }), ("by likelihood", Textbook { by_likelihood: true, ..old }),
            ("sure first", Textbook { sure_first: true, ..old }), ("5 of 7", Textbook { confirm: (5, 7), ..old }),
            ("all but proof", Textbook { gate: 0.999, by_likelihood: true, sure_first: true, ..old }),
            ("all, 5 of 7", Textbook { gate: 0.999, by_likelihood: true, sure_first: true, confirm: (5, 7) }),
            ("all but the gate", Textbook { by_likelihood: true, sure_first: true, confirm: (5, 7), ..old }),
            ("all but likelihood", Textbook { gate: 0.999, sure_first: true, confirm: (5, 7), ..old }),
            ("all but sure first", Textbook { gate: 0.999, by_likelihood: true, confirm: (5, 7), ..old }),
        ] {
            let mut sum = Score::new(1.0);
            std::thread::scope(|scope| {
                let work: Vec<_> = runs.chunks(RUNS as usize / 4).map(|part| scope.spawn(move || { let mut s = Score::new(1.0); for seen in part { textbook(recipe, 0.3, seen, &mut s); } s })).collect();
                for w in work { sum.merge(&w.join().unwrap()); }
            });
            show(&format!("{name}, {what}"), &sum, RUNS);
        }
        score(&format!("{name}, this crate"), &best, &runs);
    }
}

/// Which model and which filter, on targets that turn and targets that stop and go.
#[test]
#[ignore]
fn models() {
    let d = detector(0.9, 5.0);
    for (name, targets) in [("turning", turning as fn(&mut Rng) -> _), ("stop and go", stop_and_go), ("crowd", crowd)] {
        let runs = all(&Scene { detector: d.clone(), targets, seconds: 20 });
        for wander in [0.3, 1.0, 3.0, 6.0] {
            score(&format!("{name}, constant velocity, wander {wander}"), &Tracker { clutter: d.clutter(), speed: 5.0, ..Tracker::new(ConstantVelocity::<2> { wander }) }, &runs);
        }
        for wander in [0.5, 1.0, 3.0, 6.0] {
            score(&format!("{name}, constant acceleration, wander {wander}"), &Tracker { clutter: d.clutter(), speed: 5.0, ..Tracker::new(ConstantAcceleration::<2> { wander }) }, &runs);
        }
        for turn_wander in [0.1, 0.3, 1.0] {
            let turn = Tracker { clutter: d.clutter(), speed: 5.0, ..Tracker::new(CoordinatedTurn { wander: 0.3, turn_wander }) };
            score(&format!("{name}, coordinated turn, turn wander {turn_wander}"), &turn, &runs);
            if turn_wander == 0.3 { score(&format!("{name}, coordinated turn, turn wander {turn_wander}, Ukf"), &turn.with_filter(Ukf::default()), &runs); }
        }
    }
}
/// Four that go straight, slow down to a stop and set off again.
pub fn stop_and_go(rng: &mut Rng) -> Vec<(Point3<f64>, Vector3<f64>, TargetMotion)> {
    (0..4).map(|i| {
        let y = 6.0 * i as f64 - 9.0 + rng.gaussian(0.0, 0.2);
        // 2 m/s² for one second, one second at rest or at 2 m/s in between.
        let corner = |ms: i64, x: f64| (Duration::from_millis(ms), Point3::new(x - 8.0, y, 0.0));
        let mut corners = vec![];
        for lap in 0..4 {
            let (t, x) = (lap * 5000, lap as f64 * 4.0);
            corners.push(corner(t, x));
            for k in 1..=10 { let s = k as f64 * 0.1; corners.push(corner(t + 1000 + k * 100, x + s * s)); }
            for k in 1..=10 { let s = k as f64 * 0.1; corners.push(corner(t + 2500 + k * 100, x + 2.0 + 2.0 * s - s * s)); }
        }
        (Point3::new(-8.0, y, 0.0), Vector3::zeros(), TargetMotion::Route(thunderjaw_sim::Route::Corners { corners, looped: false }))
    }).collect()
}
