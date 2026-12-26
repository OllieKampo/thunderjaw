//! The lab at work on the filters and the tracker, run by hand:
//! cargo test --release -p thunderjaw-lab --test tuning -- --ignored --nocapture
use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use thunderjaw_core::*;
use thunderjaw_filters::*;
use thunderjaw_lab::*;
use thunderjaw_sim::{Detector, Kinematic, Omni, Simulation, TargetMotion, View, World};
use thunderjaw_tracking::*;

type Seen = Vec<(Time, Vec<Detection>, Vec<(u32, Point3<f64>)>)>;

/// Twelve that wander about, with one detection in ten missed and some that are nothing.
fn watch(seed: u64, targets: usize, false_alarms: f64) -> Seen {
    let detector = Detector { view: View { range: 20.0, width: std::f64::consts::TAU }, detects: 0.9, false_alarms, noise: 0.1 };
    let mut s = Simulation::<f64>::new(World::new(), Duration::from_millis(20), seed);
    let r = s.add_robot("post", Kinematic::new(Omni::default(), Transform3::identity())).unwrap();
    let mut rng = Rng::new(seed).child(77);
    for _ in 0..targets {
        let p = Point3::new(rng.uniform::<f64>() * 16.0 - 8.0, rng.uniform::<f64>() * 16.0 - 8.0, 0.0);
        s.add_target(p, Vector3::new(rng.gaussian(0.0, 0.7), rng.gaussian(0.0, 0.7), 0.0), TargetMotion::Wander { turn: 0.0, push: 0.3 });
    }
    let radar = s.mount(r, "radar", Transform3::identity(), 10.0, detector).unwrap();
    let mut seen = vec![];
    for _ in 0..10 * 50 {
        let found = s.step().unwrap().readings_of(radar).next().map(|r| (r.time, r.value.clone()));
        if let Some((time, detections)) = found {
            seen.push((time, detections, s.targets().iter().enumerate().map(|(i, t)| (i as u32, t.position)).filter(|(_, p)| p.coords.norm() < 20.0).collect()));
        }
    }
    seen
}

/// Every setting sees the same readings, so each run of the simulator happens once.
#[derive(Default)]
struct Shelf(Mutex<HashMap<u64, Arc<Seen>>>);
impl Shelf {
    fn get(&self, seed: u64) -> Arc<Seen> {
        if let Some(seen) = self.0.lock().unwrap().get(&seed) { return seen.clone() }
        let seen = Arc::new(watch(seed, 12, 30.0));
        self.0.lock().unwrap().insert(seed, seen.clone());
        seen
    }
}

fn track(shelf: &Shelf, setting: &Setting, seed: u64) -> std::result::Result<Scores, Problem> {
    let tracker = Tracker {
        gate: 1.0 - setting.real("miss")?, detects: setting.real("detects")?, clutter: setting.real("clutter")?,
        confirm: setting.real("confirm")?, drop: setting.real("drop")?,
        ..Tracker::new(ConstantVelocity::<2> { wander: setting.real("wander")? })
    };
    let (mut tracks, mut score) = (Tracks::new(), Score::new(1.0));
    for (i, (time, detections, truth)) in shelf.get(seed).iter().enumerate() {
        tracker.step(&mut tracks, *time, detections)?;
        if i >= 10 { score.add(truth, tracks.objects()) }
    }
    let (swaps, wrong) = (score.swaps as f64, (score.missed + score.ghosts) as f64 / 90.0);
    Ok([("swaps", swaps), ("missed", score.missed as f64), ("ghosts", score.ghosts as f64), ("error", score.error()), ("wrong", wrong + swaps)].into())
}
fn tracker_space() -> Space {
    Space::new().log("miss", 1e-5, 0.1).real("detects", 0.6, 0.99).log("clutter", 1e-4, 1.0).log("confirm", 10.0, 1e10).log("drop", 1e-5, 0.1).log("wander", 0.03, 10.0)
}
fn today() -> Setting {
    let clutter = Detector { view: View { range: 20.0, width: std::f64::consts::TAU }, detects: 0.9, false_alarms: 30.0, noise: 0.1 }.clutter();
    Setting::new().with("miss", 1e-3).with("detects", 0.9).with("clutter", clutter).with("confirm", 1e5).with("drop", 5e-3).with("wander", 0.3)
}

/// How much is won by giving every setting the same seeds.
#[test]
#[ignore]
fn same_seeds() {
    let shelf = Shelf::default();
    let objective = |setting: &Setting, seed: u64| track(&shelf, setting, seed);
    let e = Experiment { start: Some(today()), ..Experiment::new("", tracker_space(), Goal::least("wrong")) };
    for (what, other) in [("wander 0.3 to 0.45", today().with("wander", 0.45)), ("gate 0.999 to 0.99", today().with("miss", 1e-2)), ("confirm 1e5 to 1e3", today().with("confirm", 1e3)), ("wander 0.3 to 1", today().with("wander", 1.0))] {
        let trials = Runner::default().try_out(&e, &objective, &[today(), other], 0..400).unwrap();
        for score in ["swaps", "wrong", "error"] {
            let both: Vec<Vec<f64>> = trials.iter().map(|t| t.scores(score, 0..400)).collect();
            let pairs: Vec<_> = both[0].iter().copied().zip(both[1].iter().copied()).collect();
            let c = Comparison::paired(&pairs);
            let apart = (Summary::of(&both[0]).deviation.powi(2) + Summary::of(&both[1]).deviation.powi(2)).sqrt();
            println!("{what}, {score}: {c}; other seeds would need {:.1} times the runs", (apart / c.change.deviation).powi(2));
        }
    }
}

/// What each search makes of the tracker, and what is left of it on fresh seeds.
#[test]
#[ignore]
fn tracker() {
    let shelf = Shelf::default();
    let objective = |setting: &Setting, seed: u64| track(&shelf, setting, seed);
    let poor = today().with("miss", 0.03).with("clutter", 0.3).with("confirm", 100.0).with("wander", 3.0);
    for (from, start) in [("today", today()), ("a poor start", poor)] {
        for (which, search) in [
            ("random", Method::from(Random {})), ("halving", Halving::default().into()), ("cma-es, new seeds", CmaEs::default().into()),
            ("cma-es, same seeds", CmaEs { new_seeds: false, ..Default::default() }.into()), ("bayes", Bayes::default().into()),
        ] {
            let (mut promised, mut kept, mut before) = (0.0, 0.0, 0.0);
            let mut last = None;
            for seed in 0..2 {
                let e = Experiment { seeds: 16, budget: 16 * 80, fresh: 200, seed, start: Some(start.clone()), search: search.clone(), ..Experiment::new("", tracker_space(), Goal::least("wrong")) };
                let results = Runner::default().run(&e, &objective).unwrap();
                let best = results.best().unwrap().unwrap();
                let gain = results.gain().unwrap().unwrap();
                promised += results.summary(best, "wrong").mean / 2.0;
                kept += gain.after / 2.0;
                before += gain.before / 2.0;
                last = Some(best.setting.clone());
            }
            println!("{from}, {which:<18}: {before:.3} at first, {promised:.3} promised, {kept:.3} on fresh seeds; {}", last.unwrap());
        }
    }
}

struct Drive { steps: Vec<(Odometry, Option<PositionFix>, Vector<f64, 3>)> }

/// A minute round a yard, on wheels that slip and are not quite the size on paper, with GPS that
/// drifts by more than it says.
fn drive(seed: u64, drift: f64) -> Drive {
    use thunderjaw_sim::{DiffDrive, Gps, GpsDrift, Slip, WheelOdometry};
    let mut s = Simulation::<f64>::new(World::new(), Duration::from_millis(20), seed);
    let r = s.add_robot("rover", Kinematic::new(DiffDrive::default(), Transform3::identity())).unwrap();
    let mut rng = Rng::new(seed).child(5);
    let wheels = WheelOdometry { radius_error: rng.gaussian(0.0, 0.01), base_error: rng.gaussian(0.0, 0.02), slip: Some(Slip { every: 5.0, length: 0.3, extra: 0.5 }), ..Default::default() };
    let gps = Gps { drift: Some(GpsDrift { size: drift, memory: Duration::from_secs(10.0), jump: 0.0, jump_every: Duration::from_secs(1e6) }), ..Default::default() };
    let wheels = s.mount(r, "wheels", Transform3::identity(), 50.0, wheels).unwrap();
    let gps = s.mount(r, "gps", Transform3::identity(), 5.0, gps).unwrap();
    let mut steps = vec![];
    for i in 0..60 * 50 {
        if i % 200 == 0 { s.send(r, Action::Velocity(VelocityCommand { forward: 0.8, turn: rng.gaussian(0.0, 0.4), ..Default::default() })).unwrap() }
        let report = s.step().unwrap();
        let turned = report.readings_of(wheels).next().map(|r| *r.value);
        let fix = report.readings_of(gps).next().map(|r| *r.value);
        let pose = s.robot(r).unwrap().state().pose;
        let yaw = pose.rotation.euler_angles().2;
        if let Some(turned) = turned { steps.push((turned, fix, [pose.translation.x, pose.translation.y, yaw].into())) }
    }
    Drive { steps }
}

fn localise(drive: &Drive, doubt: f64, gps: f64) -> Scores {
    let model = DeadReckoning { doubt };
    let mut belief = Gaussian { mean: Vector::<f64, 3>::zeros(), covariance: Matrix::from_diagonal(&[0.01, 0.01, 0.01].into()) };
    let (mut squares, mut surprise, mut unlikely, mut fixes) = (0.0, 0.0, 0.0, 0.0);
    for (turned, fix, truth) in &drive.steps {
        Ekf.predict(&mut belief, &model, turned, Duration::from_millis(20)).unwrap();
        if let Some(fix) = fix {
            let (_, place) = Position::<2>::of(fix);
            let told = Ekf.update(&mut belief, &Position::<2> { covariance: Matrix::identity() * gps * gps }, &place).unwrap();
            unlikely -= told.log_likelihood;
            fixes += 1.0;
        }
        let mut off = belief.mean - truth;
        off[2] = wrap_angle(off[2]);
        squares += off.xy().norm_squared();
        surprise += off.dot(&(belief.covariance.try_inverse().unwrap() * off));
    }
    let steps = drive.steps.len() as f64;
    Scores::from([("error", (squares / steps).sqrt()), ("surprise", surprise / steps), ("unlikely", unlikely / fixes)])
}

/// The lab's first job. Tuned for the least error, for the readings to be likely, which needs no
/// truth and so works on a real robot's log too, or for the least error while the filter stays
/// honest about it.
#[test]
#[ignore]
fn filter_noise() {
    for drift in [0.0, 0.7] {
        let shelf: Mutex<HashMap<u64, Arc<Drive>>> = Mutex::default();
        let objective = |setting: &Setting, seed: u64| {
            let kept = shelf.lock().unwrap().get(&seed).cloned();
            let one = kept.unwrap_or_else(|| { let new = Arc::new(drive(seed, drift)); shelf.lock().unwrap().insert(seed, new.clone()); new });
            Ok(localise(&one, setting.real("doubt")?, setting.real("gps")?))
        };
        let space = Space::new().log("doubt", 0.1, 1e4).log("gps", 0.1, 10.0);
        let start = Setting::new().with("doubt", 1.0).with("gps", 1.0);
        let honest = Limit { over: Over::Mean, ..Limit::at_most("surprise", 3.5) };
        for (goal, limits) in [(Goal::least("error"), vec![]), (Goal::least("unlikely"), vec![]), (Goal::least("error"), vec![Limit { at_least: Some(2.5), ..honest }])] {
            let e = Experiment { seeds: 20, budget: 20 * 60, fresh: 60, limits: limits.clone(), start: Some(start.clone()), search: Bayes::default().into(), ..Experiment::new("", space.clone(), goal.clone()) };
            let results = Runner::default().run(&e, &objective).unwrap();
            let best = results.best().unwrap().unwrap();
            println!("drift {drift}, least {} with {} limits: {}", goal.score, limits.len(), best.setting);
            for score in ["error", "surprise", "unlikely"] {
                let first = &results.trials[0];
                println!("   {score}: {}", Comparison::of(first, best, score, e.fresh_runs()).unwrap());
            }
        }
    }
}

/// Enough seeds to see a swap that happens once in ten runs.
#[test]
#[ignore]
fn tracker_in_earnest() {
    let shelf = Shelf::default();
    let objective = |setting: &Setting, seed: u64| track(&shelf, setting, seed);
    let e = Experiment { seeds: 100, budget: 100 * 50, fresh: 400, start: Some(today()), search: Bayes { batch: 1, first: None }.into(), ..Experiment::new("", tracker_space(), Goal::least("wrong")) };
    let results = Runner::default().run(&e, &objective).unwrap();
    let best = results.best().unwrap().unwrap();
    println!("{}: {}; promised {:.3}", best.setting, results.gain().unwrap().unwrap(), results.summary(best, "wrong").mean);
    for score in ["swaps", "missed", "ghosts", "error"] {
        println!("   {score}: {}", Comparison::of(&results.trials[0], best, score, e.fresh_runs()).unwrap());
    }
}
