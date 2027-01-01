//! The GPS receiver against closed forms, and its noise against what was set.

mod common;

use common::{alone, listen, nimble, spread, velocity};
use std::f64::consts::FRAC_PI_2;
use thunderjaw_core::{
    Duration, Float, Matrix, Point3, PositionFix, Time, Transform2, Transform3, Vector3,
};
use thunderjaw_sim::{Gps, Outage, World};

const STEP: Duration = Duration::from_millis(10);

/// What a receiver on a mast reads in so many steps of a robot that drives
/// ahead at this speed, from (1, 2) on along y. The mast is 30 cm in front of
/// the robot's middle.
fn drive<T: Float>(gps: Gps<T>, speed: f64, seed: u64, steps: usize) -> Vec<(Time, PositionFix)> {
    let start = nimble(Transform2::new(FRAC_PI_2, 1.0, 2.0));
    let (mut simulation, rover) = alone::<T>(World::new(), STEP, seed, start);
    (simulation.send(rover, velocity(speed, 0.0, 0.0))).expect("it can");
    let mast = Transform3::from_translation(0.3, 0.0, 0.5).cast();
    let gps = simulation.mount(rover, "gps", mast, 100.0, gps);
    let gps = gps.expect("it can be mounted");
    let mut fixes = Vec::new();
    for _ in 0..steps {
        let report = simulation.step().expect("nothing is wrong");
        fixes.extend(
            report
                .readings_of(gps)
                .map(|fix| (fix.time, fix.value.cast())),
        );
    }
    fixes
}

/// Where the antenna truly is then.
fn truth(time: Time, speed: f64) -> Point3<f64> {
    let seconds: f64 = (time - Time::ZERO).as_secs();
    Point3::new(1.0, 2.3 + speed * seconds, 0.5)
}

#[test]
fn a_perfect_receiver_gives_the_place_of_its_antenna() {
    fn check<T: Float>(close: f64) {
        let fixes = drive::<T>(Gps::perfect(), 0.7, 1, 1000);
        assert_eq!(fixes.len(), 1000);
        for (time, fix) in fixes {
            let off = (fix.position - truth(time, 0.7)).norm();
            assert!(off < close, "{off} m at {time:?}");
            assert_eq!(fix.covariance, Matrix::<_, 3, 3>::zeros());
        }
    }
    check::<f32>(5e-5);
    check::<f64>(1e-12);
}

#[test]
fn the_noise_has_the_spread_that_was_set_and_says_so() {
    fn check<T: Float>() {
        for (level, height) in [(1.5, 2.0), (0.2, 0.0), (0.0, 3.0)] {
            let gps = Gps {
                level_noise: T::lit(level),
                height_noise: T::lit(height),
                outages: Vec::new(),
            };
            let fixes = drive(gps, 0.0, 5, 10_000);
            let errors = fixes
                .iter()
                .map(|(time, fix)| fix.position - truth(*time, 0.0));
            for (axis, wanted) in [level, level, height].into_iter().enumerate() {
                let (mean, deviation) = spread(errors.clone().map(|error| error[axis]));
                let close = 0.03 * wanted + 1e-6;
                assert!(mean.abs() < close, "{mean} along {axis}, set {wanted}");
                assert!(
                    (deviation - wanted).abs() < close,
                    "{deviation}, set {wanted}"
                );
            }
            // No two axes go together, nor do two fixes in a row.
            let errors: Vec<Vector3<f64>> = errors.collect();
            let together = |pairs: &mut dyn Iterator<Item = (f64, f64)>| {
                pairs.map(|(a, b)| a * b).sum::<f64>() / 10_000.0
            };
            let larger = level.larger(height);
            let most = 0.03 * larger * larger;
            for (a, b) in [(0, 1), (0, 2), (1, 2)] {
                let axes = together(&mut errors.iter().map(|error| (error[a], error[b])));
                assert!(axes.abs() < most, "{axes} between {a} and {b}");
            }
            for axis in 0..3 {
                let pairs = errors.iter().zip(&errors[1..]);
                let row = together(&mut pairs.map(|(one, next)| (one[axis], next[axis])));
                assert!(row.abs() < most, "{row} from one to the next");
            }
            let variances =
                Vector3::new(level, level, height).map(|deviation| deviation * deviation);
            for (_, fix) in &fixes {
                let off = fix.covariance - Matrix::from_diagonal(&variances);
                assert!(off.amax() < 1e-6, "{off}");
            }
        }
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn an_outage_leaves_out_its_fixes_and_changes_no_other() {
    fn check<T: Float>() {
        let with = |outages| {
            let gps = Gps {
                outages,
                ..Gps::<T>::default()
            };
            drive(gps, 1.0, 9, 600)
        };
        let all = with(vec![]);
        assert_eq!(all.len(), 600);
        let millis = |millis: i64| Time::from_nanos(millis * 1_000_000);
        // Half a second, whose last instant has a fix again.
        let time = Outage::During {
            from: millis(500),
            to: millis(1000),
        };
        // The antenna is at y = 2.3 when the robot is at 2, and comes through
        // here between 1.7 s and 2.7 s. The robot is in it later than that.
        let tunnel = |x: f64, z: f64| Outage::Inside {
            low: Point3::new(x - 0.1, 3.995, 0.0).cast(),
            high: Point3::new(x + 0.1, 5.005, z).cast(),
        };
        let at = |from, to| move |time: &Time| !(millis(from)..millis(to)).contains(time);
        let without = |keep: &dyn Fn(&Time) -> bool| {
            let fixes = all.iter().filter(|(time, _)| keep(time));
            fixes.copied().collect::<Vec<_>>()
        };
        assert!(with(vec![time]) == without(&at(500, 1000)));
        assert!(with(vec![tunnel(1.0, 3.0)]) == without(&at(1700, 2710)));
        let (one, two) = (at(500, 1000), at(1700, 2710));
        let both = with(vec![tunnel(1.0, 3.0), time]);
        assert!(both == without(&|time| one(time) && two(time)));
        // Beside one, and above one.
        assert!(with(vec![tunnel(1.2, 3.0), tunnel(1.0, 0.4)]) == all);
    }
    check::<f32>();
    check::<f64>();
}

#[test]
fn the_sides_of_a_box_belong_to_it() {
    let start = nimble::<f64>(Transform2::identity());
    let (mut simulation, rover) = alone(World::new(), STEP, 1, start);
    let here = Point3::origin();
    let boxes = [Vector3::zeros(), Vector3::x(), -Vector3::x()].map(|size| Outage::Inside {
        low: here + size.map(|side: f64| side.smaller(0.0)),
        high: here + size.map(|side: f64| side.larger(0.0)),
    });
    for (i, outage) in boxes.into_iter().enumerate() {
        let gps = Gps {
            outages: vec![outage],
            ..Gps::perfect()
        };
        let gps = simulation.mount(rover, &i.to_string(), Transform3::identity(), 100.0, gps);
        let fixes = listen(&mut simulation, gps.expect("it can be mounted"), 10);
        assert_eq!(fixes.len(), 0, "{outage:?}");
    }
}
