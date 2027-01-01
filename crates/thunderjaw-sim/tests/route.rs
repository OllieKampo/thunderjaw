//! The scenario behind the gate of release 0.2.0, which checks itself.

use thunderjaw_core::{Float, Shape, Vector3};
use thunderjaw_sim::{At, CheckResult, Run, Scenario};

const ROUTE: &str = include_str!("../../../scenarios/route.toml");

fn route<T: Float>() -> Scenario<T> {
    Scenario::from_toml(ROUTE).unwrap_or_else(|error| panic!("{error}"))
}

fn played<T: Float>(scenario: Scenario<T>) -> Run<T> {
    let mut run = Run::new(scenario).expect("it makes sense");
    run.finish().expect("nothing goes wrong");
    run
}

/// What decided a check, in `f64`.
fn value<T: Float>(result: &CheckResult<T>) -> f64 {
    let measured = result.decided_by.expect("it was measured");
    measured.value.to_f64()
}

#[test]
fn the_route_passes() {
    fn check<T: Float>() {
        let run = played(route::<T>());
        let verdict = run.verdict();
        assert!(verdict.passed(), "{verdict:?}");
        let [gets_there, touches_nothing] = &verdict.results[..] else {
            panic!("it has two checks");
        };
        assert_eq!(value(touches_nothing), 0.0);

        // The file works out where it ends, but for the rounding of its times.
        assert!(value(gets_there) < 1e-3, "{}", value(gets_there));
    }
    check::<f32>();
    check::<f64>();
}

/// The same with one wall more, from side to side.
#[test]
fn the_route_fails_with_a_wall_across_it() {
    fn check<T: Float>() {
        for (size, x, y) in [
            // In the first leg, and in the second.
            ([0.2, 1.6], 3.0, 0.0),
            ([1.6, 0.2], 5.0, 2.0),
        ] {
            let mut scenario = route::<T>();
            let size = Vector3::new(T::lit(size[0]), T::lit(size[1]), T::one());
            let (x, y, z) = (T::lit(x), T::lit(y), T::lit(0.5));
            let at = At {
                x,
                y,
                z,
                ..At::default()
            };
            scenario.world.add(Shape::Box { size }, at);
            let run = played(scenario);
            let verdict = run.verdict();
            let passed: Vec<bool> = (verdict.results.iter())
                .map(|result| result.passed)
                .collect();
            assert_eq!(passed, [false, false], "{verdict:?}");
        }
    }
    check::<f32>();
    check::<f64>();
}

/// What it sends on the way is what the later parts of the release draw, log
/// and replay, so there has to be some of it.
#[test]
fn the_route_gives_readings_of_both_sensors() {
    let mut run = Run::new(route::<f64>()).expect("it makes sense");
    let mut counts = [0; 2];
    while !run.is_over() {
        let report = run.step().expect("nothing goes wrong");
        for (sensor, _) in &report.readings {
            counts[usize::from(*sensor)] += 1;
        }
    }
    assert_eq!(counts, [16 * 50, 16 * 10]);
}
