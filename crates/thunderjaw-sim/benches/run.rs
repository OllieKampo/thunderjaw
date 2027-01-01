//! What a script and its checks add to a step, and how long the scenario of
//! release 0.2.0's gate takes. `just bench sim` runs this.

use criterion::Criterion;
use thunderjaw_core::{Action, Duration, Float, Point3, VelocityCommand};
use thunderjaw_sim::{Check, Measure, Run, Scenario, When};

const ROUTE: &str = include_str!("../../../scenarios/route.toml");

/// The route without its sensors, whose readings would hide the rest. Its
/// robot drives in a circle for longer than any benchmark, and four checks
/// look at it.
fn in_a_circle<T: Float>() -> Scenario<T> {
    let mut scenario = Scenario::from_toml(ROUTE).expect("it is a scenario");
    scenario.duration = Duration::from_millis(1_000_000_000_000);
    scenario.robots[0].sensors.clear();
    scenario.script.clear();
    let circle = VelocityCommand {
        forward: T::lit(0.25),
        turn: T::one(),
        ..VelocityCommand::default()
    };
    scenario.cue(Duration::ZERO, "rover", Action::Velocity(circle));
    let robot = || "rover".to_owned();
    let to = Point3::origin();
    let distance = || Measure::Distance { robot: robot(), to };
    let collisions = Measure::Collisions { robot: robot() };
    scenario.pass = [
        ("at the end", distance(), When::AtEnd),
        ("always", distance(), When::Always),
        ("once", distance(), When::Once),
        ("touches nothing", collisions, When::AtEnd),
    ]
    .map(|(name, measure, when)| Check {
        at_most: Some(T::one()),
        when,
        ..Check::new(name, measure)
    })
    .into();
    scenario
}

fn steps<T: Float>(c: &mut Criterion, number: &str) {
    let mut group = c.benchmark_group("run");
    let scenario = in_a_circle::<T>();
    let mut alone = scenario.build().expect("it makes sense");
    let robot = alone.find_robot("rover").expect("it is there");
    (alone.send(robot, scenario.script[0].order)).expect("it can do that");
    group.bench_function(format!("a step of the simulation, {number}"), |b| {
        b.iter(|| alone.step().expect("nothing goes wrong").time);
    });
    let mut run = Run::new(scenario).expect("it makes sense");
    group.bench_function(format!("the same with four checks, {number}"), |b| {
        b.iter(|| run.step().expect("nothing goes wrong").time);
    });
    // A filter can leave this one out.
    let was_stepped = run.simulation().clock().steps() > 0;
    assert_eq!(run.verdict().passed(), was_stepped);
}

/// From the text to the verdict.
fn route<T: Float>(c: &mut Criterion, number: &str) {
    let mut group = c.benchmark_group("run");
    group.bench_function(format!("the route is read, {number}"), |b| {
        b.iter(|| Scenario::<T>::from_toml(ROUTE).expect("it is a scenario"));
    });
    let scenario = Scenario::<T>::from_toml(ROUTE).expect("it is a scenario");
    group.sample_size(20);
    group.bench_function(format!("the route is driven, {number}"), |b| {
        b.iter(|| {
            let mut run = Run::new(scenario.clone()).expect("it makes sense");
            let verdict = run.finish().expect("nothing goes wrong");
            assert!(verdict.passed());
            verdict
        });
    });
}

fn main() {
    let mut c = Criterion::default().configure_from_args();
    steps::<f64>(&mut c, "f64");
    steps::<f32>(&mut c, "f32");
    route::<f64>(&mut c, "f64");
    route::<f32>(&mut c, "f32");
    c.final_summary();
}
