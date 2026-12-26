#![cfg(feature = "sim")]
use thunderjaw_core::*;
use thunderjaw_lab::*;
use thunderjaw_sim::{At, Check, DiffDrive, Measure, Order, Place, Scenario, When, WorldGen};

fn drive() -> Scenario {
    let mut scenario = Scenario { duration: Duration::from_millis(4000), ..Default::default() };
    scenario.add_robot("rover", DiffDrive::default(), At::default());
    scenario.cue(Duration::ZERO, "rover", Order::Velocity(VelocityCommand { forward: 0.5, ..Default::default() }));
    let measure = Measure::Distance { robot: "rover".into(), to: Point3::new(3.0, 0.0, 0.0) };
    scenario.pass.push(Check { name: "gets there".into(), measure, at_most: Some(0.1), at_least: None, when: When::AtEnd, because: None });
    scenario
}

#[test]
fn a_scenario_is_an_objective() {
    let objective = InScenario::new(&drive()).unwrap();
    let speed = "scenario.script.0.order.velocity.forward";
    let e = Experiment { seeds: 1, budget: 25, fresh: 0, search: Bayes::default().into(), ..Experiment::new("", Space::new().real(speed, 0.1, 1.0), Goal::least("gets there")) };
    let results = Runner::default().run(&e, &objective).unwrap();
    let best = results.best().unwrap().unwrap();
    // A little faster than 3 m in 4 s, since it has to get up to speed first.
    assert!((best.setting.real(speed).unwrap() - 0.79).abs() < 0.03, "{}", best.setting);
    assert_eq!(best.runs[&0].scores["failures"], 0.0);
    // Without a setting it is the scenario as it was, which stops short.
    assert_eq!(objective.run(&Setting::new(), 3).unwrap().scores["failures"], 1.0);
    // A misspelt place is refused, whether the file lacks it or the reader does.
    for (name, why) in [("scenario.robots.rover.model.diff_drive.track", "unknown field `track`"), ("scenario.robots.river.name", "no river in robots.river.name")] {
        let error = objective.run(&Setting::new().with(name, 0.3), 0).unwrap_err().to_string();
        assert!(error.contains(why), "{error}");
    }
}

#[test]
fn a_program_drives_and_worlds_always_have_a_way() {
    let mut scenario = drive();
    scenario.world.generate = Some(WorldGen { place: Place::Office { rooms: [4, 4], door_width: 1.0 }, size: [16.0, 16.0], seed: 0, robot_radius: 0.3 });
    let objective = InScenario::new(&scenario).unwrap();
    let moved = (0..200).filter(|seed| {
        let one = objective.scenario(&Setting::new(), *seed).unwrap();
        let world = one.world.generate.unwrap();
        assert!(one.seed == *seed && world.build().is_ok() && world.seed % 1_000_000_000 == *seed);
        world.seed != *seed
    }).count();
    assert!(moved > 20, "only {moved} seeds had no way through");
    // The program reads its own part of the setting and measures what the scenario cannot.
    let objective = InScenario::new(&drive()).unwrap().driven_by(|setting, run| {
        let rover = run.simulation().find_robot("rover")?;
        while !run.done() {
            let x = run.simulation().robot(rover).unwrap().state().pose.translation.x;
            run.send(rover, Action::Velocity(VelocityCommand { forward: setting.real("gain")? * (3.0 - x), ..Default::default() }))?;
            run.step()?;
        }
        Ok(())
    });
    let off = |gain: f64| objective.run(&Setting::new().with("gain", gain), 0).unwrap().scores["gets there"];
    assert!(off(2.0) < 0.05 && off(0.1) > 1.0, "{} {}", off(2.0), off(0.1));
}
