//! Writes down what the three demos show, for a drawing: `cargo run --release --example draw -- folder`.
use std::fmt::Write;
use thunderjaw::sim::{Scenario, World};
use thunderjaw::{CellState, Occupancy, Point2, Time};
use thunderjaw_demos::{Demo, Program, Result};

fn world(out: &mut String, world: &World) {
    for (_, solid) in world.solids() {
        let half = [solid.extent(&thunderjaw::Vector3::x()), solid.extent(&thunderjaw::Vector3::y())];
        let at = solid.at.translation;
        let yaw = solid.at.rotation.euler_angles().2;
        writeln!(out, "solid {} {} {} {} {yaw}", at.x, at.y, half[0], half[1]).unwrap();
    }
}

fn main() -> Result<()> {
    let folder = std::env::args().nth(1).unwrap_or(".".into());
    let file = |name: &str| Scenario::load(format!("scenarios/{name}.toml"));
    let write = |name: &str, out: String| std::fs::write(format!("{folder}/{name}.txt"), out);

    let scenario = file("planner_race")?;
    let Program::PlannerRace(settings) = scenario.program()? else { unreachable!() };
    let mut race = settings.start(&scenario, thunderjaw::sim::Run::new(scenario.clone())?)?;
    let mut out = String::new();
    let mut searches = 0;
    while race.step()? {
        let fallen = race.lanes.iter().any(|lane| lane.outcome.is_some()) && race.run().simulation().clock().now() > Time::ZERO + thunderjaw::Duration::from_millis(900);
        if searches == 0 && race.lanes[0].outcome.is_some() || searches == 1 && fallen && race.winner.is_some() {
            if searches == 0 { world(&mut out, race.run().simulation().world()) } else { out += "again\n"; world(&mut out, race.run().simulation().world()) }
            for lane in &race.lanes {
                for step in &lane.steps { writeln!(out, "step {} {} {}", lane.racer.to_string().replace(' ', ""), step.at.x, step.at.y)? }
                for pose in lane.path.iter().flat_map(|path| &path.poses) { writeln!(out, "way {} {} {}", lane.racer.to_string().replace(' ', ""), pose.translation.x, pose.translation.y)? }
            }
            searches += 1;
        }
        let at = race.run().simulation().truth().robots[0].pose.translation;
        writeln!(out, "robot {} {}", at.x, at.y)?;
    }
    write("race", out)?;

    let scenario = file("errand")?;
    let Program::Errand(settings) = scenario.program()? else { unreachable!() };
    let mut errand = settings.start(&scenario, thunderjaw::sim::Run::new(scenario.clone())?)?;
    errand.run_mut().simulation_mut().switch_faults(false);
    let mut out = String::new();
    world(&mut out, errand.run().simulation().world());
    let mut home = None;
    while errand.step()? {
        let truth = errand.run().simulation().truth().robots[0].pose.to_planar();
        if let Some(local) = errand.truth() {
            home = Some(truth * local.inverse());
            let guess = home.unwrap() * errand.survey.pose();
            writeln!(out, "walk {} {} {} {}", truth.translation.x, truth.translation.y, guess.translation.x, guess.translation.y)?;
        }
    }
    let home = home.ok_or("no map")?;
    for x in 0..280 { for y in 0..160 {
        let place = Point2::new((f64::from(x) + 0.5) * 0.05, (f64::from(y) + 0.5) * 0.05);
        let state = Occupancy::<2>::state(&**errand.survey.map(), &home.to_child(place));
        writeln!(out, "cell {} {} {}", place.x, place.y, match state { CellState::Unknown => 0, CellState::Free => 1, CellState::Occupied => 2 })?;
    } }
    write("errand", out)?;

    let scenario = file("fleet")?;
    let Program::Fleet(settings) = scenario.program()? else { unreachable!() };
    let mut fleet = settings.start(&scenario, thunderjaw::sim::Run::new(scenario.clone())?)?;
    fleet.run_mut().simulation_mut().switch_faults(false);
    let mut out = String::new();
    world(&mut out, fleet.run().simulation().world());
    while fleet.step()? {
        for robot in fleet.run().simulation().truth().robots { write!(out, "drive")?; writeln!(out, " {} {}", robot.pose.translation.x, robot.pose.translation.y)? }
    }
    for (number, rover) in fleet.rovers.iter().enumerate() {
        for x in 0..600 { for y in 0..400 {
            let place = Point2::new((f64::from(x) + 0.5) * 0.05, (f64::from(y) + 0.5) * 0.05);
            let state = Occupancy::<2>::state(&**rover.survey.map(), &place);
            if state != CellState::Unknown { writeln!(out, "cell{number} {} {} {}", place.x, place.y, if state == CellState::Free { 1 } else { 2 })? }
        } }
    }
    write("fleet", out)?;
    Ok(())
}
