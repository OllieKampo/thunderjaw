//! The fleet as the file has it, against one robot alone, and by orders from another program.
use thunderjaw::lab::{InScenario, Setting};
use thunderjaw::link::{Session, Tell, Wants};
use thunderjaw::sim::Run;
use thunderjaw::*;
use thunderjaw_demos::{Demo, Exploring, Link, Program};

const FILE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../scenarios/fleet.toml");

/// So many of its robots, in the office of this seed.
fn fleet(seed: u64, robots: usize) -> Exploring {
    let mut scenario = InScenario::load(FILE).unwrap().scenario(&Setting::new(), seed).unwrap();
    let left: Vec<String> = scenario.robots.drain(robots..).map(|robot| robot.name).collect();
    scenario.script.retain(|order| !left.contains(&order.robot));
    scenario.pass.clear();
    let Program::Fleet(fleet) = scenario.program().unwrap() else { panic!() };
    let mut run = Run::new(scenario.clone()).unwrap();
    run.simulation_mut().switch_faults(false);
    fleet.start(&scenario, run).unwrap()
}

#[test]
fn three_see_the_place_sooner_than_one() {
    let [one, three] = std::thread::scope(|threads| [1, 3].map(|robots| threads.spawn(move || seen_after(fleet(3, robots)))).map(|job| job.join().unwrap()));
    println!("one {one:.1} s, three {three:.1} s");
    assert!(three < one / 1.5);
}

/// The script leaves it to another program, which hears how far they are and sends them on.
#[test]
fn another_program_sends_them_out_and_to_a_place() {
    let mut scenario = InScenario::load(FILE).unwrap().scenario(&Setting::new(), 3).unwrap();
    (scenario.script, scenario.pass) = (vec![], vec![]);
    let Program::Fleet(mut fleet) = scenario.program().unwrap() else { panic!() };
    fleet.link = Some(Link { address: "127.0.0.1:0".into(), programs: 1 });
    let mut run = Run::new(scenario.clone()).unwrap();
    run.simulation_mut().switch_faults(false);
    let mut demo = fleet.start(&scenario, run).unwrap();
    let at = demo.server.as_ref().unwrap().address().unwrap();
    let other = std::thread::spawn(move || {
        let mut session = Session::connect(at, "away team", Wants { clock: true, ..Wants::default() }).unwrap();
        let all = ["red", "green", "blue"].map(|name| session.robot(name).unwrap());
        let mut until = |orders: [Action; 3], done: Activity| {
            for (robot, order) in all.into_iter().zip(orders) { session.send(robot, order).unwrap() }
            let mut doing = [const { Activity::Idle }; 3];
            while doing.iter().any(|now| *now != done) {
                for tell in session.advance(Duration::from_millis(200)).unwrap() {
                    match tell { Tell::Telemetry(robot) => doing[usize::from(robot.robot.0)] = robot.activity, Tell::Refused(why) => panic!("{why}"), _ => {} }
                }
                assert!(session.time() < Time::ZERO + Duration::from_secs(230.0), "{doing:?}");
            }
        };
        until([Action::Explore, Action::Explore, Action::Explore], Activity::Explored);
        until([[3.0, 3.0], [1.5, 1.5], [4.5, 1.5]].map(|[x, y]| Action::Waypoint([x, y, 0.0].into())), Activity::Arrived);
    });
    while !demo.run().done() && demo.step().unwrap() {}
    other.join().unwrap();
    assert!(demo.coverage().1 > 0.95);
    // They meet where they were sent, each by its own map.
    for (rover, [x, y]) in demo.rovers.iter().zip([[3.0, 3.0], [1.5, 1.5], [4.5, 1.5]]) {
        let at = demo.run().simulation().robot(rover.id).unwrap().state().pose.translation;
        assert!((at.x - x).hypot(at.y - y) < 0.25, "{} at {at}", rover.name);
    }
}

/// One run, a line for each five seconds: `SEED=2 cargo test ... watch -- --ignored --nocapture`.
#[test]
#[ignore]
fn watch() {
    let get = |name: &str, usual: u64| std::env::var(name).map_or(usual, |n| n.parse().unwrap());
    let mut demo = fleet(get("SEED", 3), get("ROBOTS", 3) as usize);
    for tick in 1.. {
        let on = !demo.run().done() && demo.step().unwrap();
        if tick % 250 == 0 || !on || tick == 20 {
            let (each, all) = demo.coverage();
            print!("{:6.1} seen {all:.3} {each:.2?}", (demo.run().simulation().clock().now() - Time::ZERO).as_secs::<f64>());
            for rover in &demo.rovers { let p = rover.pose().translation; print!("; {} {:.1} {:.1} {:?} scans {}", rover.name, p.x, p.y, rover.shift.activity(), rover.survey.scans().len()) }
            println!();
        }
        if !on { break }
    }
    let rounded = |place: &thunderjaw::Point2<f64>| ((place.x * 2.0).round() as i32, (place.y * 2.0).round() as i32);
    let unseen: std::collections::BTreeSet<_> = demo.unseen().map(rounded).collect();
    for y in (0..=40).rev() { println!("{}", (0..=60).map(|x| if unseen.contains(&(x, y)) { '#' } else { '.' }).collect::<String>()) }
}

/// Until 95 % of the place has been seen, s.
fn seen_after(mut demo: Exploring) -> f64 {
    while !demo.run().done() && demo.step().unwrap() {
        if demo.coverage().1 >= 0.95 { break }
    }
    (demo.run().simulation().clock().now() - Time::ZERO).as_secs()
}

/// Three against one in many offices: `RACES=n`.
#[test]
#[ignore]
fn table() {
    let count: u64 = std::env::var("RACES").map_or(12, |n| n.parse().unwrap());
    let mut rows: Vec<[f64; 4]> = std::thread::scope(|threads| {
        let jobs: Vec<_> = (0..4).map(|worker| threads.spawn(move || (0..count).filter(|seed| seed % 4 == worker).map(|seed| {
            let [one, two, three] = [1, 2, 3].map(|robots| seen_after(fleet(seed, robots)));
            println!("{seed}: one {one:.0} s, two {two:.0} s, three {three:.0} s");
            [one, two, three, one / three]
        }).collect::<Vec<_>>())).collect();
        jobs.into_iter().flat_map(|job| job.join().unwrap()).collect()
    });
    let mean = |i: usize| rows.iter().map(|row| row[i]).sum::<f64>() / rows.len() as f64;
    println!("mean: one {:.0} s, two {:.0} s, three {:.0} s", mean(0), mean(1), mean(2));
    rows.sort_by(|a, b| a[3].total_cmp(&b[3]));
    println!("times as fast: worst {:.2}, median {:.2}, best {:.2}", rows[0][3], rows[rows.len() / 2][3], rows[rows.len() - 1][3]);
}
