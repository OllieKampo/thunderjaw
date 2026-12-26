//! The race as the file has it, in the log, and in many other offices.
use std::fs::File;
use std::io::BufReader;
use thunderjaw::lab::{InScenario, Setting};
use thunderjaw::sim::{Replay, Run, Scenario};
use thunderjaw::{Duration, Occupancy, Point2, Time};
use thunderjaw_demos::{Demo, Play, PlannerRace, Program, Race, play};

const FILE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../scenarios/planner_race.toml");

fn race(seed: u64) -> Race {
    let scenario = InScenario::load(FILE).unwrap().scenario(&Setting::new(), seed).unwrap();
    let Program::PlannerRace(race) = scenario.program().unwrap() else { panic!() };
    race.start(&scenario, Run::new(scenario.clone()).unwrap()).unwrap()
}

#[test]
fn the_wall_is_in_the_log_and_the_log_runs_again() {
    let log = std::env::temp_dir().join(format!("race-{}.tjlog", std::process::id()));
    let verdict = play(Scenario::load(FILE).unwrap(), &Play { log: Some(log.clone()), ..Play::default() }).unwrap();
    assert!(verdict.passed(), "{verdict}");
    let mut replay = Replay::<_, f64>::open(BufReader::new(File::open(&log).unwrap())).unwrap();
    let mut wall = None;
    let mut notes = 0;
    while let Some(entry) = replay.step().unwrap() {
        notes += entry.notes.len();
        if let Some(solid) = entry.report.put.first() { assert!(wall.replace((*solid, entry.report.time)).is_none()) }
    }
    let (wall, time) = wall.unwrap();
    assert!(notes > 6 * 2 * 3);
    let place = Point2::from(wall.at.translation.xy());
    // Wherever a viewer jumps to, the wall is there from its own moment on, and not before.
    for (at, there) in [(3.0, true), (0.5, false), (0.995, false), (1.03, true), (30.0, true)] {
        replay.seek(Time::ZERO + Duration::from_secs(at)).unwrap();
        while replay.step().unwrap().unwrap().report.time < time.min(Time::ZERO + Duration::from_secs(at)) {}
        assert_eq!(!replay.world().is_free(&place), there, "at {at}, the wall fell at {time:?}");
    }
    assert_eq!(replay.rerun().unwrap(), None);
    std::fs::remove_file(log).unwrap();
}

#[test]
fn a_repair_opens_fewer_nodes_than_a_new_search() {
    let mut race = race(3);
    let opened = |race: &Race, name: &str| race.lanes.iter().find(|lane| lane.racer.to_string() == name).unwrap().plan().unwrap().stats.opened;
    race.step().unwrap();
    let first = opened(&race, "D* Lite");
    while race.run().simulation().clock().now() < Time::ZERO + Duration::from_secs(1.5) { race.step().unwrap(); }
    println!("D* Lite {first}, then {}; A* again {}", opened(&race, "D* Lite"), opened(&race, "A*"));
    assert!(opened(&race, "D* Lite") * 3 < opened(&race, "A*"));
    // Every node that was opened is there to be drawn.
    for lane in &race.lanes { assert!(lane.steps.len() as u64 >= lane.plan().unwrap().stats.opened.min(1), "{}", lane.racer) }
}

#[test]
fn settings_go_into_a_file_and_come_back() {
    let mut scenario = Scenario::<f64>::load(FILE).unwrap();
    scenario.set_program(&Program::PlannerRace(PlannerRace::default())).unwrap();
    let again = Scenario::from_toml(&scenario.to_toml().unwrap()).unwrap();
    assert_eq!(again, scenario);
    assert_eq!(again.program::<Program>().unwrap(), Program::PlannerRace(PlannerRace::default()));
    // A misspelt setting is told, with its name.
    scenario.program = "planner_race = { raduis = 0.3 }".parse().unwrap();
    let told = scenario.program::<Program>().unwrap_err().to_string();
    assert!(told.contains("raduis"), "{told}");
    // A run on its own does not mind the program.
    Run::new(scenario).unwrap();
}

/// What the viewer sees, over many offices.
#[test]
#[ignore]
fn table() {
    let count: u64 = std::env::var("RACES").map_or(24, |n| n.parse().unwrap());
    type Row = (u64, [Vec<[f64; 7]>; 2], f64, bool);
    let mut all: Vec<Row> = std::thread::scope(|threads| {
        let jobs: Vec<_> = (0..4).map(|worker| threads.spawn(move || (0..count).filter(|seed| seed % 4 == worker).map(|seed| {
            let mut race = race(seed);
            let mut look = |until: f64| {
                while race.run().simulation().clock().now() < Time::ZERO + Duration::from_secs(until) { race.step().unwrap(); }
                race.lanes.iter().map(|lane| {
                    let best = race.lanes.iter().filter_map(|lane| lane.drive()).fold(f64::INFINITY, f64::min);
                    lane.plan().map_or([f64::NAN; 7], |plan| [plan.stats.opened as f64, lane.seconds * 1e3, plan.length, lane.path.as_ref().unwrap().length(), lane.drive().unwrap(), lane.room.unwrap(), f64::from(lane.drive().unwrap() == best)])
                }).collect::<Vec<_>>()
            };
            let rows = [look(0.5), look(1.9)];
            while !race.run().done() && race.step().unwrap() {}
            let time = (race.run().simulation().clock().now() - Time::ZERO).as_secs();
            let verdict = race.run_mut().verdict().unwrap();
            if !verdict.passed() { println!("seed {seed}: {verdict}") }
            (seed, rows, time, verdict.passed())
        }).collect::<Vec<_>>())).collect();
        jobs.into_iter().flat_map(|job| job.join().unwrap()).collect()
    });
    all.sort_by_key(|row| row.0);
    let names = race(0).lanes.iter().map(|lane| lane.racer.to_string()).collect::<Vec<_>>();
    for (round, title) in ["first", "after the wall"].into_iter().enumerate() {
        println!("{title:15}   opened       ms   length  smoothed  drive s  clearance cm  quickest");
        for (lane, name) in names.iter().enumerate() {
            let column = |i: usize| all.iter().map(|row| row.1[round][lane][i]).filter(|v| v.is_finite()).collect::<Vec<f64>>();
            let mean = |i: usize| column(i).iter().sum::<f64>() / column(i).len() as f64;
            let median = |i: usize| { let mut list = column(i); list.sort_by(f64::total_cmp); list[list.len() / 2] };
            println!("{name:15} {:8.0} {:8.1} {:8.2} {:8.2} {:8.1} {:8.1} {:12}   ({} ways)", median(0), median(1), mean(2), mean(3), mean(4), mean(5) * 100.0, column(6).iter().sum::<f64>(), column(0).len());
        }
    }
    println!("{} of {} pass", all.iter().filter(|row| row.3).count(), all.len());
}
