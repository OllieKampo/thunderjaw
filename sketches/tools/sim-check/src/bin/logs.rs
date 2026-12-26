//! How large logs are and what they cost, for the busy scenario.
use std::time::Instant;
use thunderjaw_core::Duration;
use thunderjaw_sim::*;
fn main() {
    let mut scenario = thunderjaw_sim_check::everything::<f64>();
    scenario.duration = Duration::from_millis(60_000);
    let time = |keep: Option<Keep>, scenario: &Scenario| {
        let path = std::env::temp_dir().join("show.tjlog");
        let mut run = Run::new(scenario.clone()).unwrap();
        if let Some(keep) = keep { run.record(std::io::BufWriter::new(std::fs::File::create(&path).unwrap()), keep).unwrap(); }
        let start = Instant::now();
        run.finish().unwrap();
        (start.elapsed().as_secs_f64(), keep.map_or(0, |_| std::fs::metadata(&path).unwrap().len()))
    };
    let small = Keep { truth_every: Duration::from_millis(1_000_000_000), readings: false };
    let mut plain = scenario.clone();
    plain.robots.truncate(1);
    plain.robots[0].sensors.retain(|s| ["wheels", "imu", "lidar"].contains(&&*s.name));
    plain.movers.clear(); plain.targets.clear();
    plain.script.retain(|cue| cue.robot == "rover");
    for (name, scenario) in [("everything", &scenario), ("a rover with wheels, imu, lidar", &plain)] {
        for (what, keep) in [("no log", None), ("smallest", Some(small)), ("usual", Some(Keep::default())), ("every truth", Some(Keep { truth_every: Duration::ZERO, readings: true }))] {
            let mut best = time(keep, scenario);
            for _ in 0..6 { let next = time(keep, scenario); if next.0 < best.0 { best = next } }
            println!("{name}, {what}: {:.3} s for 60 s, {:.2} MB a minute", best.0, best.1 as f64 / 1e6);
        }
    }
}
