//! What is previewed, opened and saved, held to runs of the simulator alone.

use std::fs;
use std::path::{Path, PathBuf};

use thunderjaw_core::{
    Action, ClockCommand, Command, Duration, Rng, RobotId, Time, VelocityCommand,
};
use thunderjaw_shell::{Change, Driver, Feed, File, Library, List, Live, State, save_scenario};
use thunderjaw_sim::{Cue, Replay, Run, Scenario};

const STEP: Duration = Duration::from_millis(2);

/// An empty folder of this test's own.
fn folder(name: &str) -> PathBuf {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR"))
        .join("open")
        .join(name);
    _ = fs::remove_dir_all(&folder);
    fs::create_dir_all(&folder).unwrap();
    folder
}

fn example(name: &str) -> Live {
    let (list, name) = (List::Examples, name.to_owned());
    let library = Library::new(PathBuf::from("nowhere"));
    library.open(&File { list, name }).unwrap()
}

/// A feed that shows this, in an open window.
fn feed(mut live: Live) -> Feed {
    // It would come whenever it is found.
    live.wait_for_route();
    let mut feed = Feed::default();
    feed.show(Ok(live));
    feed.open();
    feed
}

fn advance(live: &mut Live, steps: i64) {
    let order = ClockCommand::Advance(STEP * steps);
    live.tell(&Command::Clock(order)).unwrap();
    live.pass(Duration::ZERO);
}

fn save(live: &Live, path: &Path) -> Result<PathBuf, String> {
    save_scenario(path, &live.as_file().unwrap())
}

fn steps(run: &Run) -> i64 {
    run.simulation().clock().steps()
}

#[test]
fn a_preview_has_what_the_world_view_has_at_first() {
    for name in ["route.toml", "everything.toml"] {
        let (mut preview, mut world) = (feed(example(name)), feed(example(name)));
        preview.wait(true);
        for _ in 0..2 {
            let shown = preview.pass(STEP * 50);
            assert!(shown.is_some());
            assert_eq!(shown, world.pass(Duration::ZERO), "{name}");
        }
    }
}

#[test]
fn a_run_without_the_window_ends_as_the_runner_s_does() {
    for name in ["route.toml", "everything.toml"] {
        let mut preview = feed(example(name));
        preview.wait(true);
        preview.play_to_end().unwrap();
        let mut slices = 1;
        while preview.catch_up(1_000) {
            slices += 1;
        }
        assert!(slices > 5, "{slices}");
        let live = preview.run().unwrap();
        let mut alone = Run::new(live.run().scenario().clone()).unwrap();
        alone.finish().unwrap();
        assert_eq!(steps(live.run()), steps(&alone));
        let prints = [live.run(), &alone].map(|run| run.simulation().fingerprint());
        assert_eq!(prints[0], prints[1], "{name}");
        assert_eq!(live.run().verdict(), alone.verdict());
        assert_eq!(live.frame(1).values.state, State::Passed);
    }
}

#[test]
fn another_run_in_its_place_stops_one_that_goes_to_its_end() {
    let folder = folder("stops");
    let mut feed = feed(example("route.toml"));
    feed.play_to_end().unwrap();
    assert!(feed.catch_up(100));
    feed.show(Ok(example("parking.toml")));
    assert!(!feed.catch_up(100));
    let live = feed.run().unwrap();
    assert_eq!((&*live.stage().name, steps(live.run())), ("parking", 0));

    // One that is recorded has all that the person saw.
    live.keep(&folder).unwrap();
    advance(live, 1_000);
    live.change(&Change::NextSeed).unwrap();
    assert!(feed.catch_up(10));
    feed.show(Ok(example("route.toml")));
    let mut ends = ["parking-1.tjlog", "parking-2.tjlog"].map(|name| {
        let log = fs::File::open(folder.join(name)).unwrap();
        let log = Replay::<_>::open(log).unwrap();
        assert!(!log.was_cut_off());
        log.ends() - Time::ZERO
    });
    ends.sort();
    assert_eq!(ends, [Duration::from_millis(2_000); 2]);
}

/// Somebody drives robots and sets things, and saves at any moment. The file
/// alone then gives the run up to there.
#[test]
fn a_saved_run_repeats_by_itself() {
    let folder = folder("save");
    for (name, seed) in [("route", 1), ("everything", 2), ("everything", 3)] {
        let mut random = Rng::new(seed);
        let text = fs::read_to_string(
            Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("../../scenarios/{name}.toml")),
        );
        let mut scenario = Scenario::<f64>::from_toml(&text.unwrap()).unwrap();
        // Orders that come between two steps, which act in the next.
        for (place, cue) in scenario.script.iter_mut().enumerate() {
            cue.time += Duration::from_nanos(700_000 * (place as i64 % 3));
        }
        let mut live = Live::new(name, scenario).unwrap();
        let count = live.run().scenario().robots.len() as u64;
        while !live.has_ended() {
            let robot = RobotId(random.below(count) as u16);
            let driver = live.stage().robots[usize::from(robot.0)].driver;
            match random.below(6) {
                0 => live.hand_over(robot, Driver::Person).unwrap(),
                1 => live.hand_over(robot, Driver::Script).unwrap(),
                2 if seed == 3 => live.change(&Change::NextSeed).unwrap(),
                _ if driver == Driver::Person => {
                    let mut speed = || random.uniform::<f64>() - 0.4;
                    let order = VelocityCommand {
                        forward: speed(),
                        turn: speed(),
                        ..VelocityCommand::default()
                    };
                    let action = Action::Velocity(order);
                    live.tell(&Command::Robot { robot, action }).unwrap();
                }
                _ => {}
            }
            while live.catch_up(1_000) {}
            // Often nothing goes by before the next of these.
            advance(&mut live, random.below(5) as i64 * 250);

            // Each of these plays all of it again.
            if random.below(20) > 0 && !live.has_ended() {
                continue;
            }
            let path = save(&live, &folder.join(format!("{name}.toml"))).unwrap();
            let mut alone = Run::new(Scenario::load(path).unwrap()).unwrap();
            while steps(&alone) < steps(live.run()) {
                alone.step().unwrap();
            }
            let prints = [live.run(), &alone].map(|run| run.simulation().fingerprint());
            assert_eq!(prints[0], prints[1], "{name} at {}", steps(&alone));
        }
    }
}

/// It acts in the step that begins after it, and so after the order by hand,
/// though its time is before the one of that.
#[test]
fn an_order_of_the_script_still_counts_for_more_in_a_saved_file() {
    let step = Duration::from_millis(2);
    let mut scenario = example("route.toml").run().scenario().clone();
    scenario.duration = step * 1_000;
    scenario.script.truncate(1);
    let first = scenario.script[0].clone();
    let time = step * 500 - Duration::from_nanos(700_000);
    let (robot, action) = (RobotId(0), first.order);
    scenario.script.push(Cue { time, ..first });

    let mut live = Live::new("between", scenario).unwrap();
    advance(&mut live, 250);
    live.hand_over(robot, Driver::Person).unwrap();
    while live.catch_up(1_000) {}
    live.tell(&Command::Robot { robot, action }).unwrap();
    advance(&mut live, 250);
    // That it is given back stops it, in the step in which the script's acts.
    live.hand_over(robot, Driver::Script).unwrap();
    while live.catch_up(1_000) {}
    advance(&mut live, 500);
    assert!(live.has_ended());
    let path = save(&live, &folder("between").join("saved.toml")).unwrap();
    let mut alone = Run::new(Scenario::load(path).unwrap()).unwrap();
    alone.finish().unwrap();
    let prints = [live.run(), &alone].map(|run| run.simulation().fingerprint());
    assert_eq!(prints[0], prints[1]);
}

#[test]
fn who_drives_as_it_is_saved_lets_go_of_the_keys() {
    let mut live = example("route.toml");
    advance(&mut live, 500);
    assert_eq!(&live.as_scenario(), live.run().scenario());
    live.hand_over(RobotId(0), Driver::Person).unwrap();
    while live.catch_up(1_000) {}
    advance(&mut live, 250);
    let forward = 0.3;
    let order = Action::Velocity(VelocityCommand {
        forward,
        ..VelocityCommand::default()
    });
    let robot = RobotId(0);
    live.tell(&Command::Robot {
        robot,
        action: order,
    })
    .unwrap();
    advance(&mut live, 250);
    let script = live.as_scenario().script;
    let lines: Vec<_> = (script.iter())
        .map(|cue| (cue.time.as_secs::<f64>(), &*cue.robot, cue.order))
        .collect();
    let all = [
        (1.0, "rover", Action::Stop),
        (1.5, "rover", order),
        (2.0, "rover", Action::Stop),
    ];
    // The first is the script's own, and those after 1 s are left out.
    assert_eq!((lines.len(), &lines[1..]), (4, &all[..]));

    // Once the run is over there is no step for it to stop in.
    advance(&mut live, 10_000);
    assert!(live.has_ended());
    assert_eq!(live.as_scenario().script.len(), 3);
}

#[test]
fn a_saved_file_says_where_it_is_from_and_is_written_over_no_other_unasked() {
    let folder = folder("names");
    let mut live = example("route.toml");
    let path = save(&live, &folder.join("mine.v2")).unwrap();
    assert_eq!(path, folder.join("mine.v2.toml"));
    let read = || fs::read_to_string(&path).unwrap();
    assert!(read().starts_with("# The same as `route`, saved in the app.\nformat = 1\n"));

    live.change(&Change::NextSeed).unwrap();
    // The person was asked about `mine.v2`, and not about this one.
    let refused = save(&live, &folder.join("mine.v2")).unwrap_err();
    assert!(
        refused.starts_with(&path.display().to_string()),
        "{refused}"
    );
    assert!(read().starts_with("# The same"));
    assert_eq!(save(&live, &path).unwrap(), path);
    let about = "# `route` as it was set and driven by hand in the app.\n";
    assert!(read().starts_with(about), "{}", read());
    assert_eq!(Live::open(&path).unwrap().stage().seed, "21");

    let nowhere = save(&live, &folder.join("no_folder/a.toml")).unwrap_err();
    assert!(nowhere.contains("a.toml: "), "{nowhere}");
}
