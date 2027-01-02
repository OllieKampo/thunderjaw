//! A run that is watched, held to the same one of the runner.

use std::fs::{self, File};
use std::io::{Read, Write};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

use thunderjaw_core::{Action, ClockCommand, Command, Duration, Rng, RobotId};
use thunderjaw_shell::{Live, State};
use thunderjaw_sim::{Keep, Replay, Run, Scenario};

/// The gate's scenario.
fn route() -> Live {
    Live::open(&scenarios().join("route.toml")).unwrap()
}

fn scenarios() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios")
}

/// A folder of this test's own, which is not there yet.
fn folder(name: &str) -> PathBuf {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    _ = fs::remove_dir_all(&folder);
    folder
}

fn clock(command: ClockCommand) -> Command {
    Command::Clock(command)
}

/// The log that the runner writes of the gate's scenario.
fn from_the_runner() -> Vec<u8> {
    #[derive(Clone, Default)]
    struct InMemory(Arc<Mutex<Vec<u8>>>);
    impl Write for InMemory {
        fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
            self.0.lock().unwrap().write(bytes)
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }
    let log = InMemory::default();
    let scenario = Scenario::<f64>::load(scenarios().join("route.toml")).unwrap();
    let mut run = Run::new(scenario).unwrap();
    run.record(log.clone(), Keep::default()).unwrap();
    assert!(run.finish().unwrap().passed());
    run.close_log().unwrap();
    log.0.lock().unwrap().clone()
}

/// Lets real time pass until the run has ended, in slices of any length up to
/// half a second, as on a computer that now and then has other things to do.
fn watch(live: &mut Live, random: &mut Rng) {
    while !live.has_ended() {
        let share = random.uniform::<f64>();
        live.pass(Duration::from_secs(0.5 * share * share * share));
    }
}

#[test]
fn at_every_speed_it_leaves_the_log_of_the_runner() {
    let (wanted, mut random) = (from_the_runner(), Rng::new(1));
    for speed in Live::SPEEDS {
        let mut live = route();
        live.tell(&clock(ClockCommand::Speed(speed))).unwrap();
        watch(&mut live, &mut random);
        assert!(live.run().verdict().passed(), "at {speed}");
        assert!(live.tape().bytes() == wanted, "the log at {speed}");
    }
    // With the speed changed, paused and taken ahead on the way.
    let mut live = route();
    while !live.has_ended() {
        let command = match random.below(4) {
            0 => ClockCommand::Pause,
            1 => ClockCommand::Advance(Duration::from_millis(random.below(50) as i64)),
            2 => ClockCommand::Speed(Live::SPEEDS[random.below(7) as usize]),
            _ => ClockCommand::Resume,
        };
        live.tell(&clock(command)).unwrap();
        live.pass(Duration::from_millis(random.below(40) as i64));
    }
    assert!(live.tape().bytes() == wanted);
}

#[test]
fn time_passes_as_real_time_does_and_stands_still_at_the_end() {
    let mut live = route();
    for _ in 0..60 {
        live.pass(Duration::from_hz(60));
    }
    let frame = live.frame(1);
    assert_eq!(
        (frame.values.step, frame.values.state),
        (500, State::Running)
    );
    live.tell(&clock(ClockCommand::Advance(Duration::from_secs(60.0))))
        .unwrap();
    live.pass(Duration::ZERO);
    assert!(live.has_ended());
    let frame = live.frame(2);
    assert_eq!(
        (frame.values.step, frame.values.state),
        (8_000, State::Passed)
    );
    assert!(!live.changed());
    live.pass(Duration::from_secs(1.0));
    assert!(!live.changed(), "there is nothing after the end");
}

#[test]
fn it_can_be_started_again_at_any_moment() {
    let (wanted, mut random) = (from_the_runner(), Rng::new(2));
    let mut live = route();
    live.tell(&clock(ClockCommand::Speed(5.0))).unwrap();
    for _ in 0..5 {
        live.pass(Duration::from_millis(random.below(200) as i64));
        live.start_again().unwrap();
        assert_eq!(live.frame(1).values.step, 0);
    }
    live.pass(Duration::from_millis(100));
    assert_eq!(live.frame(2).values.step, 250, "it keeps its speed");
    watch(&mut live, &mut random);
    live.start_again().unwrap();
    assert!(!live.has_ended());
    watch(&mut live, &mut random);
    assert!(live.tape().bytes() == wanted);

    live.start_again().unwrap();
    live.tell(&clock(ClockCommand::Pause)).unwrap();
    live.start_again().unwrap();
    live.pass(Duration::from_secs(1.0));
    let frame = live.frame(3);
    assert_eq!(
        (frame.values.step, frame.values.state),
        (0, State::Paused),
        "it keeps the pause"
    );
}

#[test]
fn a_recording_has_the_whole_run_whenever_it_is_asked_for() {
    let (wanted, folder) = (from_the_runner(), folder("whole-run"));
    let end = clock(ClockCommand::Advance(Duration::from_secs(16.0)));
    for (number, before) in [(1, 0.0), (2, 7.3), (3, 16.0)] {
        let mut live = route();
        let ahead = ClockCommand::Advance(Duration::from_secs(before));
        live.tell(&clock(ahead)).unwrap();
        live.pass(Duration::ZERO);
        let path = live.keep(&folder).unwrap();
        assert_eq!(path, folder.join(format!("route-{number}.tjlog")));
        assert_eq!(live.keep(&folder).unwrap(), path, "it is kept once");
        live.tell(&end).unwrap();
        live.pass(Duration::ZERO);
        assert!(fs::read(path).unwrap() == wanted, "asked for at {before} s");
    }
    assert_eq!(fs::read_dir(folder).unwrap().count(), 3);
}

#[test]
fn a_recording_of_a_run_that_was_stopped_is_whole_as_far_as_it_goes() {
    let folder = folder("stopped");
    let mut live = route();
    let ahead = clock(ClockCommand::Advance(Duration::from_millis(5_500)));
    for stop in [
        |live: &mut Live| live.start_again().unwrap(),
        |live: &mut Live| live.close(),
    ] {
        live.tell(&ahead).unwrap();
        live.pass(Duration::ZERO);
        let path = live.keep(&folder).unwrap();
        stop(&mut live);
        let mut log = Replay::<_>::open(File::open(path).unwrap()).unwrap();
        assert!(!log.was_cut_off());
        assert_eq!(log.verdict(), None);
        assert_eq!(log.ends().as_nanos(), 5_500_000_000);
        assert!(log.rerun().unwrap().is_same());
    }
}

#[test]
fn a_folder_that_cannot_be_is_said_by_name() {
    let folder = folder("not-a-folder");
    fs::create_dir_all(folder.parent().unwrap()).unwrap();
    fs::write(&folder, "a file").unwrap();
    let mut live = route();
    let refused = live.keep(&folder).unwrap_err().to_string();
    assert!(refused.contains("not-a-folder"), "{refused}");
    assert_eq!(live.tape().kept_in(), None);
    let mut text = String::new();
    File::open(&folder)
        .unwrap()
        .read_to_string(&mut text)
        .unwrap();
    assert_eq!(text, "a file");
    fs::remove_file(folder).unwrap();
}

#[test]
fn what_is_wrong_with_a_file_is_told_with_its_path() {
    let folder = folder("wrong");
    fs::create_dir_all(&folder).unwrap();
    // The reason has the name of this one in it too.
    let path = folder.join("rover");
    let robot = "[[robots]]\nname = \"rover\"\nmodel = { diff_drive = {} }\n";
    let script = "[[script]]\ntime = 0.0\nrobot = \"rovr\"\norder = \"stop\"\n";
    for (text, why) in [
        (format!("format = 1\n{robot}{script}"), "`rovr`"),
        ("format = 1\nduraton = 3.0\n".to_owned(), "line 2"),
    ] {
        fs::write(&path, text).unwrap();
        let told = Live::open(&path).err().unwrap().to_string();
        let start = format!("{}: ", path.display());
        assert_eq!(told.matches(&start).count(), 1, "{told}");
        assert!(told.starts_with(&start) && told.contains(why), "{told}");
    }
    assert!(Live::built_in().is_ok());
}

#[test]
fn what_it_cannot_do_is_refused_and_changes_nothing() {
    let mut live = route();
    live.frame(1);
    let (robot, action) = (RobotId(0), Action::Stop);
    for (command, why) in [
        (
            clock(ClockCommand::Speed(0.0)),
            "number 1 of `speed` is 0, and must be above zero",
        ),
        (
            Command::Robot { robot, action },
            "the window cannot drive a robot yet",
        ),
    ] {
        assert_eq!(live.tell(&command).unwrap_err().to_string(), why);
        assert!(!live.changed());
    }
}

#[test]
fn a_step_that_fails_ends_the_run_and_says_why() {
    // So fast that the simulator does not look at all of its way.
    let scenario = Scenario::from_toml(
        r#"
        format = 1
        step = 1.0

        [[robots]]
        name = "bolt"
        model = { omni = { limits = { speed = 1e6, acceleration = 1e6 } } }

        [[script]]
        time = 2.0
        robot = "bolt"
        order = { velocity = { forward = 1e6 } }
        "#,
    )
    .unwrap();
    let mut live = Live::new("bolt", scenario).unwrap();
    live.pass(Duration::ZERO);
    let ahead = clock(ClockCommand::Advance(Duration::from_secs(9.0)));
    live.tell(&ahead).unwrap();
    live.pass(Duration::ZERO);
    assert!(live.has_ended());
    assert_eq!(live.frame(1).values.step, 2);
    let problem = live.problem().unwrap();
    assert!(
        problem.ends_with("this one was to go 1000000 m"),
        "{problem}"
    );
    live.start_again().unwrap();
    assert!(!live.has_ended());
    assert_eq!(live.problem(), None);
}
