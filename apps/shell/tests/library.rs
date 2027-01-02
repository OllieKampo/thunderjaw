//! What can be opened, from folders that the tests make.

use std::fs;
use std::path::{Path, PathBuf};

use thunderjaw_core::{ClockCommand, Command, Duration};
use thunderjaw_shell::{Ending, File, Library, List, Live, State};
use thunderjaw_sim::Scenario;

/// An empty folder of this test's own.
fn folder(name: &str) -> PathBuf {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR"))
        .join("library")
        .join(name);
    _ = fs::remove_dir_all(&folder);
    fs::create_dir_all(&folder).unwrap();
    folder
}

fn file(list: List, name: &str) -> File {
    let name = name.to_owned();
    File { list, name }
}

/// Plays this much of it.
fn play(live: &mut Live, by: Duration) -> State {
    let order = ClockCommand::Advance(by);
    live.tell(&Command::Clock(order)).unwrap();
    live.pass(Duration::ZERO);
    live.frame(1).values.state
}

fn play_all(live: &mut Live) -> State {
    play(live, live.run().scenario().duration)
}

/// A scenario of the repository.
fn example(name: &str) -> PathBuf {
    let folder = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios");
    folder.join(name)
}

#[test]
fn every_example_is_listed_opens_and_passes() {
    let library = Library::new(folder("examples"));
    let lists = library.lists(None);
    let rows: Vec<_> = (lists.examples.iter())
        .map(|listed| (&*listed.name, &listed.robots[..], listed.length))
        .collect();
    let [wheels, car, omni] = [
        "Differential drive",
        "Ackermann steering",
        "Omnidirectional",
    ];
    assert_eq!(
        rows,
        [
            ("route.toml", &[wheels][..], 16.0),
            ("everything.toml", &[wheels, car, omni], 12.0),
            ("late_lidar.toml", &[wheels], 18.0),
            ("parking.toml", &[car], 18.0),
        ]
    );
    for listed in &lists.examples {
        assert_eq!(listed.refused, None);
        assert!(listed.shows.is_some(), "{listed:?}");
        let mut live = library.open(&file(List::Examples, &listed.name)).unwrap();
        assert_eq!(format!("{}.toml", live.stage().name), listed.name);
        assert_eq!(play_all(&mut live), State::Passed, "{}", listed.name);
    }
    // Before the first choice and the first recording.
    assert_eq!((lists.folder, lists.recordings), (None, vec![]));
    assert_eq!((lists.recent, lists.problem), (vec![], None));
}

#[test]
fn a_folder_is_listed_with_each_mistake_as_the_runner_tells_it() {
    let (mine, place) = (folder("mine"), folder("mine-place"));
    let wrong = "format = 1\nseed = 2\nduraton = 3.0\n";
    fs::write(mine.join("b_wrong.toml"), wrong).unwrap();
    let inside = "format = 1\n[[script]]\ntime = 0.0\nrobot = \"x\"\norder = \"stop\"\n";
    fs::write(mine.join("c_no_robot.TOML"), inside).unwrap();
    fs::write(mine.join("a_empty.toml"), "# Nothing.\nformat = 1\n").unwrap();
    fs::write(mine.join("d_no_text.toml"), b"\xff\xfe\x00").unwrap();
    fs::write(mine.join("notes.txt"), wrong).unwrap();
    fs::create_dir(mine.join("deeper.toml")).unwrap();

    let mut library = Library::new(place);
    library.choose(mine.clone());
    let listed = library.lists(None).folder.unwrap();
    assert_eq!(
        (listed.path, listed.problem),
        (mine.display().to_string(), None)
    );
    let rows: Vec<_> = (listed.files.iter())
        .map(|listed| {
            (
                &*listed.name,
                listed.shows.as_deref(),
                listed.refused.as_deref(),
            )
        })
        .collect();
    assert_eq!(rows.len(), 4);
    assert_eq!(rows[0], ("a_empty.toml", Some("Nothing"), None));
    let no_robot = "script entry 1: there is no robot `x`, and no other one either";
    assert_eq!(rows[2], ("c_no_robot.TOML", None, Some(no_robot)));
    assert!(rows[3].2.is_some());

    // The first line of what the runner says, and then all of it.
    let runner = Scenario::<f64>::from_toml(wrong).unwrap_err().to_string();
    let (first, _) = runner.split_once('\n').unwrap();
    assert!(first.starts_with("line 3, column 1: unknown field `duraton`"));
    assert_eq!(rows[1], ("b_wrong.toml", None, Some(first)));
    let all = library.open(&file(List::Folder, "b_wrong.toml")).err();
    let path = mine.join("b_wrong.toml").display().to_string();
    assert_eq!(all.unwrap(), format!("{path}: {runner}"));
}

#[test]
fn the_window_reaches_no_file_that_is_in_no_list() {
    let (mine, place) = (folder("reach"), folder("reach-place"));
    let text = "format = 1\n";
    fs::write(mine.join("in.toml"), text).unwrap();
    fs::write(mine.parent().unwrap().join("out.toml"), text).unwrap();
    fs::write(mine.join("out.txt"), text).unwrap();
    let mut library = Library::new(place);
    let refused = |library: &Library, list, name: &str| {
        library.open(&file(list, name)).err().unwrap_or_default()
    };
    let none = "no folder is chosen yet";
    assert_eq!(refused(&library, List::Folder, "in.toml"), none);
    library.choose(mine.clone());
    assert!(library.open(&file(List::Folder, "in.toml")).is_ok());
    let whole = mine.join("in.toml").display().to_string();
    for (list, name) in [
        (List::Folder, "../out.toml"),
        (List::Folder, "out.txt"),
        (List::Folder, &*whole),
        (List::Examples, "in.toml"),
        (List::Recent, &*whole),
    ] {
        let why = format!("{name} is no longer there");
        assert_eq!(refused(&library, list, name), why);
    }
}

#[test]
fn recordings_are_listed_with_how_they_ended() {
    let place = folder("recordings");
    let recordings = place.join("recordings");
    fs::create_dir(&recordings).unwrap();
    let route = Scenario::load(example("route.toml")).unwrap();
    let record = |name: &str, scenario: &Scenario| {
        let mut live = Live::new(name, scenario.clone()).unwrap();
        let path = live.keep(&recordings).unwrap();
        (live, path)
    };
    let (mut passed, whole) = record("passed", &route);
    play_all(&mut passed);
    let mut fails = route.clone();
    fails.script.truncate(1);
    play_all(&mut record("failed", &fails).0);
    let mut over = route.clone();
    over.pass.clear();
    play_all(&mut record("over", &over).0);
    let part = Duration::from_millis(2_468);
    let (mut stopped, _) = record("stopped", &route);
    play(&mut stopped, part);
    stopped.end();
    let (mut open, path) = record("open", &route);
    play(&mut open, part);
    let bytes = fs::read(whole).unwrap();
    fs::write(
        recordings.join("cut_off-1.tjlog"),
        &bytes[..bytes.len() / 2],
    )
    .unwrap();
    fs::write(recordings.join("no_log-1.tjlog"), "this is no log").unwrap();

    let mut library = Library::new(place);
    let lists = library.lists(Some(&path));
    assert_eq!(lists.problem, None);
    let found = |name: &str| {
        let name = format!("{name}-1.tjlog");
        let mut all = lists.recordings.iter();
        let found = all.find(|recorded| recorded.name == name).unwrap();
        assert!(found.at.is_some());
        (found.is, found.length, found.why.as_deref())
    };
    assert_eq!(found("passed"), (Ending::Passed, 16.0, None));
    assert_eq!(found("over"), (Ending::Over, 16.0, None));
    assert_eq!(found("stopped"), (Ending::Stopped, 2.468, None));
    // The log is written once a second.
    assert_eq!(found("open"), (Ending::Open, 2.0, None));
    let (is, length, why) = found("failed");
    assert_eq!((is, length), (Ending::Failed, 16.0));
    assert!(why.unwrap().starts_with("gets there: "), "{why:?}");
    let (is, length, _) = found("cut_off");
    assert_eq!(is, Ending::CutOff);
    assert!((2.0..14.0).contains(&length), "{length}");
    let (is, _, why) = found("no_log");
    assert_eq!(is, Ending::Refused);
    assert!(why.is_some_and(|why| !why.is_empty()));

    // Its scenario can be played, also of one that was cut off.
    for name in ["passed-1.tjlog", "cut_off-1.tjlog"] {
        let mut live = library.open(&file(List::Recordings, name)).unwrap();
        assert_eq!(play_all(&mut live), State::Passed);
    }
    let refused = library
        .open(&file(List::Recordings, "no_log-1.tjlog"))
        .err();
    assert!(refused.unwrap().contains("no_log-1.tjlog: "));

    library.note(&file(List::Recordings, "passed-1.tjlog"), 1);
    library.note(&file(List::Examples, "route.toml"), 2);
    let recent = library.lists(None).recent;
    let are: Vec<_> = recent.iter().map(|recent| recent.is_recording).collect();
    assert_eq!(are, [false, true]);
}

#[test]
fn the_newest_recording_is_first() {
    let place = folder("newest");
    let recordings = place.join("recordings");
    fs::create_dir(&recordings).unwrap();
    for (name, second) in [("a", 20), ("b", 40), ("c", 30)] {
        let file = fs::File::create(recordings.join(format!("{name}.tjlog"))).unwrap();
        let at = std::time::UNIX_EPOCH + std::time::Duration::from_secs(second);
        file.set_modified(at).unwrap();
    }
    let lists = Library::new(place).lists(None);
    let names: Vec<_> = (lists.recordings.iter())
        .map(|recorded| (&*recorded.name, recorded.at))
        .collect();
    let first = [
        ("b.tjlog", Some(40_000)),
        ("c.tjlog", Some(30_000)),
        ("a.tjlog", Some(20_000)),
    ];
    assert_eq!(names, first);
}

#[test]
fn the_folder_and_the_recent_files_are_there_at_the_next_start() {
    let (mine, place) = (folder("again"), folder("again-place"));
    let names = ["a.toml", "b.toml", "c.toml"];
    for name in names {
        fs::write(mine.join(name), "format = 1\n").unwrap();
    }
    let mut library = Library::new(place.clone());
    library.choose(mine.clone());
    library.note(&file(List::Examples, "parking.toml"), 10);
    library.note(&file(List::Examples, "route.toml"), 20);
    for (name, now) in names.into_iter().zip([30, 40, 50]) {
        library.note(&file(List::Folder, name), now);
    }
    library.note_path(&mine.join("a.toml"), 60);
    // One that is in no list was not opened.
    library.note(&file(List::Folder, "d.toml"), 70);

    let library = Library::new(place.clone());
    let lists = library.lists(None);
    assert_eq!(lists.problem, None);
    assert_eq!(lists.folder.as_ref().unwrap().files.len(), 3);
    let recent: Vec<_> = (lists.recent.iter())
        .map(|recent| (&*recent.name, recent.at))
        .collect();
    let all = [
        ("a.toml", 60),
        ("c.toml", 50),
        ("b.toml", 40),
        ("route.toml", 20),
        ("parking.toml", 10),
    ];
    assert_eq!(recent, all);
    for recent in &lists.recent {
        assert!(library.open(&file(List::Recent, &recent.path)).is_ok());
    }

    // The folder and a file in it are gone, and the rest is as it was.
    fs::remove_dir_all(&mine).unwrap();
    let lists = library.lists(None);
    let gone = lists.folder.unwrap();
    assert_eq!(gone.path, mine.display().to_string());
    assert!(gone.files.is_empty() && gone.problem.is_some());
    assert_eq!(lists.recent.len(), 5);
    let refused = library.open(&file(List::Recent, &lists.recent[0].path));
    assert!(refused.is_err_and(|why| why.contains("a.toml")));

    // A sixth takes the place of the oldest.
    let mut library = Library::new(place.clone());
    library.note(&file(List::Examples, "everything.toml"), 80);
    let recent = library.lists(None).recent;
    assert_eq!((recent.len(), &*recent[4].name), (5, "route.toml"));

    // What it can't read it says, and goes on without.
    fs::write(place.join("library.json"), "{").unwrap();
    let mut library = Library::new(place.clone());
    let lists = library.lists(None);
    assert_eq!((lists.folder, lists.recent), (None, vec![]));
    assert!(lists.problem.unwrap().contains("library.json"));
    library.choose(place.clone());
    assert_eq!(library.lists(None).problem, None);
    assert!(Library::new(place).lists(None).folder.is_some());
}

/// Whoever opens 500 files at once waits for less than half a second.
#[test]
#[ignore = "it measures"]
fn how_long_500_files_take() {
    let (mine, place) = (folder("many"), folder("many-place"));
    for number in 0..250 {
        for name in ["route", "everything"] {
            let copy = mine.join(format!("{name}_{number}.toml"));
            fs::copy(example(&format!("{name}.toml")), copy).unwrap();
        }
    }
    let mut library = Library::new(place);
    library.choose(mine);
    let began = std::time::Instant::now();
    let lists = library.lists(None);
    println!(
        "{} files in {:?}",
        lists.folder.unwrap().files.len(),
        began.elapsed()
    );
}
