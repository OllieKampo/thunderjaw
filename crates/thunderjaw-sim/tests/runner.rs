//! The program `thunderjaw-run`, started as a person or a script starts it.
#![cfg(not(target_family = "wasm"))]

mod common;

use common::Shared;
use common::played::{a_crash, open, parts};
use std::ffi::OsStr;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use thunderjaw_core::Float;
use thunderjaw_sim::{Keep, Run, Scenario};

const ROUTE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios/route.toml");

/// An empty folder for one test.
fn folder(name: &str) -> PathBuf {
    let folder = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    _ = fs::remove_dir_all(&folder);
    fs::create_dir_all(&folder).expect("there is room");
    folder
}

/// The exit code, and what it says to those who listen and of its troubles.
fn start<W: AsRef<OsStr>>(words: impl IntoIterator<Item = W>) -> (i32, String, String) {
    let mut program = Command::new(env!("CARGO_BIN_EXE_thunderjaw-run"));
    let ended = program.args(words).output().expect("it was built");
    let text = |bytes: Vec<u8>| String::from_utf8(bytes).expect("it is text");
    let code = ended.status.code().expect("nobody stopped it");
    (code, text(ended.stdout), text(ended.stderr))
}

/// What it says when all is well or something is not, and the exit code.
fn answer(words: &[&str]) -> (i32, String) {
    let (code, said, trouble) = start(words);
    assert_eq!(trouble, "", "{words:?}");
    (code, said)
}

/// What it says of why it cannot do that.
fn trouble(words: &[&str]) -> String {
    let (code, said, trouble) = start(words);
    assert_eq!((code, said.as_str()), (2, ""), "{words:?}: {trouble}");
    let trouble = trouble.strip_prefix("thunderjaw-run: ");
    let trouble = trouble.expect("it says who speaks").trim_end();
    assert!(!trouble.contains('\n'), "{trouble}");
    trouble.to_owned()
}

fn text(path: &Path) -> &str {
    path.to_str().expect("the path is plain")
}

/// The log of the same run in a program of one's own.
fn by_hand<T: Float>(
    path: &Path,
    change: impl FnOnce(&mut Scenario<T>),
    has_faults: bool,
) -> Vec<u8> {
    let mut scenario = Scenario::load(path).expect("it is a scenario");
    change(&mut scenario);
    let taken = Shared::default();
    let mut run = Run::new(scenario).expect("it makes sense");
    run.record(taken.clone(), Keep::default())
        .expect("there is room");
    run.switch_faults(has_faults);
    run.finish().expect("nothing goes wrong");
    drop(run);
    taken.taken()
}

#[test]
fn the_route_passes_and_its_log_runs_again() {
    let log = folder("route").join("route.tjlog");
    let (code, said) = answer(&[ROUTE, "--log", text(&log)]);
    let lines: Vec<_> = said.lines().collect();
    assert_eq!((code, lines.len()), (0, 2), "{said}");
    assert!(lines[0].starts_with("pass  gets there: 0.000"), "{said}");
    assert!(
        lines[1].starts_with("pass  touches nothing: 0 at 16 s"),
        "{said}"
    );

    let same = "the runs are the same, up to their end at 16 s\n".to_owned();
    assert_eq!(answer(&["--again", text(&log)]), (0, same.clone()));
    assert_eq!(answer(&["--compare", text(&log), text(&log)]), (0, same));
}

#[test]
fn a_scenario_that_is_not_met_ends_with_1() {
    let folder = folder("not met");
    let scenario = folder.join("crash.toml");
    a_crash::<f64>().save(&scenario).expect("there is room");
    let (code, said) = answer(&[text(&scenario)]);
    let wanted = "FAIL  stands still: 1 at 2.5 s, which is 1 too far\n\
                  FAIL  is right: never measured\n";
    assert_eq!((code, said.as_str()), (1, wanted));

    fs::write(&scenario, "format = 1\nduration = 0.1\n").expect("there is room");
    let (code, said) = answer(&[text(&scenario)]);
    assert_eq!(
        (code, said.as_str()),
        (1, "nothing was checked, so it did not pass\n")
    );
}

#[test]
fn it_writes_the_log_that_any_other_program_writes() {
    let folder = folder("same log");
    let (scenario, log) = (folder.join("crash.toml"), folder.join("a log.tjlog"));
    a_crash::<f64>().save(&scenario).expect("there is room");
    let wrote = |words: &[&str]| {
        let all = [&[text(&scenario), "--log", text(&log)], words].concat();
        assert_eq!(answer(&all).0, 1);
        fs::read(&log).expect("it was written")
    };
    let seed = |scenario: &mut Scenario<f64>| scenario.seed = 77;
    // Each goes over the one before.
    assert!(wrote(&[]) == by_hand::<f64>(&scenario, |_| (), true));
    assert!(wrote(&["--seed", "77"]) == by_hand(&scenario, seed, true));
    assert!(wrote(&["--f32", "--no-faults"]) == by_hand::<f32>(&scenario, |_| (), false));
    assert!(wrote(&["--no-faults"]) == by_hand::<f64>(&scenario, |_| (), false));
    // Its words come in any order.
    let (code, ..) = start(["--seed", "77", "--log", text(&log), text(&scenario)]);
    assert_eq!(code, 1);
    assert!(fs::read(&log).expect("it was written") == by_hand(&scenario, seed, true));
}

#[test]
fn it_writes_over_no_file_that_is_no_log() {
    let folder = folder("not over");
    let (scenario, notes) = (folder.join("crash.toml"), folder.join("notes"));
    a_crash::<f64>().save(&scenario).expect("there is room");
    fs::write(&notes, "TJL").expect("there is room");
    for other in [&scenario, &notes] {
        let before = fs::read(other).expect("it is there");
        let told = trouble(&[text(&scenario), "--log", text(other)]);
        let wanted = "it is there already and is no log, so it stays as it is";
        assert_eq!(told, format!("{}: {wanted}", other.display()));
        assert!(fs::read(other).expect("it is there") == before);
    }
    // There is nothing to lose in an empty one.
    fs::write(&notes, "").expect("there is room");
    assert_eq!(answer(&[text(&scenario), "--log", text(&notes)]).0, 1);
    // An older log stays too if the scenario is none.
    let before = fs::read(&notes).expect("it is there");
    assert!(before.starts_with(b"TJLOG"));
    fs::write(&scenario, "format = 1\nspeed = 3\n").expect("there is room");
    let (code, _, told) = start([text(&scenario), "--log", text(&notes)]);
    assert!(code == 2 && told.contains("line 2"), "{told}");
    fs::write(&scenario, "format = 1\nduration = 0.0\n").expect("there is room");
    let told = trouble(&[text(&scenario), "--log", text(&notes)]);
    assert_eq!(
        told,
        format!("{}: a run takes some time, and not 0 s", scenario.display())
    );
    assert!(fs::read(&notes).expect("it is there") == before);
}

#[test]
fn two_logs_are_told_apart() {
    let folder = folder("apart");
    let save = |name: &str, log: &[u8]| {
        let path = folder.join(name);
        fs::write(&path, log).expect("there is room");
        text(&path).to_owned()
    };
    let scenario = folder.join("crash.toml");
    a_crash::<f64>().save(&scenario).expect("there is room");
    let whole = by_hand::<f64>(&scenario, |_| (), true);
    let (_, blocks, _) = parts(&whole);
    let first = save("first", &whole);
    let cut = save("cut", &whole[..blocks[2].end]);
    let same = "the runs are the same up to 2 s, where a log was cut off\n".to_owned();
    assert_eq!(answer(&["--again", &cut]), (1, same.clone()));
    assert_eq!(answer(&["--compare", &cut, &first]), (1, same.clone()));
    assert_eq!(answer(&["--compare", &first, &cut]), (1, same));

    let other = save(
        "other",
        &by_hand::<f64>(&scenario, |other| other.seed = 5, true),
    );
    let (code, said) = answer(&["--compare", &other, &first]);
    assert!(
        code == 1 && said.starts_with("the runs part at 0.25 s: "),
        "{said}"
    );

    // Of two with other numbers it is the second that does not fit.
    let single = save("single", &by_hand::<f32>(&scenario, |_| (), true));
    assert_eq!(answer(&["--again", &single]).0, 0);
    assert_eq!(answer(&["--compare", &single, &single]).0, 0);
    for (one, two, has, asked) in [
        (&first, &single, "f32", "f64"),
        (&single, &first, "f64", "f32"),
    ] {
        let told = trouble(&["--compare", one, two]);
        let wanted = "the numbers in the log are";
        assert_eq!(
            told,
            format!("{two}: {wanted} {has}, and it was to be read as {asked}")
        );
    }

    // A damaged one is told by its name.
    let mut damaged = whole.clone();
    damaged[blocks[2].start + 40] ^= 1;
    let damaged = save("damaged", &damaged);
    let wanted = format!("{damaged}: the log was damaged in the part that begins at 1 s");
    assert_eq!(trouble(&["--again", &damaged]), wanted);
    assert_eq!(trouble(&["--compare", &damaged, &first]), wanted);
    assert_eq!(trouble(&["--compare", &first, &damaged]), wanted);
    let wanted = format!("{ROUTE}: this is no log, for it does not begin as one");
    assert_eq!(trouble(&["--again", ROUTE]), wanted);
    assert_eq!(trouble(&["--compare", &first, ROUTE]), wanted);
}

#[test]
fn words_that_make_no_sense_are_refused() {
    for (words, wanted) in [
        (
            &[][..],
            "it plays one scenario, and was given 0; see --help",
        ),
        (
            &["a", "b"],
            "it plays one scenario, and was given 2; see --help",
        ),
        (
            &["--sed", "3", "a"],
            "--sed is nothing it knows; --help lists what is",
        ),
        (&["a", "--seed"], "--seed needs one more word"),
        (&["a", "--log"], "--log needs one more word"),
        (
            &["a", "--seed", "-3"],
            "-3 is no seed: it takes a whole number from 0 on",
        ),
        (
            &["a", "--seed", "1.5"],
            "1.5 is no seed: it takes a whole number from 0 on",
        ),
        (&["--again"], "--again takes one log, and was given 0"),
        (
            &["--again", "a", "b"],
            "--again takes one log, and was given 2",
        ),
        (
            &["--compare", "a"],
            "--compare takes two logs, and was given 1",
        ),
        (
            &["--compare", "a", "b", "c"],
            "--compare takes two logs, and was given 3",
        ),
        (
            &["--compare", "--again", "a"],
            "it is --again or --compare, and not both",
        ),
        (
            &["--again", "a", "--seed", "3"],
            "--seed is for playing a scenario, and not for a log",
        ),
        (
            &["--no-faults", "--compare", "a", "b"],
            "--no-faults is for playing a scenario, and not for a log",
        ),
    ] {
        assert_eq!(trouble(words), wanted);
    }
    for words in [
        &["none.toml"][..],
        &["--again", "none.toml"],
        &["--compare", "none.toml", ROUTE],
    ] {
        let told = trouble(words);
        assert!(told.starts_with("none.toml: "), "{told}");
    }
    let (code, said) = answer(&["--help"]);
    assert!(
        code == 0 && said.contains("--compare <log> <log>"),
        "{said}"
    );
    let version = concat!("thunderjaw-run ", env!("CARGO_PKG_VERSION"), "\n");
    assert_eq!(answer(&["--version"]), (0, version.to_owned()));
}

/// A device that is always full.
#[test]
#[cfg(target_os = "linux")]
fn a_disk_that_is_full_ends_with_2() {
    let told = trouble(&[ROUTE, "--log", "/dev/full"]);
    assert!(
        told.starts_with("/dev/full: the log cannot be written: "),
        "{told}"
    );
    // And one that takes everything is no file that could be lost.
    assert_eq!(answer(&[ROUTE, "--log", "/dev/null"]).0, 0);
}

#[test]
fn what_it_wrote_opens_as_a_log() {
    let log = folder("opens").join("route.tjlog");
    assert_eq!(answer(&[ROUTE, "--log", text(&log), "--f32"]).0, 0);
    let log = open::<f32>(&fs::read(&log).expect("it was written")).expect("it is a log");
    assert!(log.verdict().expect("it is over").passed());
    let scenario = Scenario::load(Path::new(ROUTE)).expect("it is a scenario");
    assert_eq!(log.header().scenario.as_ref(), Some(&scenario));
}
