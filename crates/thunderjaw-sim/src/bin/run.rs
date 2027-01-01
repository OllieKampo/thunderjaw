//! `thunderjaw-run` plays a scenario without a window, as fast as the computer
//! can, and answers with its exit code whether it passed. Say `--help` for
//! what it takes.

use std::ffi::OsString;
use std::fs::File;
use std::io::{self, Read, Write};
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use thunderjaw_core::Float;
use thunderjaw_sim::{Error, Keep, Replay, Run, Scenario};

const HELP: &str = "\
Plays a scenario without a window, and says whether it passed.

thunderjaw-run <scenario> [--log <log>] [--seed <number>] [--no-faults] [--f32]
thunderjaw-run --again <log>
thunderjaw-run --compare <log> <log>

  --log <log>        write all of the run to this file, over an older log
  --seed <number>    draw the noise of the sensors from this seed, and not from
                     the one in the scenario
  --no-faults        switch off all faults that the scenario gives its sensors
  --f32              compute with numbers of 32 bits, where it has 64 otherwise
  --again <log>      run what is in a log again, and compare every step
  --compare <log> <log>
                     say where two logs first differ
  --help, --version

It ends with 0 if every pass condition is met, or the runs are the same. It
ends with 1 if one is not or there is none, or if the runs differ or a log was
cut off. It ends with 2 if it could not do what it was asked to.
";

/// What the program is asked to do.
enum Task {
    Play(Play),
    Again(PathBuf),
    Compare(PathBuf, PathBuf),
    Say(String),
}

struct Play {
    scenario: PathBuf,
    log: Option<PathBuf>,
    seed: Option<u64>,
    has_faults: bool,
    is_f32: bool,
}

/// The answer to what was asked, and a few lines about it.
type Answer = Result<(bool, String), String>;

fn main() -> ExitCode {
    let answer = read(std::env::args_os().skip(1)).and_then(|task| match task {
        Task::Play(play) if play.is_f32 => run::<f32>(&play),
        Task::Play(play) => run::<f64>(&play),
        Task::Again(log) if is_f32(&log) => again::<f32>(&log),
        Task::Again(log) => again::<f64>(&log),
        Task::Compare(one, other) if is_f32(&one) => compare::<f32>(&one, &other),
        Task::Compare(one, other) => compare::<f64>(&one, &other),
        Task::Say(text) => Ok((true, text)),
    });
    // If nobody listens, the exit code still tells.
    match answer {
        Ok((is_good, text)) => {
            _ = writeln!(io::stdout(), "{}", text.trim_end());
            ExitCode::from(u8::from(!is_good))
        }
        Err(text) => {
            _ = writeln!(io::stderr(), "thunderjaw-run: {text}");
            ExitCode::from(2)
        }
    }
}

/// Reads the words after the program's name.
fn read(mut words: impl Iterator<Item = OsString>) -> Result<Task, String> {
    let (mut again, mut compare, mut only_play) = (false, false, None);
    let mut files = Vec::new();
    let mut play = Play {
        scenario: PathBuf::new(),
        log: None,
        seed: None,
        has_faults: true,
        is_f32: false,
    };
    while let Some(word) = words.next() {
        let mut value = || (words.next()).ok_or(format!("{} needs one more word", word.display()));
        match word.to_str() {
            Some("--help" | "-h") => return Ok(Task::Say(HELP.to_owned())),
            Some("--version" | "-V") => {
                let version = env!("CARGO_PKG_VERSION");
                return Ok(Task::Say(format!("thunderjaw-run {version}")));
            }
            Some("--again") => again = true,
            Some("--compare") => compare = true,
            Some(option) if option.starts_with('-') => {
                match option {
                    "--log" => play.log = Some(value()?.into()),
                    "--seed" => {
                        let seed = value()?;
                        let number = seed.to_str().and_then(|seed| seed.parse().ok());
                        let is_none = || {
                            format!(
                                "{} is no seed: it takes a whole number from 0 on",
                                seed.display()
                            )
                        };
                        play.seed = Some(number.ok_or_else(is_none)?);
                    }
                    "--no-faults" => play.has_faults = false,
                    "--f32" => play.is_f32 = true,
                    _ => {
                        return Err(format!(
                            "{option} is nothing it knows; --help lists what is"
                        ));
                    }
                }
                only_play = Some(option.to_owned());
            }
            _ => files.push(PathBuf::from(&word)),
        }
    }
    if let (true, Some(option)) = (again || compare, only_play) {
        return Err(format!(
            "{option} is for playing a scenario, and not for a log"
        ));
    }
    let count = files.len();
    let mut files = files.into_iter();
    match (again, compare, files.next(), files.next(), files.next()) {
        (false, false, Some(scenario), None, None) => Ok(Task::Play(Play { scenario, ..play })),
        (true, false, Some(log), None, None) => Ok(Task::Again(log)),
        (false, true, Some(one), Some(other), None) => Ok(Task::Compare(one, other)),
        (true, true, ..) => Err("it is --again or --compare, and not both".to_owned()),
        (false, false, ..) => Err(format!(
            "it plays one scenario, and was given {count}; see --help"
        )),
        (true, false, ..) => Err(format!("--again takes one log, and was given {count}")),
        (false, true, ..) => Err(format!("--compare takes two logs, and was given {count}")),
    }
}

fn run<T: Float>(play: &Play) -> Answer {
    // This error has the path already.
    let mut scenario = Scenario::<T>::load(&play.scenario).map_err(|error| error.to_string())?;
    if let Some(seed) = play.seed {
        scenario.seed = seed;
    }
    let told = |error: Error| at(&play.scenario, &error);
    let mut run = Run::new(scenario).map_err(told)?;
    run.switch_faults(play.has_faults);
    let Some(log) = &play.log else {
        let verdict = run.finish().map_err(told)?;
        return Ok((verdict.passed(), verdict.to_string()));
    };
    // Now that the scenario is known to be one, an older log can go.
    let file = create(log).map_err(|error| at(log, &error))?;
    let told = |error: Error| match error {
        Error::LogNotWritten { .. } => at(log, &error),
        _ => told(error),
    };
    run.record(file, Keep::default()).map_err(told)?;
    let verdict = run.finish().map_err(told)?;
    run.close_log().map_err(told)?;
    Ok((verdict.passed(), verdict.to_string()))
}

/// A file for a log. What is there and is no log stays as it is.
fn create(path: &Path) -> io::Result<File> {
    let is_file = path.metadata().is_ok_and(|about| about.is_file());
    if is_file {
        // What a log of any version begins with.
        let (magic, mut start) = (b"TJLOG", Vec::new());
        File::open(path)?
            .take(magic.len() as u64)
            .read_to_end(&mut start)?;
        if !start.is_empty() && start != magic {
            let reason = "it is there already and is no log, so it stays as it is";
            return Err(io::Error::new(io::ErrorKind::AlreadyExists, reason));
        }
    }
    File::create(path)
}

fn again<T: Float>(path: &Path) -> Answer {
    let again = open::<T>(path)?.rerun().map_err(|error| at(path, &error))?;
    Ok((again.is_same(), again.to_string()))
}

fn compare<T: Float>(one: &Path, other: &Path) -> Answer {
    let (mut log, mut second) = (open::<T>(one)?, open::<T>(other)?);
    let compared = log.compare(&mut second).map_err(|error| match error {
        // It says of which one it is, and here that has a name.
        Error::In { error, .. } => at(other, &error),
        error => at(one, &error),
    })?;
    Ok((compared.is_same(), compared.to_string()))
}

fn open<T: Float>(path: &Path) -> Result<Replay<File, T>, String> {
    let file = File::open(path).map_err(|error| at(path, &error))?;
    Replay::open(file).map_err(|error| at(path, &error))
}

/// Whether the numbers in a log are `f32`. If something is wrong with it,
/// whoever opens it next hears of that.
fn is_f32(path: &Path) -> bool {
    let log = File::open(path).ok().map(Replay::<_, f64>::open);
    matches!(log, Some(Err(Error::OtherNumbers { .. })))
}

fn at(path: &Path, error: &impl std::fmt::Display) -> String {
    format!("{}: {error}", path.display())
}
