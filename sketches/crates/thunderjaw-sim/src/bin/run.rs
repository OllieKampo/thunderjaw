//! Runs one scenario as fast as it goes, and says whether it passed.
//!
//! ```text
//! thunderjaw-run route.toml [--log route.tjlog] [--seed 12] [--no-faults]
//! thunderjaw-run --again route.tjlog
//! ```
//!
//! It ends with 0 for a pass, 1 for a failure and 2 when it could not run.
use std::fs::File;
use std::io::{BufReader, BufWriter};
use std::process::ExitCode;
use thunderjaw_sim::{Error, Keep, Replay, Result, Run, Scenario};

fn main() -> ExitCode {
    match run(std::env::args().skip(1)) {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::from(1),
        Err(error) => {
            eprintln!("{error}");
            ExitCode::from(2)
        }
    }
}

fn run(mut words: impl Iterator<Item = String>) -> Result<bool> {
    let usage = || Error::Scenario("usage: thunderjaw-run <scenario.toml> [--log file] [--seed n] [--no-faults]".into());
    let first = words.next().ok_or_else(usage)?;
    if first == "--again" {
        let mut log = Replay::<_, f64>::open(BufReader::new(File::open(words.next().ok_or_else(usage)?)?))?;
        let difference = log.rerun()?;
        match difference {
            None => println!("the same run, step for step"),
            Some(found) => println!("differs from {:?} on: {:?}", found.time, found.what),
        }
        return Ok(difference.is_none());
    }

    let mut scenario = Scenario::<f64>::load(first)?;
    let (mut log, mut faults) = (None, true);
    while let Some(word) = words.next() {
        match &*word {
            "--log" => log = Some(words.next().ok_or_else(usage)?),
            "--seed" => scenario.seed = words.next().and_then(|n| n.parse().ok()).ok_or_else(usage)?,
            "--no-faults" => faults = false,
            _ => return Err(usage()),
        }
    }
    let mut run = Run::new(scenario)?;
    run.simulation_mut().switch_faults(faults);
    if let Some(log) = log {
        run.record(BufWriter::new(File::create(log)?), Keep::default())?;
    }
    let verdict = run.finish()?;
    print!("{verdict}");
    Ok(verdict.passed())
}
