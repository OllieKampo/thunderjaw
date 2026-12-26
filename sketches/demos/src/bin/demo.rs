//! Plays a headline demo without a screen, checks it on many seeds, or tunes it.
//!
//! ```text
//! thunderjaw-demo scenarios/errand.toml [--seed 12] [--faults] [--log errand.tjlog]
//! thunderjaw-demo accept scenarios/errand.toml --at-most 3 --of 100 [--from 5000] [--faults]
//! thunderjaw-demo tune handover.toml scenarios/errand.toml [--record handover.jsonl]
//! ```
//!
//! It ends with 0 for a pass, 1 for a failure and 2 when it could not run.
use std::process::ExitCode;
use thunderjaw::{lab::command_line, sim::Scenario};
use thunderjaw_demos::{Play, Result, Trials, play};

fn main() -> ExitCode {
    let words: Vec<String> = std::env::args().skip(1).collect();
    let mut words: Vec<&str> = words.iter().map(String::as_str).collect();
    let all = words.len();
    words.retain(|word| *word != "--faults");
    let faults = words.len() < all;
    if let ["tune" | "accept", ..] = words[..] { return command_line(&words, |file| Trials::load(file, faults)) }
    match one(&words, faults) {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::from(1),
        Err(error) => {
            eprintln!("{error}");
            ExitCode::from(2)
        }
    }
}

fn one(words: &[&str], faults: bool) -> Result<bool> {
    let [file, options @ ..] = words else { return Err("usage: thunderjaw-demo <scenario.toml> [--seed n] [--faults] [--log file]".into()) };
    let mut how = Play { faults, ..Play::default() };
    for option in options.chunks(2) {
        match option {
            ["--seed", seed] => how.seed = Some(seed.parse()?),
            ["--log", log] => how.log = Some(log.into()),
            _ => return Err(format!("{} is not an option, or it needs a value", option[0]).into()),
        }
    }
    let verdict = play(Scenario::load(file)?, &how)?;
    print!("{verdict}");
    Ok(verdict.passed())
}
