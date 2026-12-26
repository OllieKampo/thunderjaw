//! Tunes or checks a scenario from the command line, or in CI: `thunderjaw-lab tune slowest.toml route.toml`,
//! or `thunderjaw-lab accept route.toml --at-most 3 --of 100`.
use std::process::ExitCode;
use thunderjaw_lab::{InScenario, command_line};

fn main() -> ExitCode {
    let words: Vec<String> = std::env::args().skip(1).collect();
    command_line(&words.iter().map(String::as_str).collect::<Vec<_>>(), |file| InScenario::load(file))
}
