use crate::{Error, Experiment, Limit, Objective, Result, Rule, Runner, Setting};
use std::ops::ControlFlow;
use std::process::ExitCode;

/// Tunes or checks something from the command line, or in CI. `open` makes an objective of the
/// file that is named there.
///
/// ```text
/// tune slowest.toml route.toml [--record slowest.jsonl] [--threads 4]
/// accept route.toml --at-most 3 --of 100 [--from 5000]
/// ```
///
/// It ends with 0 when it is done or the thing is accepted, 1 when it is not accepted, and 2 when
/// it could not run.
pub fn command_line<O: Objective>(words: &[&str], open: impl Fn(&str) -> Result<O>) -> ExitCode {
    let done = match words {
        ["tune", experiment, file, options @ ..] => open(file).and_then(|objective| tune(experiment, &objective, options)),
        ["accept", file, options @ ..] => open(file).and_then(|objective| accept(&objective, options)),
        _ => Err(Error::File("usage: tune <experiment> <scenario>, or accept <scenario> --at-most 3 --of 100".into())),
    };
    match done {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::from(1),
        Err(error) => {
            eprintln!("{error}");
            ExitCode::from(2)
        }
    }
}

fn option<T: std::str::FromStr>(options: &[&str], name: &str) -> Result<Option<T>> {
    let Some(at) = options.iter().position(|word| *word == name) else { return Ok(None) };
    let value = options.get(at + 1).and_then(|word| word.parse().ok());
    value.map(Some).ok_or_else(|| Error::File(format!("{name} needs a value")))
}

fn tune(experiment: &str, objective: &impl Objective, options: &[&str]) -> Result<bool> {
    let experiment = Experiment::load(experiment)?;
    let runner = Runner { threads: option(options, "--threads")?.unwrap_or(0), record: option(options, "--record")? };
    let results = runner.run_watched(&experiment, &experiment.search, objective, &mut |run| {
        if run.done % 1000 == 0 { eprintln!("{} of {} runs", run.done, run.budget) }
        ControlFlow::Continue(())
    })?;
    if experiment.goals.len() > 1 {
        for trial in results.front()? {
            let scores: Vec<_> = experiment.goals.iter().map(|goal| format!("{} {:.4}", goal.score, results.summary(trial, &goal.score).mean)).collect();
            println!("{}: {}", scores.join(", "), trial.setting);
        }
    } else if let Some(best) = results.best()? {
        println!("best: {}", best.setting);
        if let Some(gain) = results.gain()? { println!("{}: {gain}", experiment.goals[0].score) }
        for name in results.at_the_edge()? { println!("{name} is at the end of its range, and a better value may lie outside it") }
    }
    Ok(true)
}

fn accept(objective: &impl Objective, options: &[&str]) -> Result<bool> {
    let rule = Rule { at_most: option(options, "--at-most")?.unwrap_or(0), of: option(options, "--of")?.unwrap_or(100) };
    let runner = Runner { threads: option(options, "--threads")?.unwrap_or(0), record: None };
    let first = option(options, "--from")?.unwrap_or(0);
    let result = rule.check(&runner, objective, &Setting::new(), &[Limit::at_most("failures", 0.0)], first)?;
    for (seed, why) in &result.failures { println!("seed {seed}: {why}") }
    let (low, high) = result.chance();
    let word = if result.passed { "accepted" } else { "NOT accepted" };
    println!("{word}: {} failures in {} runs, so it fails {:.1}% to {:.1}% of the time", result.failures.len(), result.runs, 100.0 * low, 100.0 * high);
    Ok(result.passed)
}
