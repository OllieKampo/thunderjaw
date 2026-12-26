use crate::{Error, Experiment, Result, Results, Scores, Setting, Trial};
use serde::{Deserialize, Serialize};
use std::borrow::Cow;
use std::collections::BTreeMap;
use std::fs::{File, OpenOptions};
use std::io::{BufRead, BufReader, Seek, SeekFrom, Write};
use std::path::Path;

pub(crate) const FORMAT: u32 = 1;

/// The first line of a record. Every line after it is one run.
#[derive(Serialize, Deserialize)]
struct Header {
    lab: u32, // the format
    experiment: Experiment,
}

#[derive(Serialize, Deserialize)]
struct Line<'a> {
    trial: usize,
    seed: u64,
    setting: Cow<'a, Setting>,
    #[serde(flatten)]
    scores: Cow<'a, Scores>,
}

/// One line of JSON for each run, in the order the search asked for them. There are no clock
/// times in it, so two records of one experiment are the same file.
pub(crate) struct Record {
    file: File,
    found: BTreeMap<(Setting, u64), Scores>, // from before, and not used yet
}

impl Record {
    pub fn open(path: &Path, experiment: &Experiment) -> Result<Self> {
        let trouble = |error: std::io::Error| Error::File(format!("{}: {error}", path.display()));
        let mut file = OpenOptions::new().read(true).write(true).create(true).truncate(false).open(path).map_err(trouble)?;
        let mut found = BTreeMap::new();
        let (end, header) = read(path, &file, |line| {
            found.insert((line.setting.into_owned(), line.seed), line.scores.into_owned());
        })?;
        match header {
            Some(header) if header.experiment != *experiment => return Err(Error::OtherExperiment),
            Some(_) => {
                // A last line that was cut off goes.
                file.set_len(end).map_err(trouble)?;
                file.seek(SeekFrom::End(0)).map_err(trouble)?;
            }
            None => write(&mut file, &Header { lab: FORMAT, experiment: experiment.clone() })?,
        }
        Ok(Self { file, found })
    }

    pub fn take(&mut self, setting: &Setting, seed: u64) -> Option<Scores> { self.found.remove(&(setting.clone(), seed)) }

    pub fn add(&mut self, trial: usize, seed: u64, setting: &Setting, scores: &Scores) -> Result<()> {
        write(&mut self.file, &Line { trial, seed, setting: Cow::Borrowed(setting), scores: Cow::Borrowed(scores) })
    }
}

/// A whole line at once, so that a program that dies leaves at most one that is cut off.
fn write(file: &mut File, line: &impl Serialize) -> Result<()> {
    let mut text = serde_json::to_vec(line).map_err(|error| Error::File(error.to_string()))?;
    text.push(b'\n');
    file.write_all(&text).map_err(|error| Error::File(error.to_string()))
}

/// Goes through the whole lines, and gives where they end.
fn read(path: &Path, file: &File, mut each: impl FnMut(Line<'static>)) -> Result<(u64, Option<Header>)> {
    let bad = |number: usize, error: &dyn std::fmt::Display| Error::File(format!("{}, line {number}: {error}", path.display()));
    let (mut lines, mut text) = (BufReader::new(file), String::new());
    let (mut end, mut header) = (0, None);
    for number in 1.. {
        text.clear();
        let length = lines.read_line(&mut text).map_err(|error| bad(number, &error))?;
        if !text.ends_with('\n') {
            break;
        }
        if number == 1 {
            let first: Header = serde_json::from_str(&text).map_err(|error| bad(1, &error))?;
            if first.lab != FORMAT {
                return Err(bad(1, &format!("this lab reads format {FORMAT}, and the record has format {}", first.lab)));
            }
            header = Some(first);
        } else {
            each(serde_json::from_str(&text).map_err(|error| bad(number, &error))?);
        }
        end += length as u64;
    }
    Ok((end, header))
}

pub(crate) fn load(path: &Path) -> Result<Results> {
    let file = File::open(path).map_err(|error| Error::File(format!("{}: {error}", path.display())))?;
    let (mut trials, mut lines) = (Vec::<Trial>::new(), vec![]);
    let (_, header) = read(path, &file, |line| lines.push(line))?;
    let experiment = header.ok_or_else(|| Error::File(format!("{} is not a record", path.display())))?.experiment;
    for line in lines {
        let run = line.seed.wrapping_sub(experiment.seed_of(0)) as u32;
        // A trial's first line comes before those of every later trial.
        if line.trial >= trials.len() {
            trials.push(Trial { setting: line.setting.into_owned(), runs: BTreeMap::new() });
        }
        trials[line.trial].runs.insert(run, line.scores.into_owned());
    }
    Ok(Results { experiment, trials, stopped: false })
}
