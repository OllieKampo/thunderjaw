//! The scenarios and the recordings that the window can open.

use std::fs;
use std::io;
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

use crate::{Live, Written, fact, setting};
use serde::{Deserialize, Serialize};
use thunderjaw_sim::{Replay, Run, Scenario};

/// The examples, which are in the app itself, by their names in the
/// repository.
const EXAMPLES: [(&str, &str); 4] = [
    ("route.toml", include_str!("../../../scenarios/route.toml")),
    (
        "everything.toml",
        include_str!("../../../scenarios/everything.toml"),
    ),
    (
        "late_lidar.toml",
        include_str!("../../../scenarios/late_lidar.toml"),
    ),
    (
        "parking.toml",
        include_str!("../../../scenarios/parking.toml"),
    ),
];

/// What the name of a scenario's file ends with.
pub const SCENARIO: &str = "toml";
/// What the name of a recording ends with.
pub const RECORDING: &str = "tjlog";

/// Why some runs cannot be shown.
pub(crate) const WITHOUT_A_SCENARIO: &str = "a program made this run itself, without a scenario";

/// How many files that were opened last are remembered.
const RECENT: usize = 5;

/// The files that a person can open: the examples, those of one folder of
/// their own, the recordings, and those that they opened last.
///
/// Every list is read anew whenever it is [asked for](Self::lists). That takes
/// 0.1 ms for a file, and no list then shows what is no longer so.
pub struct Library {
    /// The app's own folder for data.
    place: PathBuf,
    kept: Kept,
    /// What could not be read or written of what is remembered.
    problem: Option<String>,
}

/// What is remembered from one start of the app to the next.
#[derive(Debug, Default, Serialize, Deserialize)]
#[serde(default)]
struct Kept {
    /// The folder that the person chose.
    folder: Option<PathBuf>,
    /// What was opened, the last one first.
    recent: Vec<Opened>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
struct Opened {
    what: Source,
    /// When, in milliseconds since 1970.
    at: u64,
}

/// Where a scenario is read from.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
enum Source {
    /// The example of this name.
    Example(String),
    /// A file with a scenario, or a recording.
    File(PathBuf),
}

/// A file as the window names it: by a list and its name in that. So the
/// window reaches no file that is in no list.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct File {
    /// The list.
    pub list: List,
    /// The name of the file, or its path in the list of [`Recent`] ones.
    pub name: String,
}

/// A list of files.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum List {
    /// The examples in the app.
    Examples,
    /// The folder that the person chose.
    Folder,
    /// The recordings.
    Recordings,
    /// What was opened last.
    Recent,
}

/// All lists, as the window gets them. `apps/ui/src/library.ts` has the same
/// fields.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Lists {
    /// The examples.
    pub examples: Vec<Listed>,
    /// The folder that the person chose, if they did.
    pub folder: Option<Folder>,
    /// The recordings, the newest first.
    pub recordings: Vec<Recorded>,
    /// What was opened last, the last one first.
    pub recent: Vec<Recent>,
    /// What went wrong with remembering the folder and the recent files, or
    /// with looking for the recordings.
    pub problem: Option<String>,
}

/// A folder of scenarios.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Folder {
    /// Where it is.
    pub path: String,
    /// The scenarios in it, by their names. Those in folders inside it are not
    /// looked for.
    pub files: Vec<Listed>,
    /// Why they can't be listed.
    pub problem: Option<String>,
}

/// A scenario in a list.
#[derive(Clone, Debug, Default, PartialEq, Serialize)]
pub struct Listed {
    /// The file's name.
    pub name: String,
    /// What moves each of its robots, in words.
    pub robots: Vec<&'static str>,
    /// How long it takes, in seconds.
    pub length: f64,
    /// What it shows: the first sentence of the comment at its top.
    pub shows: Option<String>,
    /// Why it can't be played, in one line. All the rest is empty then.
    pub refused: Option<String>,
}

/// A recording in the list.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Recorded {
    /// The file's name.
    pub name: String,
    /// When it was last written to, in milliseconds since 1970.
    pub at: Option<u64>,
    /// How far it goes, in seconds.
    pub length: f64,
    /// How its run ended.
    pub is: Ending,
    /// The first condition that was not met, or why it can't be read.
    pub why: Option<String>,
}

/// How a recording ends.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Ending {
    /// It is still written.
    Open,
    /// Every condition was met.
    Passed,
    /// One was not.
    Failed,
    /// Nothing was asked of it.
    Over,
    /// Somebody stopped it, so nothing was decided.
    Stopped,
    /// The end of the file is missing.
    CutOff,
    /// It can't be read.
    Refused,
}

/// A file that was opened lately.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Recent {
    /// Its path, or the name of an example. That names it in this list.
    pub path: String,
    /// The file's name.
    pub name: String,
    /// Whether it is a recording, and not a scenario.
    pub is_recording: bool,
    /// When it was opened, in milliseconds since 1970.
    pub at: u64,
}

impl Library {
    /// What is in this folder, which is the app's own for data.
    pub fn new(place: PathBuf) -> Self {
        let mut library = Self {
            place,
            kept: Kept::default(),
            problem: None,
        };
        match fs::read(library.memory()) {
            Ok(text) => match serde_json::from_slice(&text) {
                Ok(kept) => library.kept = kept,
                Err(error) => library.has_forgotten(&error),
            },
            // So it is at the first start.
            Err(error) if error.kind() == io::ErrorKind::NotFound => {}
            Err(error) => library.has_forgotten(&error),
        }
        library
    }

    fn has_forgotten(&mut self, error: &dyn std::fmt::Display) {
        let path = self.memory();
        self.problem = Some(format!(
            "your folder and the recent files are forgotten: {}: {error}",
            path.display()
        ));
    }

    /// The file that holds what is remembered.
    fn memory(&self) -> PathBuf {
        self.place.join("library.json")
    }

    /// The folder that holds the recordings.
    pub fn recordings(&self) -> PathBuf {
        self.place.join("recordings")
    }

    /// The folder that the person chose, if they did.
    pub fn folder(&self) -> Option<&Path> {
        self.kept.folder.as_deref()
    }

    /// Lists the scenarios in this folder from now on.
    pub fn choose(&mut self, folder: PathBuf) {
        self.kept.folder = Some(folder);
        self.remember();
    }

    /// Writes down what is remembered. If that fails, the lists say so.
    fn remember(&mut self) {
        let text = serde_json::to_vec_pretty(&self.kept).map_err(io::Error::from);
        let written = text.and_then(|text| {
            fs::create_dir_all(&self.place)?;
            // Whoever ends the app in the middle of this keeps the old one.
            let new = self.place.join("library.json.new");
            fs::write(&new, text)?;
            fs::rename(new, self.memory())
        });
        self.problem = written.err().map(|error| {
            let path = self.memory();
            format!(
                "your folder and the recent files can't be remembered: {}: {error}",
                path.display()
            )
        });
    }

    /// All lists as they are now. The recording at this path is one that is
    /// still written.
    pub fn lists(&self, open: Option<&Path>) -> Lists {
        let mut problem = self.problem.clone();
        let logs = files(&self.recordings(), RECORDING).unwrap_or_else(|error| {
            // There are none before the first.
            if error.kind() != io::ErrorKind::NotFound {
                problem.get_or_insert(about(&self.recordings(), &error));
            }
            Vec::new()
        });
        let mut recordings: Vec<_> = (logs.iter())
            .map(|path| Recorded::read(path, open == Some(path)))
            .collect();
        // Those of one moment stay by their names.
        recordings.sort_by_key(|recorded| std::cmp::Reverse(recorded.at));
        Lists {
            examples: EXAMPLES.map(|(name, text)| Listed::new(name, text)).into(),
            folder: self.folder().map(Folder::read),
            recordings,
            recent: self.kept.recent.iter().map(Recent::new).collect(),
            problem,
        }
    }

    /// The scenario of this file before its first step: of a recording, the
    /// one that it holds. What is wrong with it comes back as text.
    pub fn open(&self, file: &File) -> Result<Live, String> {
        self.find(file)?.open()
    }

    /// The same for a file in no list, such as one that the person picked in
    /// the system's own dialog.
    pub fn open_path(path: &Path) -> Result<Live, String> {
        Source::File(path.to_owned()).open()
    }

    /// The run in this recording, to be played back. `open` is the recording
    /// that is still written, if there is one.
    pub fn written(&self, file: &File, open: Option<&Path>) -> Result<Written, String> {
        match self.find(file)? {
            Source::File(path) => Ok(Written::in_file(&path, open == Some(&path))),
            Source::Example(name) => Err(format!("{name} is no recording")),
        }
    }

    /// Notes that this file was opened now, in milliseconds since 1970.
    pub fn note(&mut self, file: &File, now: u64) {
        if let Ok(what) = self.find(file) {
            self.note_source(what, now);
        }
    }

    /// The same for a file in no list.
    pub fn note_path(&mut self, path: &Path, now: u64) {
        // From another folder, the path that somebody typed names another file.
        let whole = std::path::absolute(path).unwrap_or_else(|_| path.to_owned());
        self.note_source(Source::File(whole), now);
    }

    fn note_source(&mut self, what: Source, now: u64) {
        let recent = &mut self.kept.recent;
        recent.retain(|opened| opened.what != what);
        recent.insert(0, Opened { what, at: now });
        recent.truncate(RECENT);
        self.remember();
    }

    /// Where this file is, if it is in its list.
    fn find(&self, file: &File) -> Result<Source, String> {
        let File { list, name } = file;
        let is_it = |path: &PathBuf| name_of(path) == *name;
        let is_gone = || format!("{name} is no longer there");
        let in_folder = |folder: &Path, ending| {
            let files = files(folder, ending).map_err(|error| about(folder, &error))?;
            let found = files.into_iter().find(is_it);
            found.map(Source::File).ok_or_else(is_gone)
        };
        match list {
            List::Examples => {
                let mut names = EXAMPLES.iter().map(|(known, _)| *known);
                let found = names.find(|known| known == name);
                found.map(|name| Source::Example(name.to_owned()))
            }
            List::Folder => {
                let folder = self.folder().ok_or("no folder is chosen yet")?;
                return in_folder(folder, SCENARIO);
            }
            List::Recordings => return in_folder(&self.recordings(), RECORDING),
            List::Recent => {
                let mut recent = self.kept.recent.iter().map(|opened| &opened.what);
                recent.find(|what| what.to_string() == *name).cloned()
            }
        }
        .ok_or_else(is_gone)
    }
}

impl Source {
    fn is_recording(&self) -> bool {
        matches!(self, Self::File(path) if is_recording(path))
    }

    fn open(&self) -> Result<Live, String> {
        match self {
            Self::Example(name) => {
                let known = EXAMPLES.iter().find(|(known, _)| known == name);
                // It may have been one of an older version.
                let (_, text) = known.ok_or_else(|| format!("there is no example {name}"))?;
                let scenario = Scenario::from_toml(text);
                let live = scenario.and_then(|scenario| Live::new(&stem(name.as_ref()), scenario));
                live.map_err(|error| format!("{name}: {error}"))
            }
            Self::File(path) if self.is_recording() => {
                let scenario = open_log(path).and_then(|log| {
                    (log.header().scenario.clone()).ok_or_else(|| WITHOUT_A_SCENARIO.to_owned())
                });
                let live = scenario.and_then(|scenario| {
                    Live::new(&stem(path), scenario).map_err(|error| error.to_string())
                });
                live.map_err(|why| about(path, &why))
            }
            Self::File(path) => Live::open(path).map_err(|error| error.to_string()),
        }
    }
}

/// How the list of recent files names it.
impl std::fmt::Display for Source {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Example(name) => f.write_str(name),
            Self::File(path) => path.display().fmt(f),
        }
    }
}

impl Folder {
    fn read(path: &Path) -> Self {
        let found = files(path, SCENARIO);
        let (files, problem) = match found {
            Ok(files) => (files, None),
            Err(error) => (Vec::new(), Some(error.to_string())),
        };
        let listed = files.iter().map(|path| {
            let name = name_of(path);
            match fs::read_to_string(path) {
                Ok(text) => Listed::new(&name, &text),
                Err(error) => Listed::refused(&name, &error.to_string()),
            }
        });
        Self {
            path: path.display().to_string(),
            files: listed.collect(),
            problem,
        }
    }
}

impl Listed {
    /// The scenario in this text, which is read and put together whole. Only
    /// so is every mistake found.
    fn new(name: &str, text: &str) -> Self {
        let run = Scenario::from_toml(text).and_then(Run::<f64>::new);
        match run {
            Ok(run) => {
                let scenario = run.scenario();
                let robots = scenario.robots.iter();
                let kinds = robots.map(|robot| setting::robot(robot, robot).0);
                Self {
                    name: name.to_owned(),
                    robots: kinds.collect(),
                    length: scenario.duration.as_secs(),
                    shows: first_sentence(text),
                    refused: None,
                }
            }
            Err(error) => Self::refused(name, &error.to_string()),
        }
    }

    fn refused(name: &str, why: &str) -> Self {
        Self {
            name: name.to_owned(),
            // The rest shows the line itself.
            refused: why.lines().next().map(str::to_owned),
            ..Self::default()
        }
    }
}

impl Recorded {
    fn read(path: &Path, is_open: bool) -> Self {
        let written = fs::metadata(path).and_then(|about| about.modified());
        let (length, is, why) = match open_log(path) {
            Ok(log) => {
                let (is, why) = ending(&log, is_open);
                (fact::seconds(log.ends()), is, why)
            }
            // It may have no more than its first bytes yet.
            Err(_) if is_open => (0.0, Ending::Open, None),
            Err(why) => (0.0, Ending::Refused, Some(why)),
        };
        Self {
            name: name_of(path),
            at: written.ok().and_then(since_1970),
            length,
            is,
            why,
        }
    }
}

/// How this log ends, and the first condition that was not met.
pub(crate) fn ending<R>(log: &Replay<R>, is_open: bool) -> (Ending, Option<String>) {
    let Some(verdict) = log.verdict() else {
        let is = match log.was_cut_off() {
            true if is_open => Ending::Open,
            true => Ending::CutOff,
            false => Ending::Stopped,
        };
        return (is, None);
    };
    let not_met = verdict.results.iter().find(|result| !result.passed);
    let is = match not_met {
        Some(_) => Ending::Failed,
        None if verdict.results.is_empty() => Ending::Over,
        None => Ending::Passed,
    };
    let why = not_met.map(|result| format!("{}: {}", result.name, result.reason()));
    (is, why)
}

impl Recent {
    fn new(opened: &Opened) -> Self {
        Self {
            path: opened.what.to_string(),
            name: match &opened.what {
                Source::Example(name) => name.clone(),
                Source::File(path) => name_of(path),
            },
            is_recording: opened.what.is_recording(),
            at: opened.at,
        }
    }
}

fn open_log(path: &Path) -> Result<Replay<fs::File>, String> {
    let file = fs::File::open(path).map_err(|error| error.to_string())?;
    Replay::open(file).map_err(|error| error.to_string())
}

/// The files in this folder whose names end so, by their names.
fn files(folder: &Path, ending: &str) -> io::Result<Vec<PathBuf>> {
    let mut files = Vec::new();
    for entry in fs::read_dir(folder)? {
        let path = entry?.path();
        if ends_with(&path, ending) && path.is_file() {
            files.push(path);
        }
    }
    files.sort();
    Ok(files)
}

/// Whether this is the name of a recording.
pub fn is_recording(path: &Path) -> bool {
    ends_with(path, RECORDING)
}

fn ends_with(path: &Path, ending: &str) -> bool {
    let found = path.extension();
    found.is_some_and(|found| found.eq_ignore_ascii_case(ending))
}

/// Writes a [scenario's text](Live::as_file) to a file, over one that is
/// there. A name without the ending of a scenario gets it, and then no file is
/// written over, for the person was asked about another name. Gives the file,
/// and what goes wrong as text.
pub fn save_scenario(path: &Path, text: &str) -> Result<PathBuf, String> {
    let mut whole = path.to_owned();
    if !ends_with(path, SCENARIO) {
        let mut name = path.file_name().unwrap_or_default().to_owned();
        name.push(".");
        name.push(SCENARIO);
        whole.set_file_name(name);
    }
    let written = match whole == path {
        true => fs::write(&whole, text),
        false => fs::File::create_new(&whole)
            .and_then(|mut file| io::Write::write_all(&mut file, text.as_bytes())),
    };
    written.map_err(|error| about(&whole, &error))?;
    Ok(whole)
}

fn name_of(path: &Path) -> String {
    let name = path.file_name().unwrap_or_default();
    name.to_string_lossy().into_owned()
}

/// A file's name without its ending, by which its recordings go.
pub(crate) fn stem(path: &Path) -> String {
    let stem = path.file_stem().unwrap_or_default();
    stem.to_string_lossy().into_owned()
}

fn about(path: &Path, error: &dyn std::fmt::Display) -> String {
    format!("{}: {error}", path.display())
}

/// A moment in milliseconds since 1970.
pub fn since_1970(moment: SystemTime) -> Option<u64> {
    let since = moment.duration_since(UNIX_EPOCH).ok()?;
    since.as_millis().try_into().ok()
}

/// The first sentence of the comment that a text begins with, without its full
/// stop.
fn first_sentence(text: &str) -> Option<String> {
    let lines = text.lines().map_while(|line| line.trim().strip_prefix('#'));
    let lines = lines.map(str::trim).skip_while(|line| line.is_empty());
    let words: Vec<_> = lines.take_while(|line| !line.is_empty()).collect();
    let all = words.join(" ");
    let sentence = all.split_once(". ").map_or(&*all, |(first, _)| first);
    let sentence = sentence.trim_end_matches('.');
    (!sentence.is_empty()).then(|| sentence.to_owned())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn what_a_file_shows_is_the_first_sentence_at_its_top() {
        for (text, shows) in [
            ("# One. Two.\nformat = 1", Some("One")),
            (
                "#\n#  Over\n#  two lines.\n#\n# More.",
                Some("Over two lines"),
            ),
            (
                "# Release 0.2.0 has it, and no stop\nseed = 1",
                Some("Release 0.2.0 has it, and no stop"),
            ),
            ("format = 1\n# Not at the top.", None),
            ("#\n\n# After a gap.", None),
            ("", None),
        ] {
            assert_eq!(first_sentence(text).as_deref(), shows, "{text}");
        }
    }

    /// The list in this file is made by hand, for the app has to hold the
    /// files and cannot look for them.
    #[test]
    fn every_file_in_the_repository_is_an_example() {
        let folder = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios");
        let there: Vec<_> = files(&folder, SCENARIO).unwrap();
        let mut known = EXAMPLES.map(|(name, _)| folder.join(name));
        known.sort();
        assert_eq!(there, known);
    }
}
