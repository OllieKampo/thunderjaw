//! The app's window. What it shows is in `apps/ui`, and what runs behind it in
//! `thunderjaw-shell`. Here are the two ends of the link between them, and the
//! clock on the wall.

// On Windows a release would open a console beside its window.
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

mod ask;

use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread;
use std::time::{Instant, SystemTime};

use ask::Ask;
use serde::{Deserialize, Serialize};
use tauri::ipc::{Channel, InvokeResponseBody};
use tauri::{AppHandle, Manager, RunEvent, State};
use thunderjaw_core::{ClockCommand, Command, Duration, RobotId};
use thunderjaw_shell::{
    Change, Driver, Feed, File, Jump, Library, Lists, Live, Message, Past, Show, Written,
    is_recording, save_scenario, since_1970,
};

/// How long the loop rests before it looks at the clock again. Shorter than
/// any screen's picture, so that one is ready whenever the window asks.
const REST: std::time::Duration = std::time::Duration::from_millis(4);

/// For how long at a time a run catches up that was started again. Nothing that
/// the person does gets an answer meanwhile.
const SLICE: std::time::Duration = std::time::Duration::from_millis(10);

/// What the loop and the window's commands share.
#[derive(Default)]
struct Link {
    /// The run in the World view.
    run: End<Live>,
    /// What the person looks at in Scenarios before they open it. It never
    /// plays by itself.
    preview: End<Live>,
    /// The recording in the Replay view.
    replay: End<Past>,
}

/// What a part of the window looks at, by the name that the window has for it.
#[derive(Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
enum Part {
    Run,
    Preview,
    Replay,
}

/// A feed, and where its messages go.
struct End<S> {
    feed: Feed<S>,
    /// None before the window has opened it.
    messages: Option<Channel<InvokeResponseBody>>,
}

/// What became of a file that the person picked.
#[derive(Serialize)]
#[serde(rename_all = "lowercase")]
enum Picked {
    /// The scenario is played in the World view.
    Played,
    /// The recording is in the Replay view.
    Replayed,
    /// The preview says what is wrong with it.
    Refused,
}

/// The link, as Tauri hands it to a command.
#[derive(Clone, Default)]
struct Shared(Arc<Mutex<Link>>);

/// What can be opened. Whoever lists many files holds up no run meanwhile.
struct Shelf(Mutex<Library>);

impl Shared {
    fn lock(&self) -> MutexGuard<'_, Link> {
        self.0.lock().expect("no command and no step panics")
    }
}

impl Shelf {
    fn lock(&self) -> MutexGuard<'_, Library> {
        self.0.lock().expect("nothing in the library panics")
    }
}

impl<S> Default for End<S> {
    fn default() -> Self {
        Self {
            feed: Feed::default(),
            messages: None,
        }
    }
}

impl<S: Show> End<S> {
    fn open(&mut self, messages: Channel<InvokeResponseBody>) {
        self.messages = Some(messages);
        self.feed.open();
    }

    /// Catches up for a while, and sends what is new. This much real time has
    /// gone since the last one.
    fn go_on(&mut self, gone: Duration) {
        let began = Instant::now();
        while began.elapsed() < SLICE && self.feed.catch_up(50) {}
        // Both go through the one channel, which keeps their order.
        let message = match self.feed.pass(gone) {
            Some(Message::Stage(text)) => InvokeResponseBody::Json(text),
            Some(Message::Frame(bytes)) => InvokeResponseBody::Raw(bytes),
            None => return,
        };
        if let Some(messages) = &self.messages
            && messages.send(message).is_err()
        {
            // The window is gone, or is being loaded again.
            self.feed.close();
        }
    }
}

/// A part of the window is ready for its messages. A window that was loaded
/// again says so once more, and everything goes on where it was.
#[tauri::command(async)]
fn open(messages: Channel<InvokeResponseBody>, part: Part, link: State<'_, Shared>) {
    let mut link = link.lock();
    match part {
        Part::Run => link.run.open(messages),
        Part::Preview => link.preview.open(messages),
        Part::Replay => link.replay.open(messages),
    }
}

/// That part of the window drew this frame.
#[tauri::command(async)]
fn drawn(number: u64, part: Part, link: State<'_, Shared>) {
    let mut link = link.lock();
    match part {
        Part::Run => link.run.feed.drawn(number),
        Part::Preview => link.preview.feed.drawn(number),
        Part::Replay => link.replay.feed.drawn(number),
    }
}

/// Has the plots of this robot in each frame of that part from now on, or
/// none.
#[tauri::command(async)]
fn plot(robot: Option<RobotId>, part: Part, link: State<'_, Shared>) -> Result<(), String> {
    let mut link = link.lock();
    match part {
        Part::Run => link.run.feed.plot(robot),
        Part::Preview => link.preview.feed.plot(robot),
        Part::Replay => link.replay.feed.plot(robot),
    }
}

/// The window shows this part, or none of them if it is none. A run waits
/// while the person does not see it, and so does a recording.
#[tauri::command(async)]
fn watch(part: Option<Part>, link: State<'_, Shared>) {
    let mut link = link.lock();
    link.run.feed.wait(part != Some(Part::Run));
    link.replay.feed.wait(part != Some(Part::Replay));
}

/// The person gives an order. What is wrong with it comes back as text.
#[tauri::command(async)]
fn tell(command: Command, link: State<'_, Shared>) -> Result<(), String> {
    link.lock().run.feed.tell(&command)
}

/// The person takes a robot over from the script, or gives it back.
#[tauri::command(async)]
fn hand_over(robot: RobotId, to: Driver, link: State<'_, Shared>) -> Result<(), String> {
    link.lock().run.feed.hand_over(robot, to)
}

/// The person sets something of the run or of what is in it.
#[tauri::command(async)]
fn change(change: Change, link: State<'_, Shared>) -> Result<(), String> {
    link.lock().run.feed.change(&change)
}

/// Plays the scenario from its start again.
#[tauri::command(async)]
fn start_again(link: State<'_, Shared>) -> Result<(), String> {
    link.lock().run.feed.start_again()
}

/// Runs the run so far again without the window, and compares the two.
#[tauri::command(async)]
fn compare(link: State<'_, Shared>) -> Result<(), String> {
    link.lock().run.feed.compare()
}

/// Keeps the recording of this run.
#[tauri::command(async)]
fn keep(link: State<'_, Shared>, shelf: State<'_, Shelf>) -> Result<(), String> {
    let folder = shelf.lock().recordings();
    link.lock().run.feed.keep(&folder)
}

/// Gives every list of what can be opened, as they are now.
#[tauri::command(async)]
fn lists(link: State<'_, Shared>, shelf: State<'_, Shelf>) -> Lists {
    let open = link.lock().run.feed.is_writing();
    shelf.lock().lists(open.as_deref())
}

/// Shows what is in this file, or what is wrong with it, in the preview. If that
/// is there already, it stays.
#[tauri::command(async)]
fn preview(file: File, link: State<'_, Shared>, shelf: State<'_, Shelf>) {
    let found = shelf.lock().open(&file);
    link.lock().preview.feed.look_at(found);
}

/// Plays what is in the preview to its end, as fast as the computer can.
#[tauri::command(async)]
fn play_to_end(link: State<'_, Shared>) -> Result<(), String> {
    link.lock().preview.feed.play_to_end()
}

/// Plays this file in place of the run that is there. What is wrong with it
/// comes back as text, and leaves that run alone.
#[tauri::command(async)]
fn play(file: File, link: State<'_, Shared>, shelf: State<'_, Shelf>) -> Result<(), String> {
    let found = shelf.lock().open(&file)?;
    link.lock().run.feed.show(Ok(found));
    shelf.lock().note(&file, now());
    Ok(())
}

/// Plays this recording back in the Replay view, or the run in the World view
/// up to where it is if it is none. What is wrong with it comes back as text,
/// and leaves what is in Replay alone.
#[tauri::command(async)]
fn play_back(
    file: Option<File>,
    link: State<'_, Shared>,
    shelf: State<'_, Shelf>,
) -> Result<(), String> {
    let past = match &file {
        Some(file) => {
            let open = link.lock().run.feed.is_writing();
            let written = shelf.lock().written(file, open.as_deref())?;
            Past::new(written)
        }
        None => {
            // One that was started again is first where the person saw it.
            while link.lock().run.feed.catch_up(50) {}
            let mut now = link.lock();
            let written = now.run.feed.written()?;
            // It stays there until the window says what it shows.
            let waited = now.run.feed.wait(true);
            drop(now);
            let past = Past::new(written);
            if past.is_err() {
                link.lock().run.feed.wait(waited);
            }
            past
        }
    };
    let past = past.map_err(|why| why.to_string())?;
    link.lock().replay.feed.show(Ok(past));
    if let Some(file) = &file {
        shelf.lock().note(file, now());
    }
    Ok(())
}

/// Goes to another moment of the recording.
#[tauri::command(async)]
fn jump(to: Jump, link: State<'_, Shared>) -> Result<(), String> {
    link.lock().replay.feed.jump(to)
}

/// Does what the clock of the recording is told.
#[tauri::command(async)]
fn pace(command: ClockCommand, link: State<'_, Shared>) -> Result<(), String> {
    link.lock().replay.feed.pace(command)
}

/// Runs the recording again without the window, and compares the two.
#[tauri::command(async)]
fn check(link: State<'_, Shared>) -> Result<(), String> {
    link.lock().replay.feed.compare(None)
}

/// Lets the person pick another recording, and compares the two. Nothing
/// happens if they pick none.
#[tauri::command(async)]
fn check_with(
    app: AppHandle,
    link: State<'_, Shared>,
    shelf: State<'_, Shelf>,
) -> Result<(), String> {
    let folder = shelf.lock().recordings();
    // It is not there before the first recording.
    let folder = folder.is_dir().then_some(folder);
    match Ask::Recording.answer(&app, folder) {
        Some(path) => link.lock().replay.feed.compare(Some(&path)),
        None => Ok(()),
    }
}

/// Lets the person pick a file, and plays it, or plays it back if it is a
/// recording. None if the person picked nothing.
#[tauri::command(async)]
fn pick(app: AppHandle, link: State<'_, Shared>, shelf: State<'_, Shelf>) -> Option<Picked> {
    let folder = shelf.lock().folder().map(PathBuf::from);
    let path = Ask::Open.answer(&app, folder)?;
    let picked = match show_file(&path, &link) {
        Ok(picked) => {
            shelf.lock().note_path(&path, now());
            picked
        }
        Err(why) => {
            link.lock().preview.feed.show(Err(why));
            Picked::Refused
        }
    };
    Some(picked)
}

/// Shows this file in the view that it belongs to. What is wrong with it comes
/// back as text, and leaves that view alone.
fn show_file(path: &Path, link: &Shared) -> Result<Picked, String> {
    if is_recording(path) {
        let open = link.lock().run.feed.is_writing();
        let written = Written::in_file(path, open.as_deref() == Some(path));
        let past = Past::new(written).map_err(|why| why.to_string())?;
        link.lock().replay.feed.show(Ok(past));
        Ok(Picked::Replayed)
    } else {
        let run = Library::open_path(path)?;
        link.lock().run.feed.show(Ok(run));
        Ok(Picked::Played)
    }
}

/// Lets the person choose the folder that is listed, and says whether they
/// did.
#[tauri::command(async)]
fn choose(app: AppHandle, shelf: State<'_, Shelf>) -> bool {
    let before = shelf.lock().folder().map(PathBuf::from);
    let chosen = Ask::Folder.answer(&app, before);
    chosen.map(|folder| shelf.lock().choose(folder)).is_some()
}

/// Saves what is on screen as a scenario, where the person says. Gives the
/// file, or none if they said nothing.
#[tauri::command(async)]
fn save(
    app: AppHandle,
    link: State<'_, Shared>,
    shelf: State<'_, Shelf>,
) -> Result<Option<PathBuf>, String> {
    // The run goes on behind the dialog, and the person saw it as it is now.
    let (name, text) = link.lock().run.feed.as_file()?;
    let folder = shelf.lock().folder().map(PathBuf::from);
    let path = Ask::Save(&name).answer(&app, folder);
    path.map(|path| save_scenario(&path, &text)).transpose()
}

/// The moment in which something is opened, in milliseconds since 1970.
fn now() -> u64 {
    since_1970(SystemTime::now()).unwrap_or_default()
}

/// Where the app keeps what it writes: its own folder for data, in which it
/// may write without asking.
fn place(app: &AppHandle) -> tauri::Result<PathBuf> {
    // A test leaves nothing among a person's own.
    #[cfg(feature = "driver")]
    if let Some(folder) = std::env::var_os("THUNDERJAW_DATA") {
        return Ok(folder.into());
    }
    app.path().app_local_data_dir()
}

/// Lets time pass for the run as it does on the wall, for as long as the app
/// is open.
fn keep_time(link: &Shared) {
    let mut before = Instant::now();
    loop {
        thread::sleep(REST);
        let now = Instant::now();
        let gone = i64::try_from((now - before).as_nanos()).unwrap_or(i64::MAX);
        before = now;
        let gone = Duration::from_nanos(gone);
        let mut link = link.lock();
        link.run.go_on(gone);
        link.preview.go_on(gone);
        link.replay.go_on(gone);
    }
}

fn main() {
    let file = std::env::args_os().nth(1).map(PathBuf::from);
    let link = Shared::default();
    // Without a file, the window opens where one can be picked.
    let opened = file.filter(|file| match show_file(file, &link) {
        Ok(_) => true,
        Err(why) => {
            // The window says so in the view that the file belongs to.
            let mut link = link.lock();
            match is_recording(file) {
                true => link.replay.feed.show(Err(why)),
                false => link.run.feed.show(Err(why)),
            }
            false
        }
    });
    link.lock().preview.feed.wait(true);
    let (clock, last) = (link.clone(), link.clone());
    let app = tauri::Builder::default().manage(link);
    let app = app.plugin(tauri_plugin_dialog::init());
    #[cfg(feature = "driver")]
    let app = app.plugin(tauri_plugin_wdio_webdriver::init());
    let app = app.invoke_handler(tauri::generate_handler![
        open,
        drawn,
        plot,
        watch,
        tell,
        hand_over,
        change,
        start_again,
        compare,
        keep,
        lists,
        preview,
        play_to_end,
        play,
        play_back,
        jump,
        pace,
        check,
        check_with,
        pick,
        choose,
        save
    ]);
    app.setup(move |app| {
        let mut library = Library::new(place(app.handle())?);
        if let Some(file) = opened {
            library.note_path(&file, now());
        }
        app.manage(Shelf(Mutex::new(library)));
        thread::spawn(move || keep_time(&clock));
        Ok(())
    })
    .build(tauri::generate_context!())
    .expect("the app's window can be opened")
    .run(move |_, event| {
        // The process ends without letting go of anything.
        if let RunEvent::Exit = event
            && let Some(run) = last.lock().run.feed.run()
        {
            run.end();
        }
    });
}
