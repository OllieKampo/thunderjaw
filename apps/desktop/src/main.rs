//! The app's window. What it shows is in `apps/ui`, and what runs behind it in
//! `thunderjaw-shell`. Here are the two ends of the link between them, and the
//! clock on the wall.

// On Windows a release would open a console beside its window.
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread;
use std::time::Instant;

use tauri::ipc::{Channel, InvokeResponseBody};
use tauri::{AppHandle, Manager, RunEvent, State};
use thunderjaw_core::{Command, Duration};
use thunderjaw_shell::{Feed, Live, Message, Scenario};

/// How long the loop rests before it looks at the clock again. Shorter than
/// any screen's picture, so that one is ready whenever the window asks.
const REST: std::time::Duration = std::time::Duration::from_millis(4);

/// What the loop and the window's commands share.
struct Link {
    feed: Feed,
    /// Where messages go, once the window has opened it.
    messages: Option<Channel<InvokeResponseBody>>,
}

/// The link, as Tauri hands it to a command.
#[derive(Clone)]
struct Shared(Arc<Mutex<Link>>);

impl Shared {
    fn lock(&self) -> MutexGuard<'_, Link> {
        self.0.lock().expect("no command and no step panics")
    }
}

/// The window is ready for messages. A window that was loaded again says so
/// once more, and the run goes on where it was.
#[tauri::command(async)]
fn open(messages: Channel<InvokeResponseBody>, link: State<'_, Shared>) {
    let mut link = link.lock();
    link.messages = Some(messages);
    link.feed.open();
}

/// The window drew this frame.
#[tauri::command(async)]
fn drawn(number: u64, link: State<'_, Shared>) {
    link.lock().feed.drawn(number);
}

/// The person gives an order. What is wrong with it comes back as text.
#[tauri::command(async)]
fn tell(command: Command, link: State<'_, Shared>) -> Result<(), String> {
    link.lock().feed.tell(&command)
}

/// Plays the scenario from its start again.
#[tauri::command(async)]
fn start_again(link: State<'_, Shared>) -> Result<(), String> {
    link.lock().feed.start_again()
}

/// Keeps the recording of this run.
#[tauri::command(async)]
fn keep(app: AppHandle, link: State<'_, Shared>) -> Result<(), String> {
    let folder = recordings(&app).map_err(|why| why.to_string())?;
    link.lock().feed.keep(&folder)
}

/// Where recordings go: the app's own folder for data, which it may write to
/// without asking.
fn recordings(app: &AppHandle) -> tauri::Result<PathBuf> {
    // A test leaves nothing among a person's own.
    #[cfg(feature = "driver")]
    if let Some(folder) = std::env::var_os("THUNDERJAW_RECORDINGS") {
        return Ok(folder.into());
    }
    Ok(app.path().app_local_data_dir()?.join("recordings"))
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
        let mut link = link.lock();
        // Both go through the one channel, which keeps their order.
        let message = match link.feed.pass(Duration::from_nanos(gone)) {
            Some(Message::Stage(text)) => InvokeResponseBody::Json(text),
            Some(Message::Frame(bytes)) => InvokeResponseBody::Raw(bytes),
            None => continue,
        };
        if let Some(messages) = &link.messages
            && messages.send(message).is_err()
        {
            // The window is gone, or is being loaded again.
            link.feed.close();
        }
    }
}

/// The run to show: of the scenario in this file, or without one of that
/// behind the gate of release 0.2.0, until the window can open files.
fn run(file: Option<&Path>) -> Result<Live, String> {
    let run = match file {
        Some(file) => Live::open(file),
        None => Scenario::from_toml(include_str!("../../../scenarios/route.toml"))
            .and_then(|scenario| Live::new("route", scenario)),
    };
    // Some of what is wrong with a file is told with its name, and the rest
    // is not.
    run.map_err(|why| match (why.to_string(), file) {
        (why, Some(file)) if !why.contains(&*file.to_string_lossy()) => {
            format!("{}: {why}", file.display())
        }
        (why, _) => why,
    })
}

fn main() {
    let file = std::env::args_os().nth(1).map(PathBuf::from);
    let link = Shared(Arc::new(Mutex::new(Link {
        feed: Feed::new(run(file.as_deref())),
        messages: None,
    })));
    let (clock, last) = (link.clone(), link.clone());
    let app = tauri::Builder::default().manage(link);
    #[cfg(feature = "driver")]
    let app = app.plugin(tauri_plugin_wdio_webdriver::init());
    let app = app.invoke_handler(tauri::generate_handler![
        open,
        drawn,
        tell,
        start_again,
        keep
    ]);
    app.setup(move |_| {
        thread::spawn(move || keep_time(&clock));
        Ok(())
    })
    .build(tauri::generate_context!())
    .expect("the app's window can be opened")
    .run(move |_, event| {
        // The process ends without letting go of anything.
        if let RunEvent::Exit = event
            && let Some(run) = last.lock().feed.run()
        {
            run.close();
        }
    });
}
