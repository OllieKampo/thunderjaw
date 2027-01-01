//! The app's window. What it shows is in `apps/ui`, and what runs behind it in
//! `thunderjaw-shell`. Here are the two ends of the link between them, and the
//! clock on the wall.

// On Windows a release would open a console beside its window.
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

use std::sync::{Arc, Mutex, MutexGuard};
use std::thread;
use std::time::Instant;

use tauri::State;
use tauri::ipc::{Channel, InvokeResponseBody};
use thunderjaw_core::{Command, Duration, Point3};
use thunderjaw_shell::{Feed, Run, StandIn};

/// The length of a step of the simulation.
const STEP: Duration = Duration::from_millis(2);

/// How long the loop rests before it looks at the clock again. Shorter than
/// any screen's picture, so that one is ready whenever the window asks.
const REST: std::time::Duration = std::time::Duration::from_millis(4);

/// What the loop and the window's commands share.
struct Link {
    feed: Feed,
    /// Where frames go, once the window has opened it.
    frames: Option<Channel<InvokeResponseBody>>,
}

/// The link, as Tauri hands it to a command.
#[derive(Clone)]
struct Shared(Arc<Mutex<Link>>);

impl Shared {
    fn lock(&self) -> MutexGuard<'_, Link> {
        self.0.lock().expect("no command and no step panics")
    }
}

/// The window is ready for frames. A window that was loaded again says so
/// once more, and the run goes on where it was.
#[tauri::command(async)]
fn open(frames: Channel<InvokeResponseBody>, link: State<'_, Shared>) {
    let mut link = link.lock();
    link.frames = Some(frames);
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
    link.lock()
        .feed
        .tell(&command)
        .map_err(|why| why.to_string())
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
        if let Some(frame) = link.feed.pass(Duration::from_nanos(gone))
            && let Some(frames) = &link.frames
            && frames.send(InvokeResponseBody::Raw(frame)).is_err()
        {
            // The window is gone, or is being loaded again.
            link.feed.close();
        }
    }
}

/// The scene to show. A test can ask for loose points, to measure how large
/// frames may be.
fn scene() -> StandIn {
    let scene = StandIn::new(Point3::origin());
    #[cfg(feature = "driver")]
    if let Ok(points) = std::env::var("THUNDERJAW_POINTS") {
        return scene.with_points(points.parse().expect("a number of points"));
    }
    scene
}

fn main() {
    let link = Shared(Arc::new(Mutex::new(Link {
        feed: Feed::new(Run::new(scene(), STEP)),
        frames: None,
    })));
    let clock = link.clone();
    let app = tauri::Builder::default().manage(link);
    #[cfg(feature = "driver")]
    let app = app.plugin(tauri_plugin_wdio_webdriver::init());
    app.invoke_handler(tauri::generate_handler![open, drawn, tell])
        .setup(move |_| {
            thread::spawn(move || keep_time(&clock));
            Ok(())
        })
        .run(tauri::generate_context!())
        .expect("the app's window can be opened");
}
