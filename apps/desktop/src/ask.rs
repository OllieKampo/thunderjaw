//! The system's own dialogs, in which the person picks a file.
//!
//! Only Rust opens them. The front end has no right to, and never gets a path
//! that it could use.

use std::path::PathBuf;

use tauri::{AppHandle, Manager};
use tauri_plugin_dialog::DialogExt;

/// What the person is asked for.
pub enum Ask<'a> {
    /// A file to open.
    Open,
    /// A folder to list.
    Folder,
    /// A file to write to, with this name to begin with.
    Save(&'a str),
}

impl Ask<'_> {
    /// Waits for the answer, in a dialog that begins in this folder. None if
    /// the person closes it.
    pub fn answer(self, app: &AppHandle, folder: Option<PathBuf>) -> Option<PathBuf> {
        #[cfg(feature = "driver")]
        if let Some(answers) = std::env::var_os("THUNDERJAW_ANSWERS") {
            return Some(self.answer_of_a_test(answers.into()));
        }
        let mut dialog = app.dialog().file();
        if let Some(window) = app.get_webview_window("main") {
            dialog = dialog.set_parent(&window);
        }
        if let Some(folder) = folder {
            dialog = dialog.set_directory(folder);
        }
        let scenarios = ("Scenario", &["toml"][..]);
        let answer = match self {
            Self::Open => dialog
                .set_title("Open a scenario or a recording")
                .add_filter("Scenario or recording", &["toml", "tjlog"])
                .blocking_pick_file(),
            Self::Folder => dialog
                .set_title("Choose the folder of your scenarios")
                .blocking_pick_folder(),
            Self::Save(name) => dialog
                .set_title("Save as a scenario")
                .add_filter(scenarios.0, scenarios.1)
                .set_file_name(name)
                .blocking_save_file(),
        };
        answer?.into_path().ok()
    }

    /// No driver can press anything in a dialog of the system, so a test says
    /// beforehand where its answers are.
    #[cfg(feature = "driver")]
    fn answer_of_a_test(self, answers: PathBuf) -> PathBuf {
        match self {
            Self::Open => answers.join("opened.toml"),
            Self::Folder => answers,
            Self::Save(name) => answers.join(name),
        }
    }
}
