//! The system's own dialogs, in which the person picks a file.
//!
//! Only Rust opens them. The front end has no right to, and never gets a path
//! that it could use.

use std::path::PathBuf;

use tauri::{AppHandle, Manager};
use tauri_plugin_dialog::DialogExt;
use thunderjaw_shell::{RECORDING, SCENARIO};

/// What the person is asked for.
pub enum Ask<'a> {
    /// A file to open.
    Open,
    /// A recording to compare with.
    Recording,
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
        let answer = match self {
            Self::Open => dialog
                .set_title("Open a scenario or a recording")
                .add_filter("Scenario or recording", &[SCENARIO, RECORDING])
                .blocking_pick_file(),
            Self::Recording => dialog
                .set_title("Compare with another recording")
                .add_filter("Recording", &[RECORDING])
                .blocking_pick_file(),
            Self::Folder => dialog
                .set_title("Choose the folder of your scenarios")
                .blocking_pick_folder(),
            Self::Save(name) => dialog
                .set_title("Save as a scenario")
                .add_filter("Scenario", &[SCENARIO])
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
            Self::Open => {
                let found =
                    [RECORDING, SCENARIO].map(|kind| answers.join("opened").with_extension(kind));
                let [recording, scenario] = found;
                if recording.exists() {
                    recording
                } else {
                    scenario
                }
            }
            Self::Recording => answers.join("other").with_extension(RECORDING),
            Self::Folder => answers,
            Self::Save(name) => answers.join(name),
        }
    }
}
