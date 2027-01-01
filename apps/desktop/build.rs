//! Lets Tauri read its configuration, and makes a permission of each command.

fn main() {
    let commands = tauri_build::AppManifest::new().commands(&["open", "drawn", "tell"]);
    let attributes = tauri_build::Attributes::new().app_manifest(commands);
    tauri_build::try_build(attributes).expect("tauri.conf.json can be built");
}
