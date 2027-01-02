//! Lets Tauri read its configuration, and makes a permission of each command.

fn main() {
    const COMMANDS: &[&str] = &[
        "open",
        "drawn",
        "tell",
        "hand_over",
        "change",
        "start_again",
        "compare",
        "plot",
        "keep",
        "wait",
        "lists",
        "preview",
        "play_to_end",
        "play",
        "pick",
        "choose",
        "save",
    ];
    let commands = tauri_build::AppManifest::new().commands(COMMANDS);
    let attributes = tauri_build::Attributes::new().app_manifest(commands);
    tauri_build::try_build(attributes).expect("tauri.conf.json can be built");
}
