//! Lets Tauri read its configuration, and makes a permission of each command.

fn main() {
    const COMMANDS: &[&str] = &[
        "open",
        "drawn",
        "plot",
        "watch",
        "tell",
        "hand_over",
        "change",
        "start_again",
        "compare",
        "keep",
        "lists",
        "preview",
        "play_to_end",
        "play",
        "play_back",
        "jump",
        "pace",
        "check",
        "check_with",
        "pick",
        "choose",
        "save",
    ];
    let commands = tauri_build::AppManifest::new().commands(COMMANDS);
    let attributes = tauri_build::Attributes::new().app_manifest(commands);
    tauri_build::try_build(attributes).expect("tauri.conf.json can be built");
}
