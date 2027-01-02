# Plan: `claude/project-thread-v2ijy6`

**Status:** Agreed 2027-01-02

**Part of:** G20 of [0.2.0](../../milestones/0.2.md), phase 4 of the [app's roadmap](../../roadmaps/app.md)

## Objective

The window plays only the one file that it was started with. This branch adds the Scenarios view: a person finds the examples, their own files and their recordings there, sees what is in one before it runs, and opens it. What they then set and drive by hand can be saved as a scenario of its own.

## Scope

- **In:** [Scenarios](../../../docs/app.md#scenarios-and-replay) as it is [drawn](../../../docs/views.md#scenarios-in-020), and saving what is on screen as a scenario, which [the shell](../../../docs/app.md#the-shell) promises.
- **Out:**
  - Replay, which is phase 5. Until then a recording shows its preview and its verdict, and the scenario in it can be played anew.
  - Changing, renaming and deleting files, folders inside the folder, and a file that is dropped on the window.
  - The editor (0.11.0), the showcase worlds and the world generator (0.4.0).

## Acceptance criteria

1. Every file in `scenarios/` is in the list, opens from it, and plays to its end with every pass condition met.
2. A file with a mistake is listed with the line and the reason, in the runner's words. It cannot be opened, and the run on screen stays.
3. A recording is listed with its length and the runner's verdict. One that was cut off says how far it goes, and one that cannot be read says why.
4. The preview has the stage and the first frame that the World view has once the file is opened, byte for byte.
5. **Run headless** gives the runner's verdict and fingerprint, and stops when another file is chosen.
6. A run that was set otherwise and driven by hand is saved at any moment. The runner then has the same fingerprint at that step of the saved file.
7. The folder and the recent files are there when the app is started again. A folder that is gone is said to be.
8. While Scenarios is shown, the run waits where it was, and no key drives.
9. 500 files are listed within 0.5 s, and the window stays usable. The gate's comparison still passes.

## Approach

1. **The lists,** in `apps/shell/src/library.rs`. The examples are built into the app. The folder gives its `.toml` files, the recordings come from `Replay::open`, and the last five files opened are the recent ones. What a file shows is the first sentence of the comment at its top. The folder and the recent files are kept in `library.json`, in the app's folder for data. The window names a file by its list and its name, so it reaches none that is in no list.
2. **The preview,** in `apps/shell/src/preview.rs`: a `Live` that does not run. Its stage and first frame go to the window as those of a run do, and the scene of the World view draws them. **Run headless** makes its steps on a thread of its own. Its last frame then has the path, and how each condition stands.
3. **Opening,** in `feed.rs`. `Feed::play` ends the run before, with its recording, and shows the new one. `Feed::wait` holds it while another view is shown. Without a run the window says so, and its controls are off.
4. **Saving,** in `live.rs` and `hand.rs`. The saved scenario is the one that is played, with each order by hand as a line of the script at its step, before the script's own of that step.
5. **The system's dialogs,** in `apps/desktop`, for a file, a folder and a name to save under, by `tauri-plugin-dialog`. Rust opens them, so the front end gets no right to any file. In the test a variable answers in place of the person.
6. **The view,** in `apps/ui/src/Scenarios.tsx`, with its tab after a thin line. The lists are read anew when it is shown and when the window gets the focus.
7. **Two more examples,** as drawn: scans that arrive late or never, and a car that parks.

## Commit points

- [x] `feat(sim): add a late lidar and a parking car to the scenarios`: step 7
- [x] `feat(shell): list the scenarios and the recordings`: step 1
- [x] `feat(app): open a scenario from a list`: steps 2, 3, 5 and 6, and step 4 behind the window
- [x] `feat(app): save a run as a scenario`: the rest of step 4
- [x] `docs: show how to open and save scenarios`

## Checks

- In `just check`: criteria 1 to 7, with files that the tests make in folders of their own. Criterion 6 on both present scenarios, at moments from a fixed seed.
- In `just check-app`: criteria 2, 8 and 9, each new button once, and the two examples looked at.
- Measured: listing 500 files, and opening a recording of 10 minutes.

## Next step

All checks once more, then the `finish-branch` skill.

## In progress

Nothing.

## Decisions

- 2027-01-02, agreed by the developer with the plan: without a file the app opens on Scenarios, with the first example selected and nothing playing, as the drawing has it. Today it plays the gate's route, but only "until it can open one".
- 2027-01-02, agreed by the developer with the plan: orders by hand are saved as lines of the script. The file then repeats the whole run, and not only its settings. Tried: on both scenarios the saved file gives the same fingerprint.
- 2027-01-02, agreed by the developer with the plan: a saved file has no comments, for the simulator writes it anew. So it is always saved under a name that the person gives, and the system asks before it writes over another.
- 2027-01-02, agreed by the developer with the plan: what a file shows comes from its first comment. The format needs no new word, and files of one's own say it too. A field in the format, or a list in the app for the examples only, were the alternatives.
- 2027-01-02, agreed by the developer with the plan: the run waits while Scenarios is shown, as the design has it for Replay.
- 2027-01-02, otherwise than in the drawing: the examples keep their names in the repository, `route.toml` and `everything.toml`. The scenario's name in the top bar is no menu, since the recent files are one press away. The preview's "Last run" says what **Run headless** found, because a run that nobody recorded is not known. The Replay tab comes with phase 5.
- 2027-01-02: new dependency `tauri-plugin-dialog` 2.9, from Tauri's own project. It adds four packages and changes the version of none. It asks for Rust 1.94, so `apps/desktop` asks for that in place of 1.92. The published crates stay at 1.89.
- 2027-01-02, tried outside the repository, in a release build on a cloud machine with four cores: 500 files are read and checked in 0.05 s. A recording of 10 minutes and 40 MB opens in 0.25 ms. **Run headless** takes 15 ms for `route.toml` and 65 ms for `everything.toml`. The system's dialog opens on Linux.
- 2027-01-02: three commit points became one. The preview is a second `Feed` with the same messages as the run, which never plays by itself, and **Run headless** lets it catch up in the slices of the loop. So there is no `preview.rs` and no thread for it, and the lists, the dialogs and the headless run share their commands and their view.
- 2027-01-02: a saved file begins with one comment, which says what it was made from, so that the lists show that.
- 2027-01-02: `THUNDERJAW_DATA` takes the place of `THUNDERJAW_RECORDINGS`, and `THUNDERJAW_ANSWERS` stands in for the person in a dialog. Only a build for the test reads them.
- 2027-01-02, measured with the branch's own code, in a release build on the same machine: 500 files are listed in 0.05 to 0.07 s. A recording of 10 minutes and 40 MB is listed within 1.6 ms and opens in the preview within 0.9 ms.
- 2027-01-02: the developer wants saving a run in this branch, since no later phase has it.

## Tried and dropped

Nothing.

## Open questions

None.
