# Plan: `claude/project-thread-7318t7`

**Status:** Agreed 2027-01-01

**Part of:** phase 1 of the [app's roadmap](../../roadmaps/app.md), for G15 and G16 of [0.2.0](../../milestones/0.2.md)

## Objective

One command opens the app's window from a clone. Rust steps a scene at a fixed pace and sends each picture as a packed frame, and the window draws it on a grid with axes. The scene is a stand-in, a marker that drives in a circle, until the simulator replaces it in phase 2.

## Scope

- **In:** the three parts under `apps/`, `just app`, the check that starts the app in CI, and the run-app skill. Of the [shell](../../../docs/app.md#the-shell): the view, the status bar, and a top bar with pause, one step, time and theme.
- **Out:**
  - The side panels, the dock, the playback speed, the 2D view and driving (phase 2).
  - Scenarios and Replay (phases 3 and 4).
  - `thunderjaw-sim`, which another branch is building.
  - Installers (0.4.0).

## Acceptance criteria

1. In a fresh clone, `just app` opens the window. If Node or, on Linux, the web view's packages are missing, it says how to get them.
2. A test starts the app, waits until it has drawn a frame from Rust, and finds the grid's and the marker's colours in the view. CI runs it on Linux and Windows for each change, and on macOS daily. Each run keeps a picture.
3. It also presses the buttons. Paused, the time stands still. One step adds 2 ms. Each button sends `core`'s `ClockCommand`.
4. However real time is sliced, 10 s of it give 5,000 steps of 2 ms, or one fewer. On a slow computer time passes slower, and the window stays usable.
5. A stored frame reads the same in Rust and in TypeScript, to the last bit. One that is cut off or of another version is refused.
6. 1,000 km from the world's origin, a marker is drawn within 1 mm of its place.
7. x points forward, y left and z up, and a positive heading turns the marker anticlockwise seen from above.
8. On Linux, frames of 100,000 points reach the window at least 50 times a second, measured by hand. At most two are on their way at once.
9. The window has both themes of the [palette](../../../docs/app.md#colours), starts in the system's, and opens without a network.
10. Where WebGL is missing, the view says so, and the rest of the window works.
11. `just check` needs neither Node nor a web view. It passes, as do `just oldest` and `just package`. No crate gets another version of anything it uses.
12. The app that users start holds no test driver and opens no port.

## Approach

1. **The shell, `apps/shell`** (`thunderjaw-shell`, unpublished, without Tauri). `frame.rs` packs a frame: a version, the step and the time, an origin in `f64`, then what is drawn, in `f32` from that origin. Each number sits where a typed array can read it. `pace.rs` turns real time that it is handed into steps. `stand_in.rs` is the circle in closed form. `run.rs` joins them and takes `Command`s.
2. **The front end, `apps/ui`** (npm, TypeScript, React, Vite, three.js). `frame.ts` reads a frame, `view.ts` draws it, `palette.css` holds the colours, and `Shell.tsx` the bars. The drawing's three typefaces are bundled. It draws only when something changed.
3. **The window, `apps/desktop`** (`thunderjaw-app`, Tauri 2.13). Three commands: open the channel, say that a frame was drawn, and pass on a `Command`. `just app` checks what is needed, builds both and starts them, optimised.
4. **The checks.** `just check-app` runs the front end's types, format and tests, Clippy for the window, and the window's test. CI runs it on each system. `tests/driver.ts` speaks WebDriver to a server inside the app, which `tauri-plugin-wdio-webdriver` brings behind a feature that is off.
5. **The rules.** `just rules` holds the app to the workspace's version and lints, and the shell to `core` alone.
6. **Records.** The run-app skill, `apps/AGENTS.md`, the app and repository pages, the decisions, the milestone, the roadmap and the changelog.

## Commit points

- [x] `feat(app): step a stand-in scene and pack its frames`: step 1, and its part of 5
- [x] `feat(app): draw the frames that Rust sends`: step 2
- [x] `feat(app): open the window`: step 3, and the rest of 5
- [ ] `test(app): start the window in CI and press its buttons`: step 4
- [ ] `docs(app): add the run-app skill and record the window`: step 6

After the fourth, a draft pull request opens, since only GitHub has Windows and macOS machines. Its rules check stays red while this plan exists.

## Checks

- Metres, radians and seconds, in the world's frame. The pace and the circle have closed forms.
- `f32` against `f64` far from the origin.
- Pictures of both themes, looked at on all three systems.
- Deliberate faults: a wrong offset in the frame, x and y swapped, a lost pause.

## Next step

The fourth commit point: `apps/ui/window/window.test.ts` on top of `driver.ts`, started by `tools/app.py` with `xvfb-run` where there is no screen, and the jobs in `ci.yml` and `macos.yml`. Then open the draft pull request and see what Windows and macOS make of it.

## In progress

Nothing.

## Decisions

- 2027-01-01: the developer chose to start phase 1 beside the simulator, on a stand-in scene. Until then the app was to wait for the runner.
- 2027-01-01: a window was tried outside the repository, on Linux without a graphics card. It drew its first frame a second after the start, and a test could press its button. Frames of 100,000 points (1.2 MB) arrived 56 times a second. Drawn as well, by the processor alone, they came to 19 (Intel Xeon, 4 cores). A release build took 1 min 47 s from nothing and gave 11.5 MB.
- 2027-01-01: one workspace and one lock file, as designed, so that the app and the runner can never use two versions of a crate and so leave two logs. The lock file grows from 45 packages to 413, and no crate's own changed. Tauri needs Rust 1.92, so `just oldest` leaves the app out.
- 2027-01-01: the shell holds no Tauri, where the design put the commands there. With one app in place of four nobody would share them, and the browser page of 0.4.0 can use the frames. `just check` then covers the shell everywhere.
- 2027-01-01: the test's server sits in the app. It is the only free way that works on macOS, and on Windows it needs no driver that matches the system's web view.
- 2027-01-01: the developer agreed the plan, and chose React for the panels over Svelte, which was the proposal, and plain TypeScript. React is the best known and has the most ready-made parts. Svelte is smaller and redraws less for values that change 60 times a second. So such a value gets a component of its own here, which listens to the frames by itself, and the panels around it are not drawn again.
- 2027-01-01: TypeScript 7.1, which React's types need nothing more for, and Biome for the format and the lint, because typescript-eslint stops at TypeScript 6.

## Tried and dropped

- three.js's own `GridHelper`, with lines from one end to the other. Drawn by the processor, a line that passes close by the camera came out as a wide band. Cut at every metre it does not.
- `tauri-driver`'s way, through the web view's own driver. It worked on Linux, but macOS has no such driver.

## Open questions

- **To check, not to decide:** whether WebGL works on GitHub's Windows machine, which has no graphics card. If not, the test alone switches software drawing on.
- The axes are drawn in neutral colours with letters, as in the drawing, and not in red, green and blue.
