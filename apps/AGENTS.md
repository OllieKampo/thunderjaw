# Working on the app

The app is one window in three parts, none of them published.

- `shell/`: what runs behind the window, without Tauri: the run and its
  log, the frames and their layout, and which goes when. It is tested
  like any crate, and `just check` covers it.
- `ui/`: the front end, in TypeScript with React and three.js. It draws
  what Rust sends and passes on what the person does.
- `desktop/`: the window, in Tauri. It joins the two and holds no logic
  that could be in `shell`.

`just check-app` checks all of it, in the real window too. The `run-app`
skill opens the window and looks at it, also without a screen. Do that
for every visible change.

## Rules

- The front end never advances the world, and never works out a number
  that a view shows from a drawn position. Rust does both.
- What stands still is a `Stage`, in `shell/src/stage.rs` and
  `ui/src/stage.ts`. What changes is a `Frame`, in `shell/src/frame.rs`
  and `ui/src/frame.ts`. Change both sides together, and store both
  again with `cargo test -p thunderjaw-shell -- --ignored`. If the
  layout of the bytes changed, raise `VERSION` on both sides.
- What is drawn is `f32`, measured from the stage's origin. What is read
  is `f64`, as JSON.
- An order to a robot or to the clock is a `Command` of `core`, as JSON.
  What is no order has a command of the window each, such as a recording,
  a setting and who drives.
- A setting is one line of a table in `shell/src/setting.rs`, which gives
  its value, its slider and its place in the scenario.
- React draws the panels. The view is drawn outside React, and only when
  something changed.
- Colours come from `ui/src/palette.css`, each in the one role that
  [the design](../docs/app.md#colours) gives it.
- The window works without a network. Everything is bundled, and the
  content policy in `tauri.conf.json` refuses the rest.
- The window may call only the commands in
  `desktop/capabilities/window.json`.
- Only Rust opens files and the system's dialogs. The front end names a
  file by its list.
- The feature `driver` opens a port, for the test. It stays off in what
  people start, and `just check-app` holds it to that.
- `desktop` needs a newer Rust than the crates promise, so what compiles
  the whole workspace leaves it out.
- A package for the front end is added with `npm install` in `ui/`, and
  the lock file goes with it.
