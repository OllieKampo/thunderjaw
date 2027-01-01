# Working on the app

The app is one window in three parts, and none of them is published.

- `shell/`: what runs behind the window, without Tauri: the frames and
  their layout, and which goes when. Until the simulator has a clock, it
  keeps the pace as well. It is tested like any crate, and `just check`
  covers it.
- `ui/`: the front end, in TypeScript with React and three.js. It draws
  what Rust sends and passes on what the person does.
- `desktop/`: the window, in Tauri. It joins the two and holds no logic
  that could be in `shell`.

`just check-app` checks all of it, in the real window too. The `run-app`
skill opens the window and looks at it, also without a screen. Do that
for every change that can be seen.

## Rules

- The front end never advances the world, and never works out a number
  that a view shows from a drawn position. Rust does both.
- The layout of a frame is written in `shell/src/frame.rs` and read in
  `ui/src/frame.ts`. Change both together, raise `VERSION` in both, and
  write the stored frame again with
  `cargo test -p thunderjaw-shell -- --ignored`.
- What is drawn is `f32`, measured from the frame's origin. What is read
  is `f64`.
- An order is a `Command` of `core`, as JSON. The app has no order of its
  own.
- React draws the panels. The view is drawn outside React, and only when
  something changed.
- Colours come from `ui/src/palette.css`, each in the one role that
  [the design](../docs/app.md#colours) gives it.
- The window works without a network. Fonts and everything else are
  bundled, and the content policy in `tauri.conf.json` refuses the rest.
- The window may call only the commands in
  `desktop/capabilities/window.json`.
- The feature `driver` opens a port, for the test. It stays off in what
  people start, and `just check-app` holds it to that.
- `desktop` needs a newer Rust than the crates promise, so what compiles
  the whole workspace leaves it out.
- A package for the front end is added with `npm install` in `ui/`, and
  the lock file goes with it.
