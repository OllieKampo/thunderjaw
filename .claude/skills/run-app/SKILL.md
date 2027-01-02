---
name: run-app
description: Open the desktop app's window, look at it and press its buttons, on a computer with a screen or in a session without one. Use when asked to run, start, open or screenshot the app, after a change under apps/, or to see a change working in the real window and not only in tests.
---

# Run the app

## With a screen

`just app` builds the app and opens its window, which plays the scenario
of the gate of 0.2.0. `just app scenarios/route.toml` plays a file. It
says what is missing and how to get it. The first build takes minutes.

## Without a screen, as in a cloud session

1. On Debian or Ubuntu, as root:

   ```sh
   apt-get update && apt-get install -y libwebkit2gtk-4.1-dev xvfb
   ```

2. `just check-app` builds the app with the driver that lets a program
   work its window, and runs the window's test. Look at its pictures in
   `target/window/`.

3. To look at something the test does not, write a script outside the
   repository, such as `/tmp/look.mts`. Put the repository's path in:

   ```ts
   import { writeFileSync } from "node:fs";
   const { Driver } = await import("/path/to/thunderjaw/apps/ui/window/driver.ts");
   const window = await Driver.start();
   try {
     await window.press("Pause");
     await window.press("Switch to the dark theme");
     console.log(await window.text(".status"));
     writeFileSync("/tmp/look.png", await window.picture());
   } finally {
     await window.stop();
   }
   ```

   Run it from the repository, then open the picture:

   ```sh
   xvfb-run -a -s "-screen 0 1440x900x24" node /tmp/look.mts
   ```

   `Driver.start` takes a scenario's file, if it should play another.
   `press` takes a button's label, `pick` that of a list and what to pick,
   `put` that of a slider or a field and its value, `hold` and `letGo` an
   arrow key or Shift, `text` a CSS selector, `page` the body of a
   function to run in the page, and `until` waits for something.
   Recordings go among a person's own, unless
   `{ THUNDERJAW_RECORDINGS: "/tmp/recordings" }` comes after the file.

After a change, build again first: `npm run build` in `apps/ui` for the
front end, then
`cargo build --package thunderjaw-app --features driver`, which takes the
built front end in. A front end that was not built again is the usual
reason why a change does not show. `npm run window` in `apps/ui` then
runs the window's test alone, under `xvfb-run` if there is no screen.

## What to look at

- The window has both themes. It starts in the system's.
- If something went wrong, the status bar says so.
- Without a graphics card it is slower and looks the same.
- To drive a robot, pick "You, by the arrow keys" in "Who drives".
- On Linux, this shows the window without WebGL:
  `Driver.start(undefined, { MESA_GLES_VERSION_OVERRIDE: "2.0" })`.

## When it does not work

- **The window stays blank or flickers on Linux,** mostly with an NVIDIA
  card: WebKitGTK and the driver disagree. Tauri lists
  [what to set](https://v2.tauri.app/develop/debug/linux-graphics/), such
  as `WEBKIT_DISABLE_DMABUF_RENDERER=1`.
- **A script gets no answer:** the page was still being loaded. `Driver`
  gives up after two seconds, and `until` asks again.
- **Windows or macOS:** CI runs the window's test there and keeps its
  pictures with the run. Start the `macOS` workflow by hand for a branch.
