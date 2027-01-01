# Roadmap: the first app

**Status:** In progress

**Goal:** G14 to G16 and G20 of [0.2.0](../milestones/0.2.md), and the half of its gate that needs a window

The app opens a scenario file, shows the robot driving it, and plays a finished run back. It takes four branches because a window that opens on three systems is a piece of work of its own, and each view after it can be tried by hand.

## Scope

- **In:** the [shell](../../docs/app.md#the-shell), the first World view, and [Scenarios and Replay](../../docs/app.md#scenarios-and-replay) as they are drawn for 0.2.0.
- **Out:**
  - The other workspaces, and the Lab (0.3.0 and 0.4.0).
  - Installers, signing and updates, which start at 0.4.0. Until then the app is started from a clone.
  - The showcase worlds, the world generator and video export (0.4.0).
  - The scenario editor (0.11.0).

Phase 1 is built beside the simulator, on a stand-in scene that the simulator replaces in phase 2 (the developer's choice, 1 January 2027). Its `Clock` and `Pacer` then also replace the shell's `Pace` and what the shell's `Run` does with the clock's commands, so that there is one of each. The other phases start once the simulator's [roadmap](sim.md) has a runner, its phase 7.

## Phases

| Phase | Done when | Branch | PR | Status |
| --- | --- | --- | --- | --- |
| 1. The shell opens: Tauri, the step loop in Rust, the binary frame channel, a 3D view with a grid and axes, the run-app skill | One command opens the window from a fresh clone on Linux, macOS and Windows. A test in CI starts the app and reads a frame that Rust sent. | `claude/project-thread-7318t7` | [#21](https://github.com/OllieKampo/thunderjaw/pull/21) | Done |
| 2. The World view: scene, layers, settings, run controls, driving by hand | The gate's scenario leaves the same log from the app as from the runner, at every playback speed. A run driven by the arrow keys repeats from its log. After a setting is changed, the run on screen is the one that a fresh start with it gives. | | | Planned |
| 3. Scenarios: the examples, a folder and the recordings, with a preview | Every example opens from the list and runs. A file with a mistake shows the line and the reason. | | | Planned |
| 4. Replay: the timeline, the values at a moment, the comparison | At any moment of a recording, the view and the panels give what the log holds. Going back finds the live run where it was. | | | Planned |

The least certain part came first, and held: WebGL works in the web view of all three systems, on GitHub's machines without a graphics card too, and one test drives the app on each.

The app is built on Tauri 2 (2.13.1 on 28 December 2026). Tauri 3 is in alpha.
