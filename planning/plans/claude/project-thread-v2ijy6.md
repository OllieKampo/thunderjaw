# Plan: `claude/project-thread-v2ijy6`

**Status:** Agreed 2027-01-01

**Part of:** G14 and the gate of [0.2.0](../../milestones/0.2.md), phase 2 of the [app's roadmap](../../roadmaps/app.md)

## Objective

The window shows a scenario that the simulator plays: its world, its robots, where they drove and what their lidars see, with the panels of [the shell](../../../docs/app.md#the-shell). The run can be paused, sped up, started again and recorded. Its log is the one that the runner writes, which closes the gate of 0.2.0.

## Scope

- **In:** the simulator in place of the stand-in, and the [World view's drawing](../../../docs/views.md#shell-layout) as far as it is for watching: the scene and its layers, 2D and 3D, the values of what is selected, the script with its pass conditions, the log, the run controls and the recording.
- **Out:**
  - Driving by hand, settings that can be changed, **Run headless and compare** and the plots: phase 3.
  - Opening files in the window, and the list of recordings: phase 4. Until then the file is named on the command line.
  - Replay: phase 5.

## Acceptance criteria

1. At each speed of the menu, from 0.1 to 10, and with real time that passes unevenly, the shell's log of `scenarios/route.toml` is byte for byte the runner's.
2. In the real window, on Linux, Windows and macOS, that scenario runs to its end and shows that it passed. `thunderjaw-run --compare` of its recording with a log of the runner answers 0. This is the gate's check.
3. Started again at any moment, it leaves the same log once more.
4. Each solid, robot and sensor is drawn within 0.1 mm of where the simulation has it, and each beam ends where its range says, seen from where the lidar was when it measured, for a late scan too.
5. The points of the scripted route lie on the way that the robot then drives.
6. A panel's numbers are the simulation's, and at the end each pass condition reads as in the runner's answer.
7. Each layer hides itself and nothing else. In 2D and in 3D, **Top** shows the whole world, **Follow** keeps the robot in the middle, and **Free** goes with the mouse.
8. `just app <file>` with a mistake in the file shows the line and the reason in the window.

## Approach

1. **The run,** in `apps/shell`. `live.rs` has `Live`, in place of `Run`, `Pace`, `StandIn` and `Refused`: the simulator's `Run` and `Pacer`, and what has to be remembered to draw them. `tape.rs` takes the log: in memory from the first step, and from **Record** on in a file too. So a recording always has its whole run, and its name is the scenario's with the next free number.
2. **What is sent.** `scene.rs` has all that stands still, as JSON, once for each start: solids, robots, sensors, script, pass conditions, and the route from a run ahead without sensors. `frame.rs` gets version 2: what is read as JSON, then the `f32` of the robots, the paths (a point for every 5 cm) and the beams. Both go through the one channel, which keeps their order.
3. **The view,** in `apps/ui`. `scene.ts` is split by what it draws: solids, robots as arrowheads of their size, paths, beams, frames. `camera.ts` has the six ways to look.
4. **The panels,** in React: the scene and its layers at the left, what is selected and the run at the right, the script, the pass conditions and the log in the dock. The sides fold away. The workspace menu joins the top bar.
5. **The controls:** speed, start again and record. At its end a run stands still and shows its verdict. `apps/desktop` takes the file's name, and has the gate's scenario built in for when there is none. `tools/app.py` passes the name on.
6. **The gate.** The window's test plays the route, records it and compares it with the runner. Then the records, the app's page, the `run-app` skill and the changelog.

## Commit points

- [x] `feat(shell): play a scenario behind the window`: step 1
- [x] `feat(app): draw the world, the robots and what they see`: steps 2 and 3
- [x] `feat(app): show the scene, its layers and its values`: step 4
- [x] `feat(app): add the speed, a new start and the recording`: step 5
- [ ] `test(app): hold the window's log to the runner's`: step 6

## Checks

- Places are in the world's frame, in metres and radians, measured from the frame's origin. Tests put the world 5 km out.
- In `just check`: the log's bytes, poses and beams against the simulation, a late scan, a solid of each shape. The front end reads frames and scenes that Rust stored.
- In `just check-app`: the gate, and a picture in both themes, in 2D and 3D.
- Measured and written down, not held to: the bytes of a frame, and the pictures a second.

## Next step

The fifth commit point. `tools/app.py check` also builds `thunderjaw-run`, and `window.test.ts` plays the route at 10 times real time, records it and compares it with a log of the runner. `THUNDERJAW_RECORDINGS` names the folder for a test. Then the records, `docs/app.md` and the `run-app` skill.

## In progress

Nothing.

## Decisions

- 2027-01-01, by the developer: the World view comes next, planned against the runner before it is merged, and built after.
- 2027-01-01, by the developer, with the plan: the World view is two branches, to watch and then to take part in, as proposed. Together they would not fit one plan, and the first alone closes the gate.
- 2027-01-01, proposed and told with the plan: every run is recorded in memory from its first step, and **Record** keeps it. A log has to begin before the first step, so a button that began one later would have to start the run again. A minute is 4.3 MB.
- 2027-01-01, proposed: recordings go to the app's own data folder. macOS asks before a program may write to Documents.
- 2027-01-01: what is read goes as JSON inside the frame. It is still `f64`, to the last digit, and a new value then needs no new place in the table. What is drawn stays binary.
- 2027-01-01: `stage.rs` and not `scene.rs`, for a `Scene` is what the simulator gives a sensor. It goes once for each window, and a new start keeps it. A third file, `watch.rs`, holds what is remembered to draw.
- 2027-01-01: a path has 4,096 points at the most. Then every second one goes, so an hour costs no more to draw than some minutes. The route looks 300,000 steps ahead.
- 2027-01-01: the grid is one square whose lines a shader draws, in place of fog and fixed lines. It serves any size of world, in 2D and 3D. In **Top**, the mouse makes the view **Free**.
- 2027-01-02: the scene lists each robot with its sensors, and leaves out the drawing's second list of the same as frames. A robot shows the last reading of each of its sensors too.
- 2027-01-02: **Record** can't be pressed a second time, for a recording is of the whole run. A new start begins a run that is not recorded, and leaves the old recording as one of a run that was stopped.
- 2027-01-01: the `Pacer` makes up for 250 ms at the most and lets part of a step wait. The shell's stand-in had 100 ms and refused it.
- 2027-01-01, tried outside the repository with the code of phase 7: paced unevenly at six speeds, the log had the runner's bytes each time. The 16 s of the route take 14 ms with a log and 2.4 ms without sensors, on an Intel Xeon at 2.3 GHz.

## Tried and dropped

Nothing.

## Open questions

None.
