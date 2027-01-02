# Plan: `claude/project-thread-v2ijy6`

**Status:** Agreed 2027-01-02

**Part of:** G10 and G15 of [0.2.0](../../milestones/0.2.md), phase 3 of the [app's roadmap](../../roadmaps/app.md)

## Objective

A person takes part in the run that the World view shows. They drive a robot with the arrow keys, change settings while it goes, see plots, and check the run against one without the window. What is on screen always follows from one scenario and the orders in its log.

## Scope

- **In:** what [the shell](../../../docs/app.md#the-shell) has under "Who drives", "A setting changed during a run" and "Run headless and compare", and the **Plots** tab.
- **Out:**
  - Opening and saving scenario files (phase 4), and Replay (phase 5).
  - Going sideways by key, a gamepad, and keys of one's own.
  - Settings of the world, of where a robot starts or a sensor sits, and adding either: the editor, in 0.11.0.

## Acceptance criteria

1. A run that is taken over at any moment is the same up to then. `rerun` of its log finds it the same, also with several orders before one step and after a return to the script.
2. After any setting is changed at any moment, the run has the fingerprint, and at its end the log's bytes, of a fresh run of the changed scenario with the same orders.
3. In the real window, a held key drives the robot and its release stops it. Keys never drive while a slider, a list or a text field has the focus, and a window that loses the focus stops the robot.
4. A run catches up in slices of 10 ms, so the window stays usable, and keys pressed meanwhile act at the moment that it returns to.
5. **Run headless and compare** finds a run the same as far as its log goes, and names the first step that differs in an altered log.
6. Each point of a plot is the simulation's value at its step. A plot has at most 1,024 points, and its highest and lowest values are among them.
7. The gate's comparison still passes.

## Approach

1. **Orders by hand,** in `apps/shell`. `hand.rs` keeps each order with its step. `Live` gives them out as the run comes to that step, so a live run and one that catches up go the same way. `Live::hand_over` takes a robot from the script: the orders that the script still had for it leave the scenario, it is told to stop, and the run starts again. Given back, it gets the later ones again.
2. **Catching up,** in `live.rs`: the last frame stays until the run is there. After 300 ms the window says that it catches up. If the run before was being recorded, the new one is too, in a file of its own.
3. **The keys,** in `apps/ui/src/keys.ts`. The stage has, for each robot, the `Command` for every combination of arrows, with and without Shift, worked out in Rust: half of its top speed, or all of it. The window sends it by `tell`. A car's wheels point where the arrow does, in reverse too. The keys drive the selected robot, if the person has it.
4. **Settings,** in `apps/shell/src/setting.rs`: one table for each kind of robot and sensor has a setting's name, unit, range and place in the scenario. The panels' facts come from it too. `Live::set` changes one, and `Live::as_in_the_file` all of them back. Sliders act when they are let go.
5. **Comparing,** in `check.rs`: `Replay::rerun` of the log so far, on a thread of its own.
6. **Plots,** in `apps/shell/src/plot.rs` and `apps/ui/src/Plots.tsx`: speed and turn, ordered and true, and how far the wheel odometry and the GPS are off. They go as `f32` with the frame, for the selected robot and only while the tab is open. Drawn as SVG.

## Commit points

- [x] `feat(shell): take a robot over from the script, and catch up`: steps 1 and 2
- [x] `feat(app): drive a robot by the arrow keys`: step 3
- [x] `feat(app): change settings while a run goes`: step 4
- [x] `feat(app): run again without the window, and compare`: step 5
- [x] `feat(app): plot how a robot drives and how far its sensors are off`: step 6
- [x] `docs: show how to take part in a run`: the app's page, the roadmap, the milestone, the changelog and the `run-app` skill

## Checks

- Errors of sensors are in metres in the world's frame. Odometry counts from where the robot started.
- In `just check`: criteria 1, 2, 4, 5 and 6, each on `route.toml` and `everything.toml`, at moments from a fixed seed. Every setting of the table is set to both ends of its range, and the scenario still builds.
- In `just check-app`: criteria 3 and 7, and each new button once.
- Measured: the time to catch up, and the bytes of a frame with plots.

## Next step

The `finish-branch` skill. Then ask the developer about the pull request.

## In progress

Nothing.

## Decisions

- 2027-01-02, by the developer: the plan is agreed, with the three plots that it names. The scenario's length also ends a run that is driven by hand, and becomes a setting. The pass conditions then mean what they did, and a run that is over goes on once it is made longer. A run without an end, whose conditions are never decided, was the alternative.
- 2027-01-02, proposed: no key held means stop. A robot that kept its last order would drive on while the person looks elsewhere.
- 2027-01-02, proposed: these can be set, each by a slider. A robot's top speed and its fastest turn, or a car's steering angle. A lidar's beams, range and deviation, and a GPS's deviation. By how much the wheels are taken for too large. For every sensor, its delay and its share of lost readings. For the run, its seed and its length. The drawing of 28 December has the first four and the seed.
- 2027-01-02, proposed: **Start again** keeps the settings and who drives, and forgets the orders given by hand.
- 2027-01-02, proposed: a run that is taken over while it is recorded goes on in a second recording. Otherwise a person who pressed **Record** first would lose what they then drove.
- 2027-01-02: orders stay `core`'s `Command`, as G10 asks. Sending the keys themselves, for Rust to turn into orders, was the alternative and would be a second kind of order.
- 2027-01-02: the window passes on one order at a time. Tauri works on several at once, so a release could overtake the press before it, and the robot would drive on.
- 2027-01-02: the dice take the next seed. Any two seeds give errors that have nothing in common, and nothing here draws from a global generator.
- 2027-01-02: **Run** stays in sight at the bottom of the side, as in the drawing, while what is above it scrolls. A setting refuses what its slider has no place for, and the length none that ends before the script.
- 2027-01-02: speed is without its direction, as in the panel, and how far a sensor is off is on the level. The marks of the axes are worked out in Rust with the points.
- 2027-01-02, measured on a cloud machine with four cores: a minute by hand with 240 orders, in a release build, catches up after a setting in 0.06 s on `route.toml` and 0.28 s on `everything.toml`, and is compared in 0.07 s and 0.30 s. With its plots a frame has 37 kB in place of 14, and takes 0.03 ms to make. Without a graphics card the window draws 26 pictures a second with them, and 32 without.
- 2027-01-02, tried outside the repository with the code on `main`: a minute by hand with 240 orders, much of it against walls, catches up in 0.40 s on `route.toml` and 0.41 s on `everything.toml`. Running its log again takes 0.41 s and 0.45 s, and finds it the same. A log is written once a second, so a run that still goes is compared up to its last whole second.
- 2027-01-02: the drawing of 28 December names the plots and does not show them. A drawing of them from a real run was made for the developer.

## Tried and dropped

Nothing.

## Open questions

None.
