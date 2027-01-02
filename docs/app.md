# The app

One Tauri desktop app ships as a free download, with four workspaces, one per stage of the loop, on one shared shell. Each workspace is a view onto the simulator: the Rust side runs the world and the algorithm, and the front end draws the result and sends input back.

| Workspace | What it shows | Crates behind it | Views, with the release each arrives in |
| --- | --- | --- | --- |
| Estimation | Targets moving under a chosen motion model, noisy measurements, filter estimates with covariance ellipses, and multi-target tracks with their associations. Swap the filter or the noise and watch the error change. | `filters`, `tracking`, `sim` | Localisation and Tracking (0.3.0), and Tracking in 3D (0.5.0) |
| Planning | A world to draw obstacles in, planners compared side by side on nodes opened, path length and time, and a robot that follows the chosen path under a tracking controller. | `planning`, `control`, `nav`, `filters`, `sim` | Race, Follow and Plants (0.4.0), the browser Planner race page (0.4.0), and 3D (0.5.0) |
| Mapping | A robot with a simulated lidar driving a world: the raw cloud, registration one iteration at a time, the occupancy map filling in, the pose graph and its loop closures, and estimate against ground truth. | `cloud`, `mapping`, `slam`, `nav`, `planning`, `sim` | Cloud, Registration and Map (0.9.0), SLAM (0.10.0) |
| Simulator | A 3D world with one or more robots and their sensors, a scenario editor, recording and replay, a legged robot walking under a trained policy with pushes and terrain to test it, and the connection that lets an outside system command the robots. | All, with `link` | World (0.2.0 in a first form, 0.6.0 in full), Walking (0.7.0), Editor and Connections (0.11.0) |

Workspace names are working titles. The app is not a published crate.

**Decided (21 December 2026).** Thunderjaw ships one app with four workspaces, Estimation, Planning, Mapping and Simulator, in place of four apps. One download shows every area and grows each release, and there is one installer, one signing setup and one update channel for each platform. Demos that cross areas, such as Errand, live in one place. Where this design says an area's app, it now means that workspace. How the workspace switcher looks was settled with the shell's layout (28 December 2026).

**Decided (20 December 2026):** Lab is a view in the shared shell, so every workspace has a Lab tab from 0.4.0, when thunderjaw-lab is published. Each workspace tunes its own algorithms there, and the view opens lab's record files, so runs from Python, the command line and CI show there too. The headline demos run in these views, as listed on the [demos page](demos.md).

**Decided (20 December 2026):** the Views column names each workspace's views. Every workspace also has the shared shell's Scenarios, Replay and Lab views. Each view's layout is a proposal, settled when work on its release starts. [Views of the app](views.md) has a drawing of each one.

**Decided (22 December 2026):** Scenarios, Replay and Lab are fixed tabs in every workspace's top bar. They sit at the right of the workspace's own views, set apart from them by a divider. The alternative, a scenario sheet opened from the scenario name and a replay mode of whichever view is open, was not taken. The divider is a thin line (28 December 2026). What Replay keeps of the workspace it was opened from is [below](#scenarios-and-replay).

### The shell

**Decided (28 December 2026).** The shell has the layout of [its drawing](views.md#shell-layout), which was made anew for 0.2.0.

- **Two side panels.** The scene and what is drawn of it are at the left, and what is selected and the run are at the right. Each folds away for a wider view. The dock below the view holds the script with its pass conditions, plots and the log.
- **The workspace switcher** is a menu at the left of the top bar. It lists only the workspaces that have a view, so 0.2.0 has the Simulator alone, with a first World view: one world, its robots, their paths and their lidar rays. The view is filled out in 0.6.0.
- **The tabs.** A workspace's own views come first, then a thin line, then Scenarios and Replay, and from 0.4.0 Lab.
- **Who drives.** The script drives a robot, or the person does by the arrow keys. Both give the same `Command`, and the log keeps both. The rest was settled as it was built (2 January 2027):
  - An arrow that is held down asks for half of the robot's top speed, and for all of it with Shift. A car's front wheels point where the arrow does, in reverse too. No key held means stop, and a window that loses the focus stops the robot as well.
  - A robot that is taken over loses the orders that the script still had for it. Given back, it gets those that are still to come. The run is the same up to that moment.
  - The run ends at the scenario's length, whoever drives, so its pass conditions mean what they did. The length is a setting, and a run that is over goes on once it is made longer.
- **Record keeps a whole run.** The log is taken down from the first step of every run, and **Record** writes it to a file in the app's own folder for data, whenever it is pressed. It is the log that the [runner](sim.md#recording-and-replay-recorder-replay) writes of the same scenario, whatever the speed. A minute takes 4 MB with one robot and a lidar of 360 beams. A new start leaves the recording as one of a run that was stopped. A run that is taken over or set otherwise while it is recorded goes on in a second recording.
- **A setting changed during a run** starts the run again with it. The run repeats the orders given by hand and catches up to the same moment. For a minute this takes 0.05 s with one robot and 0.11 s with three that have four sensors each, or 0.2 s and 1 to 2 s if they push against things all the while. The window stays usable, and says so after 0.3 s. What is on screen is therefore always what one scenario and those orders give, and can be saved as such. A sensor's setting leaves the robot where it was. A robot's own, such as its top speed, can put it somewhere else at that moment.
- **What can be set,** each by a slider (2 January 2027): a robot's top speed, and its fastest turn or its steering angle; a lidar's beams, range and noise, and a GPS's noise; by how much the wheels are taken for too large; any sensor's delay and share of lost readings; the run's length and its seed. The length can't end before the script does. One button sets everything back to what the file has, and **Start again** keeps it. The world, and where robots start and sensors sit, are for the scenario editor.
- **Run headless and compare.** One button runs the scenario again without the window, with the orders that were given. It says whether the two logs match, up to the step on screen if the run still goes, or names the first step where they part and what parted.
- **Plots** (2 January 2027). The dock has three for the selected robot: its speed and its turn, each ordered and true, and how far its wheel odometry and its GPS are off the true place. Each point is the value at its step. A plot has at most 1,024 points. In a longer run each stretch keeps its lowest and its highest, so no peak is lost.
- **Names and numbers.** Frames go by the names of the [conventions](conventions.md), and an angle is shown in radians, as a file has it, with degrees beside it where there is room.

### Scenarios and Replay

**Decided (28 December 2026).** Both have a drawing as they are in 0.2.0: [Scenarios](views.md#scenarios-in-020) and [Replay](views.md#replay-in-020).

- **Replay has the panels of the view it was opened from.** The scene and its layers stay at the left. At the right are the values of what is selected at the moment shown, then the recording: its scenario, seed, version, length and verdict. The timeline in the dock holds the orders, the collisions and the pass conditions.
- **Replay keeps the camera, the layers and what is selected** from that view. A recording of another scenario keeps only the layers, since its world and its robots are others.
- **The live run waits.** Opening Replay pauses it, and going back to the view finds it where it was.
- **A recording can be checked.** Replay runs it again and compares, or compares it with another log, and names the first step where the two part. The answers are those of the [runner](sim.md#recording-and-replay-recorder-replay)'s `--again` and `--compare`. The timeline marks that step, and one press goes there.
- **What Replay opens** (2 January 2027). In World, its tab plays back the run that is there, up to the very step it is at, and begins standing at that moment. Every recording opens from the lists, from the system's dialog or from the command line, and plays from its start. From Scenarios, the tab brings back what Replay had last.
- **Time stands still only where a log has the true poses,** every 20 ms and at its end (2 January 2027). What is read at leisure is then always from the log, and never worked out. While time passes, a robot goes in a straight line from one of these places to the next. In the four examples it is then drawn at most 3.3 mm off, in the step of a collision, and 0.1 mm otherwise. The line of the way that it drove is at most 4.5 mm off, for its points are from such steps too. A scan that was taken in between is drawn from a place on that straight line, and the plot of how far a sensor is off leaves such a reading out.
- **Any moment is there at once.** The log is read once as it opens, and up to 256 copies of what the view remembers are kept on the way. To go anywhere, Replay takes the copy before and reads on. Ten minutes open in 0.1 to 0.2 s and an hour in 0.6 s, and any moment of either is there within 10 ms.
- **The timeline** (2 January 2027) has the orders and the collisions of the selected robot, and each pass condition where it was decided. A log has only the verdict, so how a condition stood on the way is not shown. A press goes to that moment, and one close to a mark to the first moment that has it. In ten minutes a pixel is almost a second, so two buttons go to the mark before and to the next one. The space bar plays and pauses, the arrows go from one saved moment to the next, and Home and End to the ends.
- **What is ahead is known.** The dashed line is the way that each robot took, where World has the one the script should give. The plots show the whole run, with a line at the moment. They stand still, so they go to the window once and not with each frame.
- **Scenarios lists files:** the examples, one folder that the person chooses, and the recordings with their verdicts. A preview shows the world from above, the robots, the script and the pass conditions before anything runs. A file with a mistake is listed with the line and the reason, and a recording that was cut off is marked as one.
- **What a file shows** (2 January 2027) is the first sentence of the comment at its top, so a person's own files say it too. The lists are read anew whenever the view is shown and the window gets the focus. That takes less than 0.1 s with 500 files.
- **The preview is a second run** that stands at its start, drawn by the same code from the same messages as the one in the World view. **Run headless** plays it to its end as fast as the computer can, and the preview then has the path and how each condition came out. One press on a file previews it, and two open it.
- **Opening a file** ends the run before, with its recording. A file with a mistake is never opened, and leaves that run alone. While Scenarios is shown the run waits, and no key drives. Without a file to play the app starts here, with the first example in the preview and nothing playing.
- **A recording** shows its scenario and its verdict. Two presses on one play it back. Its scenario can be played anew as well, without the orders that were given by hand.
- **A run can be saved as a scenario** (2 January 2027). The file has what was set, and each order by hand as a line of the script, so it gives the same run in the window and from the command line. It is written anew, so the comments of the first file are gone. The app therefore always asks for a name.
- **Later.** The showcase worlds, the world generator and video export join in 0.4.0.

### Localisation

**Decided (1 January 2027).** The view has the layout of [its drawings](views.md#localisation), on the shell's panels.

- **Two panes, or one scene.** Two panes show a filter each on the same readings, and the title of a pane is a menu that picks its filter. A button puts every filter that runs into one scene, for a wider view and for all three at once.
- **Which filters run** is ticked at the left: the extended and the unscented Kalman filter and the particle filter. A plain Kalman filter refuses the robot's motion, which is not linear, and the error-state and complementary filters are for robots in space.
- **Settings.** At the right are those of the selected filter, then which sensors all filters use, then the sensor that is selected in the scene. How rough a sensor is belongs to the sensor, and how rough a filter takes it to be belongs to the filter. So a person can make a filter trust a sensor too much and watch what happens.
- **Two plots.** One is the error in metres. The other is surprise, which is how wrong a filter is for how sure it says it is, with a line that an honest one stays below in 95 of 100 cases. A filter that is overconfident shows there even while its error is small.
- **Pick up and move.** A button puts the robot down where the person clicks. The filters are not told. It gives the order that a [script](sim.md#the-script-and-the-pass-conditions) can give too, so the run can be saved with it.

### Tracking

**Decided (1 January 2027).** The view has the layout of [its drawing](views.md#tracking), on the shell's panels.

- **Two panes** show a tracker each on the same detections. The title of a pane is a menu that picks its solver, greedy or Hungarian. Everything else is set once for both, so a difference between the panes comes from the solver alone. There is no single scene with both, because they follow the same targets and would cover each other.
- **What is drawn.** Each track with its number, its gate, the last half second of detections, the true paths, and a ring where a target's number changed. Tracks that are not yet confirmed can be shown as well.
- **Settings.** At the right are the motion model, the filter and the numbers of the tracker: what the gate keeps, how often it expects to see a target and a false alarm, how sure it has to be of a track, and after how long without a detection a track is lost. Below them is the detector, with how often it really sees a target and raises a false alarm. So a person can tell the tracker something wrong and watch what happens.
- **The dock** lists the tracks with the target that each one follows, plots the swaps so far, and has the [score](tracking.md#track-management-trackrs-trackerrs) of both trackers side by side: swaps, missed targets, false tracks and the error.

### How an app is built

- **Simulation runs in Rust at a fixed step.** The front end never advances the world, so an app session and a headless run of the same scenario give the same result.
- **State crosses to the front end as binary frames.** Point clouds and maps are too large for JSON, so each frame is a packed buffer sent over a Tauri channel. Decided (26 December 2026): what is drawn, such as positions, clouds and maps, goes as `f32`, and what is read, such as times, estimates and errors, goes as `f64`. What is read is JSON at the front of the frame (1 January 2027), which keeps every digit and takes a new value without a new layout. What stands still, such as walls, settings and the script, goes before the frames, as JSON. The scripted route is found by a second run beside the first, so a window never waits for it, and may come later. A number that a view shows is worked out in Rust, never from drawn positions. A world far from its origin is shifted to a near one in Rust before it is cast.
- **A slow window never falls behind.** At most two frames are on their way at once, and the window says which one it drew. A computer that draws slowly shows fewer frames of the same run. Time passes as it does on the wall, and slower if the steps cannot keep up, so the window stays usable.
- **A frame has a layout with a version,** which Rust writes and the front end reads. The table of it is in `apps/shell/src/frame.rs`. The front end refuses a frame of another version, and one that is cut off.
- **The front end draws with WebGL in the webview.** It holds no simulation logic. Where WebGL is missing, the view says so and the rest of the window works.
- **The app has three parts** (decided 1 January 2027). `apps/shell` is an unpublished Rust crate that plays a scenario with the simulator's `Run` and `Pacer` ([simulator](sim.md)), keeps its log, gives out the orders of a person, changes settings, and has the frame encoding and the rules for which frame goes when. It knows nothing of Tauri. `apps/ui` is the front end, in TypeScript, with the 3D view, the plots and the parameter panels. `apps/desktop` is the Tauri window that joins them, with the few commands that the front end may call. The panels are built with React (decided 1 January 2027), and the 3D view draws with three.js, since rendering is not the subject (decided 21 December 2026).
- **The real window is tested** on Linux, Windows and macOS (decided 1 January 2027). A test starts the app, looks for the scene's colours in a picture of it and presses its buttons. It also records the route behind the gate of 0.2.0, and compares that with the runner's log. It talks to a WebDriver server inside the app, which only a build for the test has. The app that people start is opened as well, and must listen on no port.
- **Every app view is also a test.** The scenario behind a view runs headless in CI with a fixed seed and checks a number, such as final position error.

**Decided (21 December 2026).** CI runs in three tiers. Fast gates and checks run on each change. The gates that need MuJoCo, the lab sweeps and the gates that use the quadruped's private loop run nightly, the last in the private CI. Policy training and the regeneration of headline demo videos run once per release. Which gate sits in which tier is a proposal, settled release by release.

**Decided (22 December 2026).** Demos and gates are checked in three ways, each named for what it is. Fixed-seed regression checks run on every change and compare with stored values, so a difference means the code changed. Statistical acceptance checks run nightly or before a release on fresh seeds against a stated rule, such as at most 3 failures in 100. A threshold comes from a requirement, or from a baseline sweep plus a stated margin, never from the sweep's own extremes. The rule's numbers, the margins, and what a scenario stores beside each threshold (its measure, seed list, rule, baseline figures and code version) are proposals, settled when the first demo threshold is set at 0.4.0.

**Decided (22 December 2026).** The dynamics gates come in two classes. Gates free of contact (free fall, a pendulum, a swinging leg) are compared with MuJoCo at a tight tolerance. Gates with contact (drop, stand, trot) are physical measures with bands, such as rest height and settling time, because no two engines give the same trajectory in contact. The reference runs use MuJoCo from its official Python package, 4.2.0 today, in the nightly tier, so no Rust crate links MuJoCo. Decided (24 December 2026): the tolerance is 1e-9 m and rad over 1,000 steps, the energy gate asks for MuJoCo's energy at the same step and an error that halves with the step, and every reference run pins MuJoCo 4.2.0 and its options. Decided (24 December 2026): with the soft solver, contact runs are compared as well, to 1e-7 over 400 steps, and with the hard one only over a short window from a shared state. A proposal, settled when 0.6.0 starts: the bands.

### Colours

**Decided (17 December 2026).** The app has three accent colours, a signature cyan, a dark rose pink and an indigo, in a light and a dark theme.

| Colour | Light theme | Dark theme | Role |
| --- | --- | --- | --- |
| Signature cyan | \#0598bc | \#22d3ee | What is selected or live: the planned route, the selected item, focus rings, link underlines |
| Dark rose pink | \#b3245c | \#e4608f | Headings and controls: section headings, buttons, filter chips, sliders, emphasised words |
| Indigo | \#5560a8 | \#8f9be6 | What an algorithm has explored: the cells a search opened, wheel tracks, marks on the ground |
| Text on cyan | \#14202b | \#0f161c | Text and edges drawn on top of a cyan fill |

Every workspace takes the palette. The workspaces share one shell and one front-end package, so the colours are set once in the shared package. The neutral colours below go with them.

| Neutral | Light theme | Dark theme |
| --- | --- | --- |
| Background | \#eef1f4 | \#0f161c |
| Panel | \#e2e7ec | \#151e26 |
| Text | \#14202b | \#e4eaf0 |
| Muted text | \#536373 | \#8d9cab |
| Rules and grid lines | \#c3ccd5 | \#2a3742 |
