# Views of the app

A drawing of each view of the app, in the workspace it belongs to. The [app page](app.md) says what each workspace is for and which release each view arrives in, and the [demos page](demos.md) describes the demos the views run.

Read the drawings as wireframes:

- **A layout is a proposal until its release opens.** Those of the shell, Scenarios and Replay in 0.2.0 and of Localisation and Tracking in 0.3.0 are settled, and their drawings show them. Where each headline demo runs is decided.
- **The numbers are samples.** Figures on screen are there for layout. A pass threshold in square brackets is not set yet: the Lab views show how thresholds will be measured.
- **They show the design as it stood on 22 December 2026**, except those five. Three were drawn on 28 December, and the two of 0.3.0 on 1 January 2027. Where a later decision differs from a drawing, the decision holds.

Each drawing is kept twice in [`views/`](views/). The image is what this page shows, in the dark theme, and it is stored with Git LFS. The HTML file beside it is the drawing itself: it opens in a browser from a clone of the repository, its theme button switches to the light theme, and its tabs lead to the other drawings. The HTML files ask Google Fonts for their three typefaces, and fall back to the system's fonts without a connection.

## Shared shell

Every workspace sits in one shell, so these views are the same everywhere.

### Shell layout

From 0.2.0, as [decided on 28 December 2026](app.md#the-shell). The numbers mark: 1 the top bar, with the workspace switcher, the views, the scenario, the run controls, simulation time, record and theme; 2 the scene, and what is drawn of it; 3 the view, in 2D or 3D; 4 the settings of what is selected; 5 the dock, with script, plots and log; 6 the status bar; 7 who drives, the script or the person, whose orders go the same way as an outside system's. A thin line sets Scenarios and Replay apart from the workspace's own views, and Lab joins them in 0.4.0.

![Shell layout: a drawing of the view](views/shell-layout.png)

As HTML: [`shell-layout.html`](views/shell-layout.html)

### Scenarios in 0.2.0

As [decided on 28 December 2026](app.md#scenarios-and-replay): the examples, a folder of the person's own and the recordings, with a preview of what is selected. A file that is refused says why, with the line. As built (2 January 2027), the examples keep their names in the repository, the scenario's name in the top bar is no menu, and in place of the last run the preview says how **Run headless** ended.

![Scenarios in 0.2.0: a drawing of the view](views/shell-scenarios-0.2.png)

As HTML: [`shell-scenarios-0.2.html`](views/shell-scenarios-0.2.html)

### Replay in 0.2.0

As [decided on 28 December 2026](app.md#scenarios-and-replay): the panels of the World view, with a timeline in the dock and the recording's facts at the right. As built (2 January 2027), the recording's name in the top bar is no menu, and its file is given in place of the scenario's, which a log does not name. Nor does a log say when it was made.

![Replay in 0.2.0: a drawing of the view](views/shell-replay-0.2.png)

As HTML: [`shell-replay-0.2.html`](views/shell-replay-0.2.html)

### Scenario browser

From 0.4.0, a proposal for what joins Scenarios: the showcase worlds and the world generator. Opens every demo. The four showcase worlds are fixed seeds of the world generator (decided 19 December 2026). Which demos use which world is a guess.

![Scenario browser: a drawing of the view](views/shell-scenarios.png)

As HTML: [`shell-scenarios.html`](views/shell-scenarios.html)

### Replay and video export

Video export joins Replay in 0.4.0 (decided 19 December 2026). Where its settings go beside Replay's own panels is settled then. The timeline marks events and pass checks from the scenario script.

![Replay and video export: a drawing of the view](views/shell-replay.png)

As HTML: [`shell-replay.html`](views/shell-replay.html)

## Estimation workspace

### Localisation

0.3.0, as [decided on 1 January 2027](app.md#localisation). Runs Lighthouse. What is drawn comes from a run of the trial code with seed 11, 0.6 s after the robot was picked up and put down elsewhere. The particles stand in three places that fit what the beacons say, and the EKF is still sure of the old one. A button changes between two panes, with a filter in each, and one scene with every filter that runs.

![Localisation in two panes: a drawing of the view](views/estimation-localisation.png)

![Localisation in one scene: a drawing of the view](views/estimation-localisation-one-scene.png)

As HTML: [`estimation-localisation.html`](views/estimation-localisation.html) and [`estimation-localisation-one-scene.html`](views/estimation-localisation-one-scene.html)

### Tracking

0.3.0, as [decided on 1 January 2027](app.md#tracking). Runs Crossing targets: the greedy solver (nearest neighbour) against the Hungarian (global nearest neighbour) on the same detections. What is drawn comes from a run of the trial code with seed 48, one in which the Hungarian solver kept every number. A ring marks where a number changed. Following targets through crossings is also part of the 0.3.0 gate.

![Tracking: a drawing of the view](views/estimation-tracking.png)

As HTML: [`estimation-tracking.html`](views/estimation-tracking.html)

## Planning workspace

### Planner race (H1)

0.4.0, headline demo H1. The searches drawn here are real A\*, Theta\*, RRT, RRT\* and PRM runs on this world, after the rose wall was dropped.

![Planner race (H1): a drawing of the view](views/planning-race.png)

As HTML: [`planning-race.html`](views/planning-race.html)

### Follow

0.4.0. The second half of H1: drive the winner. Roadblock runs here from 0.9.0. The Navigator's states run across the top.

![Follow: a drawing of the view](views/planning-follow.png)

As HTML: [`planning-follow.html`](views/planning-follow.html)

### Plants

0.4.0. Runs Balance: LQR against PID on the same cart-pole and the same shove.

![Plants: a drawing of the view](views/planning-plants.png)

As HTML: [`planning-plants.html`](views/planning-plants.html)

### 3D planning

0.5.0, moved from 0.4.0 (decided 21 December 2026). Runs Drone slalom: 3D Theta\* on a 3D grid of the true world, with the quadrotor flying on its error-state EKF pose. The voxel map takes over in 0.9.0.

![3D planning: a drawing of the view](views/planning-3d.png)

As HTML: [`planning-3d.html`](views/planning-3d.html)

### Browser Planner race

A web page, not a view of the app. It goes up at the 0.4.0 launch (decided 19 December 2026), on the `wasm32` builds, and narrows to a phone layout.

![Browser Planner race: a drawing of the view](views/web-planner-race.png)

As HTML: [`web-planner-race.html`](views/web-planner-race.html)

## Mapping workspace

### Cloud

0.9.0, the first half of the workspace. Each `thunderjaw-cloud` step, one at a time. The same steps feed the Crowd demo.

![Cloud: a drawing of the view](views/mapping-cloud.png)

As HTML: [`mapping-cloud.html`](views/mapping-cloud.html)

### Registration

0.9.0. ICP stepped one iteration at a time, scored against ground truth.

![Registration: a drawing of the view](views/mapping-registration.png)

As HTML: [`mapping-registration.html`](views/mapping-registration.html)

### Occupancy map

0.9.0. The map built from known poses, which is the 0.9.0 gate.

![Occupancy map: a drawing of the view](views/mapping-map.png)

As HTML: [`mapping-map.html`](views/mapping-map.html)

### SLAM (H4)

0.10.0, headline demo H4, Explorer. Closing the loop is part of it. Lost robot, which finds the robot on a known map, runs in the same view on the same office floor.

![SLAM (H4): a drawing of the view](views/mapping-slam.png)

As HTML: [`mapping-slam.html`](views/mapping-slam.html)

## Simulator workspace

### World

From 0.6.0 as drawn here. Its first form, from 0.2.0, is the view in the [shell's drawing](#shell-layout). Any scenario with many robots. Runs Pose puppet, posing the quadruped by inverse kinematics.

![World: a drawing of the view](views/simulator-world.png)

As HTML: [`simulator-world.html`](views/simulator-world.html)

### Walking (H2)

0.7.0. Runs H2, Shove test, beside a recorded MuJoCo run, and Two-way trot from 0.8.0.

![Walking (H2): a drawing of the view](views/simulator-walking.png)

As HTML: [`simulator-walking.html`](views/simulator-walking.html)

### Scenario editor

Completed in 0.11.0. Until then, demo scenarios are TOML files on generated worlds, or built from Python from 0.5.0 (decided 21 December 2026). It shows script lanes and pass conditions. The lanes are a guess at the script's shape.

![Scenario editor: a drawing of the view](views/simulator-editor.png)

As HTML: [`simulator-editor.html`](views/simulator-editor.html)

### World, Crowd scenario (H3)

0.9.0, headline demo H3, run as a scenario in the World view (decided 20 December 2026).

![World, Crowd scenario (H3): a drawing of the view](views/simulator-crowd.png)

As HTML: [`simulator-crowd.html`](views/simulator-crowd.html)

### World, Errand scenario (H5)

0.10.0, the capstone, H5. The loop panel lists every part in play, ending in the velocity command the gait follows. The points of its 3D lidar in a band above the ground become the 2D scan that SLAM matches, so the yard can slope (decided 21 December 2026).

![World, Errand scenario (H5): a drawing of the view](views/simulator-errand.png)

As HTML: [`simulator-errand.html`](views/simulator-errand.html)

### Connections (H6)

0.11.0, headline demo H6, Fleet. A Python script drives three robots through link, with the shared frontier board (decided 19 December 2026).

![Connections (H6): a drawing of the view](views/simulator-connections.png)

As HTML: [`simulator-connections.html`](views/simulator-connections.html)

## Lab

Lab is a view of the shared shell, a tab in every workspace, from 0.4.0, when `thunderjaw-lab` is published (decided 20 December 2026).

### Tuning run

Drawn in the middle of a run: CMA-ES tuning RRT for the Planner race over 64 generated worlds. The scores come from a real CMA-ES run on a stand-in objective. The view reads lab's record files, so runs from Python, the command line and CI open here too. From 0.8.0 it also plots gym training runs, as reward and episode length over steps (decided 21 December 2026).

![Tuning run: a drawing of the view](views/lab-tuning.png)

As HTML: [`lab-tuning.html`](views/lab-tuning.html)

### Pareto search and thresholds

0.9.0, when Pareto search arrives. It tunes the Crowd demo's dynamic window weights, then sweeps the chosen setting over 200 seeds to measure the baseline for its pass thresholds, since thresholds come from lab sweeps (decided 20 December 2026). There are three kinds of check (decided 22 December 2026): fixed-seed regression checks run on every change, a stated rule on fresh seeds runs nightly, and a threshold comes from a requirement or from a baseline plus a stated margin. The rule's numbers and the margins shown are samples.

![Pareto search and thresholds: a drawing of the view](views/lab-pareto.png)

As HTML: [`lab-pareto.html`](views/lab-pareto.html)
