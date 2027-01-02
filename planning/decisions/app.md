# Decisions: App

Choices that constrain later work, newest first. This file covers the app: its workspaces, views, colours, platforms and installers. To change one, add a new entry that says what it replaces and why. Do not edit or argue an old one.

Entries up to 2026-12-26 were made while the design was written, before this repository held it. Each is the developer's own decision unless it says a proposal was accepted, and each keeps the wording it was recorded in, with its reason in its own sentences and any later change noted inside it. What an entry leaves as a proposal is settled when its release opens.

2027-01-02 · In World, the Replay tab plays back the run that is there, and stands at the moment that World shows. Any other recording opens from Scenarios, from the system's dialog or from the command line, and two presses on one in a list play it back. So far they played its scenario anew, which a button still does. Accepted by the developer, with the plan of the branch.

2027-01-02 · Replay stands still only on moments for which the log has the true poses, every 20 ms and at its end, and a robot goes straight from one to the next while time passes. What a person reads at leisure is then always from the log, and only what is drawn can go through a place in between. Without the steps in between, slow motion at 0.1× would show five pictures a second. To simulate the run again for them was the alternative. That would show what this version does and not what the log holds, and could never work for a real robot. Accepted by the developer, with the plan of the branch.

2027-01-02 · The timeline shows how each pass condition came out and not how it stood at the moment, because a log has only the verdict. The buttons beside Play go to the mark before and to the next one, since a mark in a long recording is narrower than a pixel. Accepted by the developer, with the plan of the branch.

2027-01-02 · A run is saved as a scenario with the orders by hand as lines of its script, so that the file gives the whole run again and not only its settings. Saving the settings alone was the alternative. The simulator writes the file anew and no comment survives that, so the app always asks for a name. Accepted by the developer, with the plan of the branch.

2027-01-02 · Without a file the app starts on Scenarios, with an example in the preview and nothing playing. So far it played the scenario of the gate. The run waits while Scenarios is shown, as it was decided for Replay on 28 December 2026. Accepted by the developer, with the plan of the branch.

2027-01-02 · What a scenario shows is the first sentence of the comment at the top of its file. The format needs no new field, and a person's own files say it as the examples do. A field in the format, and a list in the app for the examples alone, were the alternatives. Accepted by the developer, with the plan of the branch.

2027-01-02 · The dialogs in which a person picks a file, a folder or a name are the system's own, through Tauri's `tauri-plugin-dialog`. Only Rust opens them, so the front end gets no right to any file and names one by its list. The plugin asks for Rust 1.94, which the app then needs to be built, while the crates keep their promise. Accepted by the developer, with the plan of the branch.

2027-01-02 · A run that a person drives still ends at the scenario's length, and the length is a setting. Its pass conditions then mean what they did, and a run that is over goes on once it is made longer. A run without an end, whose conditions are never decided, was the alternative. Accepted by the developer, with the plan of the branch.

2027-01-02 · Who takes a robot over from the script changes the scenario, as a setting does: the orders that the script still had for that robot leave it, and the run starts again and catches up. What is on screen then follows from one scenario and the orders in its log, so a log repeats by itself and a scenario that is saved needs no list of who drove when. An order that wins over the script's, which the simulator and its log would have to know of, was the alternative. A recording under way goes on in a second file, since a log holds one scenario. Accepted with the plan of the branch.

2027-01-02 · A robot that a person drives stops when no arrow is held, and when the window loses the focus. One that kept its last order would drive on while the person looks elsewhere. Half of its top speed is what an arrow asks for, and Shift asks for all of it, so that a fast robot can still be steered by key. Accepted with the plan of the branch.

2027-01-01 · The Tracking view shows two trackers side by side that differ in their solver only. Its demo, Crossing targets, has two rows of four walkers that pass through each other, in place of single walkers. With those both solvers swapped numbers equally often, 0.22 and 0.20 a run, because the decided tracker counts where a target is going. With the rows it is 6.4 against 2.0. Keeping the single walkers and comparing something else, and a button for one scene as in Localisation, were the alternatives. Proposal accepted.

2027-01-01 · The Localisation view shows two filters side by side, and a button puts every filter that runs into one scene. Side by side, particles and estimates never cover each other. One scene gives a wider view and takes all three filters at once. The price is a second way of drawing to keep in step. Two panes alone, which was the proposal, and one scene alone were the alternatives. The rest of the layout was shown beside the card with no objection: the shell's panels, the filters that fit a robot on the ground, a plot of surprise, and how rough a filter takes a sensor to be as a setting of the filter.

2027-01-01 · The app's front end is built with React, for its panels and bars, while the view is drawn outside it with three.js. React is the most widely known, and has the most ready-made parts for the panels, plots and lists to come. Svelte, which was the proposal because it sends less code to the window and needs less of it, and TypeScript with no framework were the alternatives.

2027-01-01 · What runs behind the window is a crate of its own, `apps/shell`, that knows nothing of Tauri, and `apps/desktop` holds only the window and its commands. The frames, and which goes when, are then tested without a web view, by `just check`. This changes the design's wording, by which the shared crate held the Tauri commands too. The shell also turns real time into steps and carries out the clock's commands, but only until the simulator has the `Clock` and the `Pacer` that were decided on 22 December 2026, which `link` needs as well. Both app crates are members of the one workspace, with one lock file, so the app and a run without a window use the same versions and can give the same bits. The price is a longer lock file, and that commands for the whole workspace leave the window out, because Tauri asks for Rust 1.92 and the crates promise 1.89. A workspace of its own for the app was the alternative. Proposal accepted.

2027-01-01 · The window is tested through a WebDriver server inside the app, `tauri-plugin-wdio-webdriver`, behind a feature that only the test turns on. One test then runs on Linux, Windows and macOS. What people start has no such server and opens no port, which `just check-app` checks. Tauri's own `tauri-driver`, which has no macOS, was the alternative. Proposal accepted.

2027-01-01 · What a view reads goes as JSON at the front of each binary frame, and what stands still, such as walls, settings and the script, goes as JSON before the frames. It is still `f64`, to the last digit, as decided on 26 December 2026. Every later view adds values, and a new one then needs no place in a table that two languages have to agree on. The price is about 1 kB a frame for one robot, against some 200 bytes as plain numbers. A packed table for what is read, as the first frames had, was the alternative. What is drawn stays packed. Proposed in the pull request of the branch.

2027-01-01 · Every run that is watched is recorded in memory from its first step, and **Record** keeps that in a file. A log has to begin before the first step, so the button would otherwise have to start the run again, and a person often knows only later that a run is worth keeping. The price is 4 MB of memory a minute. Recordings go to the app's own folder for data, where it may write without asking, while macOS asks the person before a program writes to Documents. Proposal accepted, with the plan of the branch.

2026-12-28 · A setting that is changed during a run starts the run again with it, repeats the orders given by hand and catches up to the same moment. What is on screen then always follows from one scenario and those orders, which can be saved and run anywhere. The price is that a robot whose own settings changed may stand somewhere else at that moment, and that long runs with heavy physics will take longer to catch up. Changing it from that moment on, with the change kept in the log, and locking the settings while a run goes were the alternatives. Proposal accepted.

2026-12-28 · Replay has the same panels as the view it was opened from, and keeps its camera, its layers and what is selected, while the live run waits where it was. A recording is opened to find out why something happened, and that takes a robot's values and the layers. A wide player, with 240 px more for the view, a camera of its own and nothing kept, was the alternative. Scenarios lists the examples, one folder of the person's own and the recordings, with a preview. This settles what the entry of 22 December 2026 on the fixed tabs left open. Proposal accepted.

2026-12-28 · The app's shell has two side panels that fold away, the scene at the left and the settings and the run at the right, with the dock below the view. One side panel, which gives the view 240 px more but already scrolls with a single robot, was the alternative. The workspace switcher lists only workspaces that have a view, so 0.2.0 shows the Simulator alone, with a first form of the World view that was planned for 0.6.0. The first public installers, at 0.4.0, then show it as well, where the Simulator was to join them at 0.7.0. A thin line sets the fixed tabs apart. A robot is driven by the script or by the person at the arrow keys, and one button runs the scenario again without the window and compares the logs. Proposal accepted.

2026-12-28 · 0.2.0 promises its users that a finished run plays back in the app, so the Scenarios and Replay views join its goals. The design had both views in 0.2.0, but no goal named them. Moving playback to 0.3.0, for a smaller 0.2.0, was the alternative, and runs would then only be recorded and compared by a command. This was settled with the release's other promises, which are in its [milestone](../milestones/0.2.md). Proposal accepted.

2026-12-26 · A frame sent to the app carries what is drawn in f32 and what is read in f64. Positions, clouds and maps are drawn, and three.js takes no f64 array. Times, estimates and errors are read, in panels and plots. f32 halves the data and places a point to 0.06 mm at a kilometre from the origin. Two rules come with it: a number that a view shows is worked out in Rust and never from drawn positions, and a world far from its origin is shifted to a near one in Rust before it is cast. f64 for everything, which is simpler and takes twice the bytes, and f32 for everything were the alternatives. Proposal accepted.

2026-12-22 · Until its builds are signed the app has no updater and shows a link when a new version is out. The macOS builds are ad hoc signed from 0.4.0. Self-update from 0.4.0 through Tauri's updater was the alternative. The route for signing the Windows builds is chosen when signing work starts, before 1.0.0. This adds to the entry of 21 December 2026 on platforms, where unsigned means without a developer certificate. Whether the app updates itself once its builds are signed is not decided. Published checksums and screenshots of the first-launch dialogs stay a proposal.

2026-12-22 · Scenarios, Replay and Lab are fixed tabs in every workspace's top bar, at the right of the workspace's own views and set apart from them by a divider. The alternative was a scenario sheet and a replay mode of the open view. The divider's look and what Replay keeps of the workspace it was opened from stay a proposal.

2026-12-21 · The gym gets no view of its own: from 0.8.0 its training runs are written as lab records and plotted in the Lab view, and the Walking view plays the trained policy.

2026-12-21 · The app ships for Windows, macOS and Linux from 0.4.0, unsigned at first, and its Windows and macOS installers are signed (macOS also notarised) before 1.0.0.

2026-12-21 · The app's source is licensed MIT OR Apache-2.0, the same as the crates, so the private quadruped loop can still be built into the downloads later.

2026-12-21 · Thunderjaw ships one app with four workspaces (Estimation, Planning, Mapping, Simulator) in place of four apps: one installer, one signing setup and one update channel per platform. Earlier entries that name an area's app now mean its workspace.

2026-12-21 · The apps' 3D views draw with three.js rather than a renderer written for the project, since rendering is not the subject.

2026-12-21 · The apps never run MuJoCo: where a view shows it beside Thunderjaw, it plays a run the reference harness recorded with the same seed and scripted inputs.

2026-12-20 · The app page names each app's views, with the release each arrives in. Their layouts are settled when work on each view's release starts.

2026-12-20 · Lab is a view in the shared shell, a tab in every app from 0.4.0, when thunderjaw-lab is published. It opens lab's record files, so runs from Python, the command line and CI show there too.

2026-12-20 · Each headline demo runs in a set view: H1 in the Planning app (Planner race, then Follow) and on the browser page, H2 in the Simulator's Walking view, H3 and H5 as scenarios in its World view, H4 in the Mapping app's SLAM view, H6 in the Simulator's Connections view.

2026-12-19 · The Planner race runs in the browser at the 0.4.0 launch, built on the wasm32 builds and hosted as a page.

2026-12-19 · Video export from Replay in the shared app front end from 0.4.0; CI regenerates every headline demo video headlessly, once per release since 21 December 2026.

2026-12-17 · The app's UI uses a signature cyan and a dark rose pink, with accent and neutral colours chosen to go with them. All four apps take the palette, and each colour keeps one role.
