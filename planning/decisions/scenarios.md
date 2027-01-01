# Decisions: Scenarios, runs and logs

Choices that constrain later work, newest first. This file covers what `thunderjaw-sim` reads, plays and writes: scenarios, scripts, pass conditions, runs and logs. The world, the robots and the sensors are in [sim](sim.md), where the entries up to 2026-12-28 stood first. To change one, add a new entry that says what it replaces and why. Do not edit or argue an old one.

Entries up to 2026-12-26 were made while the design was written, before this repository held it. Each is the developer's own decision unless it says a proposal was accepted, and each keeps the wording it was recorded in, with its reason in its own sentences and any later change noted inside it.

2027-01-01 · A robot whose file gives it no body gets one that fits its kind and its size: round for two wheels and for one that goes any way, a box over both axles for a car. A saved file has it written out. The sketch of 22 December 2026 gave every robot the same small cylinder, which on a car stands over the rear axle and lets the front go through walls. Refusing a robot without a body would cost a line in every file. Proposal accepted.

2027-01-01 · `sim` always needs `serde` and `toml`, and has no feature for them. Files are what the crate is for, `toml` was planned as a plain dependency and cannot do without `serde`, and a feature would be one more way to build and test it. The crates that only offer `serde` for their types keep it optional. Proposal accepted.

2027-01-01 · A script holds `core`'s `Action`, as an app's controls and a program outside send it. The sketch had a type of its own for the sake of goals, which a file writes in another way. It can come with them in 0.4.0, and the files written until then stay as they are. Proposal accepted.

2027-01-01 · A verdict can be trusted or is not given. A run cannot be stepped past its end, which would change its verdict afterwards. Two pass conditions cannot have one name. A value that is not a number fails its condition, where in the trial code it passed one that has to hold always. And a run that checked nothing has not passed, so that a test never rests on an empty list; the runner can still say that there was nothing to check. Proposal accepted, but for the last, which was added as it was built.

2026-12-28 · A log is laid out as in the sketch of 22 December 2026, a header that a person can read, blocks of about a second with a checksum each and an index at the end, and now also keeps the verdict. Without the verdict, showing whether a run passed would mean simulating it again, which no real robot's log allows. The start of a log, with the version that wrote it, never changes, so any version can say why it refuses one. A log that was cut off is said to be cut off, and the runner compares two logs. Compressing the blocks with LZ4, which takes a third off or more, for one more dependency, and leaving the verdict out were the alternatives. Compression can still join under a new format number. Proposal accepted.

2026-12-28 · A scenario file keeps its script as one list, each entry with a time, a robot and an order, and its pass conditions as another, as in the sketch of 22 December 2026. What could only be a mistake is refused before the run starts: a pass condition without a limit, or with one that is not finite or that nothing can meet, and an order that would never act or is timed before the start. The trial code let these through, and a condition without a limit passed whatever the robot did. A script under each robot, which would not repeat its name but could not be read in order of time, and a warning in place of a refusal were the alternatives. Proposal accepted.

2026-12-22 · Scenarios, recording and replay: places in a file as six readable numbers, an unknown word is an error, a saved file holds every setting, a script acts at set times only, a goal in a script goes to the program that steps the run, a log keeps orders, collisions, readings and a fingerprint of every step with true poses every 20 ms, records in postcard under a format number, only logs of the same format number open before 1.0.0 and all of them from 1.0.0, and an MCAP export with Foxglove's message types.

2026-12-22 · Run logs are written in Thunderjaw's own format, not MCAP, which was the proposal. It adds no dependency and Thunderjaw controls it fully. No outside tool opens a log directly, and Thunderjaw writes its own index, version rule and converters. An export to MCAP was decided later the same day (the entry on what Thunderjaw exchanges with other tools), and so were what a log holds and its layout (the entry on scenarios, recording and replay).

2026-12-21 · The scenario editor stays in 0.11.0. Demo scenarios before then are TOML files on generated worlds, or built from Python from 0.5.0.

2026-12-19 · Scenario files hold a script of timed commands and pass conditions from 0.2.0; disturbances join as their physics arrives, such as pushes in 0.6.0.
