# Decisions: Simulator

Choices that constrain later work, newest first. This file covers `thunderjaw-sim`: the world, robots, sensors, scenarios and logs. To change one, add a new entry that says what it replaces and why. Do not edit or argue an old one.

Entries up to 2026-12-26 were made while the design was written, before this repository held it. Each is the developer's own decision unless it says a proposal was accepted, and each keeps the wording it was recorded in, with its reason in its own sentences and any later change noted inside it. What an entry leaves as a proposal is settled when its release opens.

2027-01-01 · In 2D a solid that stands in the band, 5 cm to 1 m high unless it is set, is in the way with its whole shadow on the floor. It is one rule, it errs on the safe side, and it is exact for whatever stands upright. Under a plank that leans on a wall, a robot is kept out from end to end. Counting only the part within the band, about 40 lines more, was the alternative. The trial code measured to the solid itself, up and down as well: a beam 1.1 m up left a clearance of 10 cm, so a robot 60 cm wide was refused where a point got through. Proposal accepted.

2027-01-01 · The world's 2D questions are answered by code of `sim`'s own, and only its rays and its 3D questions by parry3d. With a wall 20 m tall in place of the way, parry3d took 842 ns to say whether a way is free and 7,055 ns for where it is first hit, against 26 ns for a distance in closed form. Proposal accepted.

2027-01-01 · How far apart two solids are never comes from parry3d's `query::distance` (0.31.1). Between two upright boxes it was wrong in 248 of 4,000 pairs, by 1.77 m at the worst, and its `query::contact` was right in all of them. `just rules` also refuses parry3d without its `enhanced-determinism` feature, without which a run differs between platforms.

2026-12-28 · Each sensor fault arrives with what has to cope with it: late and lost readings for any sensor in 0.2.0, wheel slip and GPS drift in 0.3.0 for the filters, and the lidar's sweep in 0.9.0 with the step that undoes it. The syntax is the sketch's of 22 December 2026: delay, jitter and loss in a `faults` entry beside the sensor, and the others as settings of their own sensor. A negative time and a chance outside 0 to 1 are refused before the run starts. All of them in 0.2.0, with no filter yet to try them on, and only late readings in 0.2.0 were the alternatives. Proposal accepted.

2026-12-28 · The check that a run is the same on every platform compares two scenarios, the 0.2.0 gate's route and one with every robot, sensor and fault, in f32 and f64, with numbers stored in the repository. It runs on every change on Intel, ARM, Windows and WebAssembly, and on macOS once a day. The bit-for-bit test of core runs in WebAssembly too, where CI only built it before. Comparing the gate's route alone, which would miss a car or a late reading that differs, and comparing every scenario once a night, which finds a fault after it was merged, were the alternatives. Proposal accepted.

2026-12-28 · A log is laid out as in the sketch of 22 December 2026, a header that a person can read, blocks of about a second with a checksum each and an index at the end, and now also keeps the verdict. Without the verdict, showing whether a run passed would mean simulating it again, which no real robot's log allows. The start of a log, with the version that wrote it, never changes, so any version can say why it refuses one. A log that was cut off is said to be cut off, and the runner compares two logs. Compressing the blocks with LZ4, which takes a third off or more, for one more dependency, and leaving the verdict out were the alternatives. Compression can still join under a new format number. Proposal accepted.

2026-12-28 · A scenario file keeps its script as one list, each entry with a time, a robot and an order, and its pass conditions as another, as in the sketch of 22 December 2026. What could only be a mistake is refused before the run starts: a pass condition without a limit, or with one that is not finite or that nothing can meet, and an order that would never act or is timed before the start. The trial code let these through, and a condition without a limit passed whatever the robot did. A script under each robot, which would not repeat its name but could not be read in order of time, and a warning in place of a refusal were the alternatives. Proposal accepted.

2026-12-22 · Scenarios, recording and replay: places in a file as six readable numbers, an unknown word is an error, a saved file holds every setting, a script acts at set times only, a goal in a script goes to the program that steps the run, a log keeps orders, collisions, readings and a fingerprint of every step with true poses every 20 ms, records in postcard under a format number, only logs of the same format number open before 1.0.0 and all of them from 1.0.0, and an MCAP export with Foxglove's message types.

2026-12-22 · The simulator's sensors: a sensor's settings apart from what it remembers, an IMU reading as the average since the last one, odometry error that grows with the square root of distance, a rate more than 5% off the step refused, delay, jitter and loss beside any sensor with one switch for all faults, no overtaking between one sensor's readings, minus infinity for something too near, odometry that starts at zero in its own frame, cameras that look along x, and a detector that walls block and whose list is shuffled.

2026-12-22 · The simulator's world and robots: geometry always in f64, 2D questions count what stands between 5 cm and 1 m high, a collision is reported once per bump, a new kinematic robot is one function, rotor thrusts are an action in core's Command, a car turns the shared velocity command into a steering angle, people give way by slowing down and never step aside, the simulator leaves goals to the Navigator, pausing and speed live outside the simulation, and runs are compared by a fingerprint of each step.

2026-12-22 · Each mover has a reactivity setting from 0, scripted as before, to 1, gives way to a robot by a simple rule. Crowd is reported at both ends and at a stated density of people, and a collision counts only when the robot is at fault. Scripted walkers with a fault rule alone, and no change, were the alternatives. This adds to the 19 December 2026 entry on moving obstacles, which follow scripted paths at setting 0. The rule for giving way, the density and how fault is decided stay a proposal on 0.9.0's To settle list.

2026-12-22 · Simulated sensors gain an optional fault layer, off by default: a scenario can make readings arrive late, drift, slip or drop out, and every headline demo is reported with faults off and on. The alternative was to keep sensors ideal and call every result a best case. The scenario syntax, the fault models and their order (delay first), how delayed readings stay repeatable, and which run a demo's thresholds apply to stay a proposal, settled from 0.2.0 on. Since 25 December 2026 the thresholds apply to both runs (the entry of that date on the demos as whole programs).

2026-12-22 · Run logs are written in Thunderjaw's own format, not MCAP, which was the proposal. It adds no dependency and Thunderjaw controls it fully. No outside tool opens a log directly, and Thunderjaw writes its own index, version rule and converters. An export to MCAP was decided later the same day (the entry on what Thunderjaw exchanges with other tools), and so were what a log holds and its layout (the entry on scenarios, recording and replay).

2026-12-21 · The scenario editor stays in 0.11.0. Demo scenarios before then are TOML files on generated worlds, or built from Python from 0.5.0.

2026-12-19 · Movers that stand for people are person-shaped for the lidar too, a body and two swinging legs, and drawn as walking figures in the apps, from 0.9.0.

2026-12-19 · A seeded world generator in sim from 0.4.0 (aisles, rooms, halls, later terrain); the four showcase worlds are fixed seeds and tuning runs over many.

2026-12-19 · Scenario files hold a script of timed commands and pass conditions from 0.2.0; disturbances join as their physics arrives, such as pushes in 0.6.0.

2026-12-19 · Moving obstacles come forward to 0.9.0 as shapes on scripted paths that rays and collisions see, so lidar tracking and scenes with people or traffic work before 1.0.0.

2026-12-19 · The simulator's quadrotor is one rigid body driven by thrust and body torques, with a velocity-command mode on top, in place of a kinematic model.
