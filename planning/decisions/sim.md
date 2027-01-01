# Decisions: Simulator

Choices that constrain later work, newest first. This file covers `thunderjaw-sim`: the world, robots, sensors, scenarios and logs. To change one, add a new entry that says what it replaces and why. Do not edit or argue an old one.

Entries up to 2026-12-26 were made while the design was written, before this repository held it. Each is the developer's own decision unless it says a proposal was accepted, and each keeps the wording it was recorded in, with its reason in its own sentences and any later change noted inside it. What an entry leaves as a proposal is settled when its release opens.

2027-01-01 · A beacon's name, distance and direction can each be left out, where the page of 19 December 2026 had all three always. So the sensor also stands for reflectors that look alike and for radio anchors. With names, an EKF finds its place again after a robot was moved, in 92 of 100 runs, so the Lighthouse demo needs beacons that look alike: 4 of 100. Always naming them, and leaving out only the name, were the alternatives. The developer's choice, wider than what was proposed.

2027-01-01 · Readings that arrive in the same step are listed by sensor, in the order they were mounted, and those of one sensor from old to new. This changes the sim page, which listed them by arrival time first. That tells apart only what happens within one step, where everything else counts as happening at its end, and it takes one sorted queue for all sensors. Proposal accepted.

2027-01-01 · A jitter may be longer than the time between two readings. Some then wait for the one before, so they are later on average than half of it: 137 ms and not 100 at 50 Hz with a jitter of 200 ms. Refusing it would rule out a slow link for every fast sensor. Proposal accepted.

2027-01-01 · The report does not say that a reading was lost, since a robot would not know. Whether the log does is settled with the log. Proposal accepted.

2027-01-01 · A sensor can also follow every step (`Sensor::follow`), and wheel odometry adds its errors there. This changes the trait of 22 December 2026, in which a sensor looked only when a reading was due. The trial code knew only where the robot was at two readings. At 1 Hz, for a robot that drove 27 m to and fro, its error was 0.5 cm in place of 10 cm, and one that turned at 4 rad/s was said to turn at -2.3. It costs 0.1 µs a step for each wheel odometry and nothing for the others. Keeping the trait and telling users to read the wheels often was the alternative. Proposal accepted.

2027-01-01 · A sensor gets no generator for faults until 0.3.0 brings the first one with a fault of its own. Nothing would read it before, and late and lost readings are made outside the sensor. Proposal accepted.

2027-01-01 · Wheel odometry says that it has no variance where it has no error, such as sideways. The trial code added 1e-6 to each part, for filters that cannot do with zero. Such a floor belongs in the filter, which knows what it needs. Proposal accepted.

2027-01-01 · A sensor reads for the first time one interval after it was mounted, so that a mean has something to be over. Proposal accepted.

2027-01-01 · An IMU works out its mean from the pose and the speed at the two ends, and not by following every step. Followed, its readings did not add up to the true speed, since its axes turn from step to step: 3 cm/s off after a minute at 100 Hz and 38 cm/s at 10 Hz. From the ends the difference is rounding. It does this in `f64` for both types. In `f32` the turns added up to a tilt, and the speed was off by 0.65 cm/s after a minute in place of 0.001. A proposal, made while the sensors were built.

2027-01-01 · An IMU that nobody has set up has the noise and the offsets of a small real chip, Bosch's BMI088, and a walk of the bias from the EuRoC data set's sensor file. A perfect one as the default, which hides what a filter is for, was the alternative. Proposal accepted.

2027-01-01 · A simulation's fingerprint leaves the readings out. The report has them, and the log is to keep each one. Proposal accepted.

2027-01-01 · Whether a ray gets to a box of the tree is tested by `sim`, with parry3d's answer to the last bit. Parry3d (0.31.1) divides by the direction anew for each box. With that a scan of 360 beams among 60 solids took 105 µs in place of 76, each the best of five runs in turn. A way in 2D gains a fifth. A proposal, made while the sensors were timed.

2027-01-01 · A simulation's fingerprint counts what a robot remembers beside where it is and how it moves, such as where a car's wheels point. Two cars that differ only there part later. So a `Drive` remembers an array of numbers and not any type. Orders and collisions that go on stay out, since runs are compared after every step. A proposal, made after the review.

2027-01-01 · For how deep two shapes are in each other, `sim` calls the two parts of parry3d's `query::contact` itself, the search for the nearest points (GJK) and the one for the depth (EPA), and keeps the memory of the second. `contact` allocates it anew each time, so every step of a robot that pushes did. A test holds the two to the same bits. A proposal, made after the review.

2027-01-01 · A robot without forces stops right at what it runs into, and not where the step began. The way is halved until the place is known to a micrometre. The trial code left up to one step in between, 20 mm at 1 m/s and steps of 20 ms, then crept on, and told of one bump two or three times. A finer step near solids was the alternative, which still leaves a part of it. Proposal accepted.

2027-01-01 · It stops with a gap of one or two micrometres. Right at the solid, rounding decided whether the two overlapped, and held it there: one round robot in 1,000 could not turn where it had bumped. With the gap none of 64,000 was held. Within the gap, a robot is stopped only by what it moves toward, so it can slide along a wall and leave it. A proposal, made while the collisions were built.

2027-01-01 · A collision is new after the robot was 1 cm away from that solid, measured to the solid, and each solid counts by itself. The speed in it is that of the body at the point that hit, so a robot that turns into a wall does not report zero. The trial code measured from where the robot had bumped and kept one solid only, so in a corner the two walls took turns. This makes the entry of 22 December 2026 on the world and its robots exact. Proposal accepted.

2027-01-01 · Whether a robot is still within 1 cm comes from parry3d's `query::closest_points` and not from its `query::contact` (0.31.1), which gives nothing for one in 1,000 pairs of round shapes that all but touch. A robot that pushed on was then reported in every step. Whether two overlap still comes from `contact`, which was right in 480,000 pairs. A proposal, made while the collisions were built.

2027-01-01 · A robot on two wheels and a car refuse an order to go sideways, as it is given. Leaving that part out in silence, as the trial code did, would show a mistake in a script only in where the robot ends up. Proposal accepted.

2027-01-01 · A change of speed that is too quick is shared out between going and turning, as speeds that are too high are, so both arrive together and no wheel is too fast on the way. Each at its own pace, as in the trial code, was the alternative. A proposal, made while the robots were built.

2027-01-01 · A car has limits on its speed, its acceleration and its steering, and none on its turn, since the steering is that limit. No setting holds a wheel's radius until the odometry reads it. The trial code had both settings and read neither. Proposal accepted.

2027-01-01 · In 2D a solid that stands in the band, 5 cm to 1 m high unless it is set, is in the way with its whole shadow on the floor. It is one rule, it errs on the safe side, and it is exact for whatever stands upright. Under a plank that leans on a wall, a robot is kept out from end to end. Counting only the part within the band, about 40 lines more, was the alternative. The trial code measured to the solid itself, up and down as well: a beam 1.1 m up left a clearance of 10 cm, so a robot 60 cm wide was refused where a point got through. Proposal accepted.

2027-01-01 · The world's 2D questions are answered by code of `sim`'s own, and only its rays and its 3D questions by parry3d. With a panel 20 m tall in place of the way, parry3d took 0.9 µs to say how near the way comes to one solid (`query::distance`) and 1.7 to 7.2 µs, depending on the shape, for where it is first hit (`query::cast_shapes`). The whole question among 40 solids takes 0.16 µs here. Proposal accepted.

2027-01-01 · Where a ray meets a cylinder is worked out in `sim`, in closed form. Parry3d (0.31.1) goes nearer step by step, as it has no closed form for this one shape. About one ray in a million went clean through, up to 39 cm deep, and some ranges were off by more than 1e-6 m. A lidar would have seen through a post now and then. Casting again when parry3d finds nothing was the alternative, which leaves the wrong ranges. A proposal, made while the world was built.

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
