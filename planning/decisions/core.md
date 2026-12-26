# Decisions: Core

Choices that constrain later work, newest first. This file covers `thunderjaw-core`: the shared types, number types and build targets. To change one, add a new entry that says what it replaces and why. Do not edit or argue an old one.

Entries up to 2026-12-26 were made while the design was written, before this repository held it. Each is the developer's own decision unless it says a proposal was accepted, and each keeps the wording it was recorded in, with its reason in its own sentences and any later change noted inside it. What an entry leaves as a proposal is settled when its release opens.

2026-12-26 · The conventions for frames, units, rotations and numbers are written down on one page, `docs/conventions.md`, and tests cover them. Most are what the trial code already did. New as written rules are where a robot's body frame sits, that bare quaternions are x, y, z, w, and that angles are radians in files and in Python too. A pose's uncertainty is measured along the pose's own axes, as `plus`, the pose graph and scan matching have it. The trial code's pose fusion used the world's axes, as ROS does, and mixing the two gives a wrong answer and no error. The world's axes for all, and each type saying which it uses, were the alternatives. Proposal accepted.

2026-12-26 · The `Occupancy` queries keep the names and signatures of the trial code: `state`, `clearance`, `first_hit` and `cost`, beside `is_sweep_free` of 23 December 2026. Each is a question of its own, so a planner pays only for what it asks. One question that answers all was the alternative, and every look would then pay for the clearance, which takes 24 µs on a plain map. What the answers mean is fixed too: `is_free` says whether a planner may go there and `state` what the map knows, no clearance means that the map cannot say how far, a cost is extra metres per metre, and a map that wraps another passes on every question. Proposal accepted.

2026-12-26 · A velocity command that asks for more speed than the robot has is obeyed more slowly: all its speeds shrink by the same share, so the robot keeps the curve it was asked for and arrives later. Capping each speed on its own, which changes the curve, and refusing the command were the alternatives. A car whose steering cannot make the turn at any speed takes its tightest turn. Speeds are in m/s and rad/s, along axes that turn with the robot and stay level when it tilts. The limits belong to the robot and not to the command, a command holds until the next one, and one that is not finite is refused. Proposal accepted.

2026-12-26 · The frame tree holds only where each frame is now. A frame hangs from one parent, every chain ends at `world`, and the tree offers `add`, `set`, `between` and a list of its frames. A late reading is placed with the pose that `PoseFusion` gives for its time, and the tree supplies only the sensor's mounting. The alternatives were a tree with a history, as in ROS, and a tree of fixed mountings that never moves. The pose fusion already keeps half a second of past poses and corrects them as readings arrive, so a second history would disagree with it, and one can be added later without breaking anyone. Proposal accepted.

2026-12-26 · An algorithm stays in one number type from start to end, and a value changes type only through an explicit `cast`, at an edge: the simulator's world, which is always f64, the gym's f32 arrays, the frames sent to the app, and files and messages in another program's format. f64 is the default type. Python sees f64, and f32 in the gym, as decided on 22 December 2026. A trained policy runs in the gym's own network runner, in f32, so no public crate meets ONNX. Proposal accepted.

2026-12-26 · The number type is a trait of Thunderjaw's own, `Float`, and only f32 and f64 implement it. It adds to nalgebra's `RealField` what every formula needs: a constant written as f64, infinity, the number of binary digits and the way back to f64. Being sealed, it can gain a method without breaking anyone, and both of its types are tested. The alternatives were the same trait open to other types, and `RealField` by itself. Either would let a user run a model on dual numbers for exact derivatives, which nothing planned needs, because a model without a written Jacobian gets one by small steps. Opening the trait later breaks nobody, and closing it later would. Proposal accepted.

2026-12-22 · The core types take the shape tried in trial code: aloy's transform names, 3D poses everywhere, Occupancy by dimension, speeds on a Path, one Gaussian, frame checks only in Framed and FrameTree, joint targets in Command, f64 in Python, and nalgebra's switch for one maths library.

2026-12-22 · The shared VelocityCommand also carries an upward speed, zero for ground robots, so the same path trackers can fly the quadrotor. This adds to the 19 December 2026 decision on forward, sideways and turn rate.

2026-12-22 · The Occupancy trait in core answers four more questions, each with a default body so the simulator's world and simple maps need no new code: whether a point is free, occupied or unknown; the distance to the nearest obstacle, where the map knows it; where a segment is first blocked; and a cost. The Explorer uses the first, and planners that keep away from walls use the distance and the cost. Names and signatures are settled when 0.1.0 starts.

2026-12-21 · Core, filters and control build no_std, checked in CI on the motor drivers' Cortex-M4F target, and every algorithm crate builds for wasm32, checked in CI.

2026-12-21 · Every crate is generic over f32 and f64, so batched training and f32-only firmware can use it; units stay SI and frames right-handed with x forward, y left, z up.

2026-12-19 · One VelocityCommand in core from 0.1.0 (forward, sideways, turn rate), shared by the path trackers, the dynamic window planner and the gym's velocity task, so the Navigator can drive a learned gait.

2026-12-19 · Every seeded random stream uses ChaCha8, fixed by name and never rand's default, so a seed means the same run on every version and platform.
