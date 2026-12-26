# Decisions: Dynamics

Choices that constrain later work, newest first. This file covers `thunderjaw-dynamics` and `thunderjaw-gym`: rigid bodies, contact, actuators and training. To change one, add a new entry that says what it replaces and why. Do not edit or argue an old one.

Entries up to 2026-12-26 were made while the design was written, before this repository held it. Each is the developer's own decision unless it says a proposal was accepted, and each keeps the wording it was recorded in, with its reason in its own sentences and any later change noted inside it. What an entry leaves as a proposal is settled when its release opens.

2026-12-24 · Gym and gait testing: a velocity for a robot of links goes to its own loop, walks in MuJoCo and on the real robot use the simulator's log format, a replay compares the joints over the whole log, ice and loads are fixed when a run begins, one rule for a fall serves the gym and the gait measures, the batch counts the time and a step says only whether the attempt failed, an attempt that ends resets itself and gives its last observation too, the policy does not see its own speed, the rewards are Playground's with four differences, broken physics is a failed attempt kept with its seed, the gym's own small network runner plays the public policy from a safetensors file, the RSL-RL adapter writes a training run's record and the lab reads it, tasks can be written in NumPy, and Python's gym computes in f64 with f32 arrays.

2026-12-24 · Contact and motors: dynamics asks a trait what a robot touches, sim's World answers it with parry3d and dynamics no longer depends on it, the shapes live in core, a machine stays constant and a motion beside it changes, the soft contact solver comes in 0.6.0 beside the hard one, which is the default, the soft one is compared with MuJoCo to 1e-7 over 400 steps and the hard one with physics, what has sunk in is moved out without gaining speed, the surface's friction counts before the robot's, gearbox friction sits on the joint and is solved with the contacts, a motor is its peak, stall torque, no-load speed and a delay in time, the loaders name what they do not read about contact, the feet are the last links' furthest parts or named, any touch but a foot on something that faces up is a collision and counts once, a goal out of reach gives the nearest pose, the legs give the pose filter a velocity, a world has one terrain that leads down to the flat floor, wheeled robots stay on that floor, and a script gives a push beside its orders.

2026-12-24 · Dynamics without contact: the model, the state and the room to work in are separate, every answer is asked of a snapshot tied to one state, the floating base is a property of the robot and every joint has one freedom, fixed joints are welded in and keep their names, semi-implicit Euler stays, without a trait, and takes damping with the speed after the step, URDF is read directly and MJCF by mjcf-rs behind a strict check, a loader lists all it cannot read and what may be left out is named, contact-free gates hold to 1e-9 over 1,000 steps of MuJoCo 4.2.0 and no longer ask for conserved energy, MuJoCo's runs are kept as files that a Rust test follows, there is no second reference, a loaded scenario holds the robot's file, and a log holds the joints.

2026-12-22 · A policy trained only in the public gym on the public quadruped model is published from 0.8.0, and the public demos run on it, so anyone can run Errand. Keeping the walking demos as videos only was the alternative. This adds to the 21 December 2026 entries on what is private: the hardware-tuned ONNX policy and the Rust robot loop stay private. How the public policy is run, retrained and checked each release stays a proposal on 0.8.0's To settle list.

2026-12-22 · The dynamics gates come in two classes: gates free of contact are compared with MuJoCo at a tight tolerance, and gates with contact are physical measures with bands such as rest height and settling time. The reference runs use MuJoCo from its official Python package in nightly CI, so no Rust crate links MuJoCo. MuJoCo 3.17 through Rust bindings, and one tolerance for every gate, were the alternatives. The tolerance, the energy gate's wording and the pinned MuJoCo version and options were decided on 24 December 2026, and the bands stay a proposal on 0.6.0's To settle list.

2026-12-22 · The quadruped's physics step aims for 2 ms, with 4 ms a stretch and 0.5 ms an opt-in for stiff, light joints, and the number is fixed after measuring the model's largest stable step. 0.5 ms everywhere, at four times the physics steps in training, was the alternative.

2026-12-21 · Robot models load from the subset of MJCF the quadruped uses first, so Thunderjaw and MuJoCo load the same file, and from URDF second, both from 0.5.0. URDF is read directly since 24 December 2026, and no longer through urdf-rs.

2026-12-21 · Contact is solved at velocity level with friction from 0.6.0. A soft-contact solver on MuJoCo's model joins behind the same trait, tested against the first; its release, 0.6.0, was chosen on 24 December 2026.

2026-12-21 · Walking robots meet walls and boxes through contact from 0.6.0: the contact solver pushes a dynamic robot back from the world's static shapes with friction, as it does from the ground, so a walking robot can bump a wall.

2026-12-21 · The walking quadruped gets leg odometry in 0.7.0: body motion from planted feet by forward kinematics, fused with the IMU in the error-state EKF, so SLAM and the Navigator have a motion guess for Errand.

2026-12-21 · The gym crate starts in 0.7.0, unpublished, with its environment trait and the cart-pole and pendulum tasks, so the training loop can be tried early, and is first published at 0.8.0.

2026-12-19 · Leg inverse kinematics joins dynamics in 0.6.0 for placing feet and scripting poses; model-based leg control stays after 1.0.0.

2026-12-19 · Joint damping and rotor inertia join dynamics in 0.5.0, and joint range limits in 0.6.0 with contacts.

2026-12-19 · Thunderjaw-dynamics integrates with semi-implicit Euler, MuJoCo's default, so the reference comparison is like for like. A note of 22 December 2026, not part of the decision: the two match where joints are undamped. MuJoCo's Euler integrates joint damping implicitly by default, and MuJoCo's documentation now recommends implicitfast for new models, so the options pinned for the reference runs decide how close the comparison is. The integrator choice stands. Trial code on 24 December 2026 confirmed it, with damping taken as MuJoCo's Euler takes it.

2026-12-19 · Training uses RSL-RL's PPO through 1.0.0, so the 0.8.0 gate matches the quadruped's training code. Thunderjaw writes its own PPO after 1.0.0, on a borrowed neural-network crate.
