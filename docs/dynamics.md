# thunderjaw-dynamics

## Modules

The contact solver sits behind a trait because two solvers share it (decided 21 December 2026): velocity level with friction from 0.6.0, and soft contact on MuJoCo's model in the same release, tested against the first on the same model.

**Decided (24 December 2026):** the model, the three algorithms, the integrator and the loaders take the shape described on this page. The choices are on the dynamics and gym pages.

**Decided (24 December 2026):** dynamics does not depend on parry3d. It asks what a robot touches through the `Surroundings` trait, which sim's `World` answers, and the shapes that both speak of live in core. The rest of the choices made then are on the dynamics and gym pages.

```text
spatial.rs       spatial vectors, inertias and transforms
machine.rs       Machine: a model, its motors and its contact solver, constant; Motion beside it holds what changes (0.6.0)
model/
├── body.rs         ArticulatedBody: the joint tree, on a base that floats or is bolted down
├── joint.rs        Joint: revolute or prismatic; damping and rotor inertia (0.5.0), range limits (0.6.0)
└── state.rs        State and Acceleration, values beside the model
snapshot.rs      Snapshot: all that follows from one state
load/
├── mjcf.rs         the MJCF subset the quadruped uses, through mjcf-rs, with a strict check in front; the one place dynamics meets glam
└── urdf.rs         URDF, read directly
algorithm/
├── aba.rs          forward dynamics
├── rnea.rs         inverse dynamics
└── crba.rs         mass matrix
reach.rs         Reach: inverse kinematics on the articulated model: feet and poses (0.6.0)
leg_odometry.rs  body motion from planted feet by forward kinematics, given as Odometry (0.7.0)
contact/
├── mod.rs          Surroundings, which sim's World answers, and the ContactSolver trait
├── floor.rs        Floor: flat ground, with no simulator needed
├── rows.rs         contacts, joint ranges and joint friction as one list of rows for either solver
├── impulses.rs     Impulses: velocity-level solver with friction, the default (0.6.0)
└── soft.rs         Soft: soft contact on MuJoCo's model (0.6.0)
motor.rs         Motor: joint gains, torque-speed limit, delay; friction is the joint's
integrate.rs     fixed-step semi-implicit Euler integrator, damping with the speed after the step
```

## Articulated bodies

Release 0.5.0. A legged robot is a tree of rigid bodies joined by joints, with a base that floats free. One equation governs it, and the algorithms below each compute a part of that equation.

$$M(q)\,\dot{v} + c(q,v) = \tau + J^{\top}f$$

Here q is the configuration, v the velocities, M the mass matrix, c the bias forces (gravity, Coriolis and centrifugal), τ the joint torques, and J^T f the contact forces mapped onto the joints.

| Algorithm | Module | Question it answers | Cost in joints n | Used for |
| --- | --- | --- | --- | --- |
| Recursive Newton-Euler | `algorithm/rnea.rs` | Given a motion, what torques produce it? | n | The bias forces c, and feed-forward torques |
| Composite rigid body | `algorithm/crba.rs` | What is the mass matrix M? | n squared | The contact solver, and energy checks |
| Articulated body | `algorithm/aba.rs` | Given torques, what acceleration results? | n | Stepping the robot when nothing is in contact |

**Decided (24 December 2026):** the model, the state and the room to work in are three separate things, so one model serves many robots on many threads. Poses, Jacobians, energies and the three algorithms are asked of a snapshot that is tied to one state, so an answer can never be about another. The choices about joints, damping, loading and the comparison with MuJoCo stand in the sections below.

### Spatial algebra (`spatial.rs`)

Six-dimensional vectors that carry rotation and translation together.

- **How it works.** A motion vector joins angular and linear velocity. A force vector joins moment and force. A spatial inertia joins mass, centre of mass and rotational inertia. With these, the equation of motion of a rigid body is as short as that of a point mass, and the recursive algorithms become a few lines each.
- **Follows.** Featherstone, *Rigid Body Dynamics Algorithms* (2008), chapter 2.

### Model and kinematics (`ArticulatedBody`, `Joint`)

The robot as data: a tree of bodies, each with an inertia, a parent and a joint.

- **How it works.** Bodies are numbered so that a parent always comes before its children. Every algorithm is then a loop outward from the base, a loop inward from the tips, or both.
- **Joints.** Revolute and prismatic, with one degree of freedom each. The floating base is a property of the robot and not a joint, fixed joints are welded in when the robot is built while the names of their parts still find their places, and ball joints are refused. The quadruped is a floating base and twelve revolute joints: 18 velocities, and 19 configuration numbers because the base orientation is a quaternion.
- **Forward kinematics.** One outward pass gives the pose and velocity of every body, and the Jacobian of any point, such as a foot. The contact solver and the foot sensors use these.
- **Limits.** Trees only; closed loops are deferred until after 1.0.0. Joint damping and rotor inertia arrive in 0.5.0 and joint range limits in 0.6.0, as decided on 19 December 2026 (gap G10). Inverse kinematics joins in 0.6.0, described below (gap G14), and model-based leg control stays after 1.0.0.

### Recursive Newton-Euler (`algorithm/rnea.rs`)

Inverse dynamics in two passes.

- **How it works.** The outward pass computes each body's velocity and acceleration from its parent's and its own joint's. The inward pass computes the net force each body needs, adds the forces passed up from its children, and reads off the torque at its joint.
- **What it is for.** Called with zero acceleration, it returns the bias forces c, which every forward step needs.
- **Follows.** Luh, Walker and Paul (1980); Featherstone (2008), chapter 5.

### Composite rigid body (`algorithm/crba.rs`)

Builds the mass matrix.

- **How it works.** Working inward, each body's inertia is combined with those of everything beyond it into one composite body. Entry (i, j) of M is then how strongly joint j's motion loads joint i through that composite.
- **What it is for.** M is symmetric and positive definite, 18 by 18 for the quadruped. The contact solver factorises it to predict how a contact force changes the joint velocities.
- **Follows.** Walker and Orin (1982); Featherstone (2008), chapter 6.

### Articulated body (`algorithm/aba.rs`)

Forward dynamics without ever forming the mass matrix.

- **How it works.** Three passes. Outward for velocities. Inward to compute each body's articulated inertia, which is the inertia it appears to have when everything beyond it is free to move on its joints. Outward again for the accelerations.
- **Proposed.** With contact the step solves through M and c instead. The two routes must give the same acceleration, and a test holds them to that.
- **Follows.** Featherstone (1983); Featherstone (2008), chapter 7.

### Integrator (`integrate.rs`)

Advances the state by one fixed step.

- **How it works.** Decided (19 December 2026): semi-implicit Euler. The velocity is updated from the acceleration, and the configuration is then advanced with the new velocity. The base orientation is advanced on the rotation group and renormalised.
- **Why this one.** It is simple and cheap, with one evaluation of the dynamics per step, and it holds up where plain Euler gains energy until the simulation blows up. Its energy error is still not bounded for a robot of links without damping: a double pendulum that swings with 12.2 J was off by up to 6.5 J within a minute at 1 ms, and MuJoCo's Euler drifts in the same way. It is also the method MuJoCo uses by default, so the comparison is like for like. Damping acts with the speed after the step, as in MuJoCo's Euler (decided 24 December 2026). That costs nothing in the articulated body algorithm, and joints with a damping of 0.5 N·m·s/rad and no rotor inertia still settle at a step of 17 ms, where the speed before the step allows 0.5 ms. MuJoCo's documentation now lists Euler among its unfortunate defaults and recommends implicitfast for new models (read 22 December 2026). The reference runs pin Euler, so the two stay comparable.
- **Parameters.** The step. Decided (22 December 2026): 2 ms is the target for the quadruped, 4 ms a stretch, and 0.5 ms an opt-in for stiff, light joints, with the number fixed after measuring the quadruped model's largest stable step. Note: the 4 ms stretch can only serve training, because the 500 Hz robot loop needs a step of 2 ms or finer.
- **Limits.** First-order accurate. Stiff joint gains can go unstable at a coarse step. The integrator is a method of the body, without a trait, until there is a second one (decided 24 December 2026). The midpoint rule would keep energy about a thousand times better for twice the time.

### Model loading (`load/mjcf.rs`, `load/urdf.rs`)

- **How it works.** A loader reads the bodies, inertias, joints, collision shapes and actuators from the subset of MJCF the quadruped's model uses, or from URDF, and builds the model.
- **Decided (24 December 2026).** Whatever changes how the robot moves and is not read is an error that lists all of it at once, with its lines, and the caller names what may be left out. Skipping it silently would make the model differ from MuJoCo's without anyone knowing. MJCF is read by `mjcf-rs` with a strict check of our own in front, because the crate passes over what it does not know. URDF is read directly, because `urdf-rs` refuses files in which one part has two colours, four of Unitree's among them. An impossible inertia is refused, as in MuJoCo.
- **Limits.** Decided (21 December 2026): MJCF first, so Thunderjaw and MuJoCo load the same model file, and URDF second. Only the parts of MJCF the quadruped uses are read; as proposed, a model that uses more is refused with a message naming what is missing.

### Reference harness

- **How it works.** A script runs the same model and inputs in MuJoCo and in Thunderjaw and compares the trajectories against recorded tolerances. The 0.5.0 gate is free fall, a pendulum and a joint swing within tolerance, with energy as in MuJoCo at the same step, and an energy error that halves when the step does. Decided (22 December 2026): gates free of contact are compared with MuJoCo at a tight tolerance, and gates with contact (drop, stand, trot) are physical measures with bands such as rest height and settling time. The script runs MuJoCo from its official Python package, 4.2.0 today, in nightly CI, so no Rust crate links MuJoCo. Decided (24 December 2026): the tolerance is 1e-9 m and rad over 1,000 steps, with MuJoCo 4.2.0, its Euler, a step of 1 ms, and contact, limits and actuators off. The script writes MuJoCo's runs to files, a Rust test follows them on every build, and the nightly job runs the script itself. The bands for the gates with contact are proposals on the 0.6.0 To settle line.
- **Second reference.** There is none (decided 24 December 2026). The `featherstone` crate works in `f32` only, so it could not show more than the three algorithms show about one another.

**Decided (21 December 2026).** The harness also records its MuJoCo runs, and the app plays a recorded run beside the live Thunderjaw run, with the same seed and scripted inputs, wherever a view shows MuJoCo (the Walking view, the Shove test and Two-way trot). MuJoCo never runs inside the app, so a change the viewer makes live shows on the Thunderjaw side only. The recording format is a proposal, settled when 0.7.0 starts.

## Contact and actuators

Release 0.6.0. This is where the robot meets the ground, walls and boxes, and where its motors stop being ideal. The overview names contact as the largest technical risk in Thunderjaw.

**Decided (24 December 2026):** a `Machine` is a model with its motors and its contact solver, and stays constant. A `Motion` beside it holds what changes: the state, what touches what, and what the motors still have to do. So one machine serves many robots, as the gym needs. The choices about contact, friction, motors, terrain, reaching and leg odometry stand in the sections below.

One dynamic step runs in this order:

1. Forward kinematics: where every body and foot is.
2. Collision detection: which shapes touch the ground, and where.
3. Motors: the torque each one really delivers for its command.
4. Dynamics: the mass matrix and bias forces.
5. Contact solve: the forces from the ground, walls and boxes that stop penetration and resist sliding, together with joint range limits and the friction in the joints.
6. Integration: the new velocities and configuration.

### Collision detection (`Surroundings`, answered by the simulator's World)

- **How it works.** Each foot and body part is a sphere, a capsule, a cylinder or a box. Dynamics asks one trait, `Surroundings`, what each part touches, and gets contact points with a normal and a penetration depth. The simulator's World answers it with parry3d, for the floor, a terrain, walls and boxes. Dynamics itself has a flat Floor, and does not depend on parry3d. The shapes live in core, so the two crates share them (decided 24 December 2026).
- **Limits.** Robot shapes are tested against the ground and the world's static shapes only. Contact between robots and between a robot's own parts is deferred until after 1.0.0, so a leg can pass through another leg or through the body. A policy trained here could learn a gait that crosses its legs, which is a point to watch in the reward or the joint limits.

**Decided (21 December 2026).** From 0.6.0 a dynamic robot's shapes are tested against the world's walls and boxes as well as the ground, and the contact solver pushes back from them with friction, so a walking robot can bump a wall instead of passing through it. A proposal, to settle when 0.6.0 starts: the simulator hands its static shapes to `parry3d` beside the ground; the step reports which robot shapes touch a world shape, so scenario scripts can check for collisions in Errand and other legged scenes; and the 0.6.0 gate adds the quadruped pushed into a box, which must stop at it without passing through or gaining energy. Whether moving obstacles (0.9.0) push walking robots through the same contact is settled when 0.9.0 starts.

**Decided (24 December 2026):** a robot of links has collided when any part of it touches anything, except a foot on something that faces up, and that counts once for as long as the touch lasts. The feet are the furthest parts of the last links, or the ones that are named. The loaders report by name what they do not read about contact: contact between a robot's own parts, meshes that touch, contact stiffness, margins and twisting friction.

### Contact solvers (`contact/impulses.rs`, `contact/soft``.rs`)

Finds the contact forces for the step, against the ground and against walls and boxes. Decided (21 December 2026): velocity level with friction at 0.6.0, and a soft-contact solver on MuJoCo's model beside it. Decided (24 December 2026): the soft one also comes in 0.6.0, and the hard one is the default. Both sit behind the `ContactSolver` trait so that candidates can be compared on the same robot.

| Candidate | How it works | Strength | Weakness |
| --- | --- | --- | --- |
| Velocity-level with friction, decided for 0.6.0 | Solves for impulses such that no contact point ends the step moving into the ground or a shape, and friction stays inside its cone. Contacts are visited in turn and the solution refined over a few sweeps | Stable at a 2 ms step, with hard contacts | The answer depends on the number of sweeps, and it will not match MuJoCo's soft contacts exactly |
| Spring-damper | Pushes back in proportion to penetration depth and speed, with friction opposing sliding | Simple to write and to reason about | Stiff springs need a much smaller step, and the stiffness has to be tuned |
| Soft contact on MuJoCo's model, decided for 0.6.0 beside the first | Chooses the forces that minimise a convex cost, with contacts allowed to give slightly | Closest to the reference, so the comparison is cleanest | The most work, and the hardest mathematics in the project |

- **Friction.** Coulomb friction: the sideways force is at most the friction coefficient times the normal force. A foot holds until that limit, then slides. The surface's coefficient counts if it has one, else the robot part's, and a world has one number for all of it (decided 24 December 2026). The trait already allows one for each surface, for the patches of 0.7.0.

**Sinking in.** The hard solver moves what has sunk in back to the surface without changing its speed, so nothing hops (decided 24 December 2026).

**Checks.** The soft solver has to follow MuJoCo to 1e-7 m and rad over 400 steps, on runs that are kept as files. The hard solver is held against physics, such as slopes, weight and energy, and against MuJoCo only over a short window (decided 24 December 2026, which narrows the decision of 22 December). In trial code the soft one stays within 1e-10.

- **Follows.** Stewart and Trinkle (1996) and Anitescu and Potra (1997) for the velocity-level formulation; Catto (2005) for the sweep-based solver; Todorov (2014) for MuJoCo's model.

### Motors (`mo``tor.rs`)

Turns a joint command into the torque the motor would really deliver.

- **How it works.** A command passes through three stages. A delay holds it for a set time. A joint-level controller converts a position target into a torque from position and velocity gains. A torque-speed limit clips that torque, with less available the faster the joint is already turning. Gearbox friction belongs to the joint and is solved together with the contacts, so it can hold a joint still (decided 24 December 2026).
- **Parameters.** Gains, peak torque, stall torque, no-load speed and delay for the motor, and friction for the joint (decided 24 December 2026), fitted in the quadruped project to bench logs.
- **Why it matters.** A policy trained on ideal motors tends to fail on real ones. Matching the actuator is one of the main factors in a policy transferring to hardware.
- **Limits.** No heating, backlash or electrical dynamics.
- **Follows.** Hwangbo and others, "Learning agile and dynamic motor skills for legged robots" (2019), for why the actuator model decides transfer.

### Terrain

- **How it works.** The ground is a plane or a height field: a grid of heights with a cell size, read from the scenario or, from Python, from an array. A world has one terrain, with the flat floor around it and one more row of cells that leads down to it. A wheeled robot stays on the flat floor, and a hill that rises above the lowest height that 2D planners look at is an obstacle to both (decided 24 December 2026).
- **Limits.** A height field cannot represent overhangs or tunnels.

## Inverse kinematics (`reach.rs`)

Release 0.6.0. **Decided (19 December 2026):** inverse kinematics on the articulated model, so that scenarios can place feet and script poses such as crouch or stand without a policy (gap G14 on the algorithms page). Model-based leg control and hand-built gaits stay after 1.0.0. The details below are proposals.

- **How it works.** Given target positions for one or more end points, such as feet, it adjusts the joint angles by damped least squares on the model's Jacobian until the targets are met or it runs out of iterations. It works on any joint tree the model loads, not only legs.
- **Takes and gives.** Takes the articulated model, the current joint angles and the targets. Gives joint angles, which a scenario script or a controller sends as joint targets.
- **Parameters.** Damping, tolerance, iteration limit, and joint range limits from 0.6.0.
- **Limits.** It finds a nearby solution, not every solution, and it ignores dynamics, so a pose it gives may not be one the robot can hold. It is a posing tool, not a balance controller. A goal out of reach is no error: it gives the nearest pose that it found, and how far off that is (decided 24 December 2026).
- **Follows.** Buss, "Introduction to inverse kinematics with Jacobian transpose, pseudoinverse and damped least squares methods" (2004).

### Leg odometry (`leg_odometry.rs`)

Release 0.7.0. **Decided (21 December 2026):** the walking quadruped gets odometry from its legs, so that SLAM and the Navigator have a motion guess on a robot with no wheels, as Errand needs. The details below are proposals.

- **How it works.** For each foot in contact, forward kinematics on the articulated model gives the foot's position in the body frame from the joint encoders. A planted foot does not move in the world, so the change in its body-frame position gives the body's motion. The gyro's turning rate is taken into account. The answer is a velocity with its covariance, and PoseFusion in thunderjaw-nav corrects its velocity with it, while the IMU predicts (decided 24 December 2026, in place of planted feet that correct velocity and position inside the filter, which needs three more numbers for every foot).
- **Takes and gives.** Takes joint positions and velocities, the gyro and the foot contact flags. Gives an `Odometry` with its covariance, the same type wheel odometry gives, so SLAM and the Navigator take it unchanged.
- **Parameters.** The contact force threshold, foot slip noise and encoder noise.
- **Limits.** A slipping foot breaks the planted-foot assumption and drags the estimate, so feet with little contact force are left out of the update. Height and heading drift without an absolute reference.
- **Follows.** Bloesch and others, "State estimation for legged robots: consistent fusion of leg kinematics and IMU" (2012).
