# Training and testing a gait

Thunderjaw can train the quadruped's walking policy and test it under the robot's own control code. The quadruped's plan does not wait for this: its first policy trains in MuJoCo Playground, and MuJoCo is the reference Thunderjaw is measured against.

### What the simulator needs

| Need | What it means here |
| --- | --- |
| Dynamics | Articulated rigid bodies on a floating base, stepped stably at the robot loop's 500 Hz or finer. Decided (22 December 2026): 2 ms is the target step for the quadruped, 4 ms a stretch and 0.5 ms an opt-in for stiff, light joints, fixed after measuring its largest stable step |
| Contact | Feet and body against flat ground, terrain, walls and boxes, with friction, including falls |
| The same model | Loads the quadruped's MuJoCo model file, so masses, inertias and geometry keep one source of truth |
| The same actuators | Torque-speed limit, gearbox friction and command delay, fitted to the same bench logs |
| Randomisation | Mass, friction, motor strength and delay vary per environment, with pushes and terrain added |
| Parallel environments | Many copies of a world stepped across CPU cores, with observations and actions as batched arrays |
| Python | A package the quadruped's RSL-RL training code can use in place of MuJoCo Playground |

The first five belong to `thunderjaw-dynamics` and `thunderjaw-sim`. The last two are `thunderjaw-gym`, which Python reaches through the bindings under `python/`.

### Testing under the robot's own loop

The quadruped's 500 Hz robot loop is written in Rust, so it links to the simulator as a library. The loop reads simulated joint and IMU data, runs the ONNX policy through tract and writes joint commands, as it does on the robot. This tests the code that will run on the robot, not a copy of it.

Simulator and loop advance in lockstep, so a run repeats exactly and can go faster or slower than real time. Recorded robot logs replay through the same path.

### How the simulator earns trust

Three checks run in order, each with a number to pass:

1. **Same motion.** Scripted tests (a drop, a joint swing, standing under gravity) stay within a set tolerance of MuJoCo on the same model.
2. **Policy transfer.** A policy trained in MuJoCo trots at 0.5 m/s in Thunderjaw, and one trained in Thunderjaw trots at 0.5 m/s in MuJoCo.
3. **Real robot.** Replaying a recorded run's commands gives simulated joint motion that tracks the measured motion.

Until check 2 passes, the quadruped's rule that a policy passes in simulation before it goes on hardware means MuJoCo. After that, Thunderjaw is a second, independent gate.

Contact is the largest technical risk in Thunderjaw. A contact solver written from scratch has to be stable, fast and close enough to reality for a policy to transfer. The checks exist so that a shortfall shows up as a failed number, not as a robot that falls over.

**Decided (21 December 2026).** The contact solver works at velocity level with friction from 0.6.0. Each step it finds the pushes that stop every contact point moving into the ground, a wall or a box, with sideways grip kept inside the friction limit, and it stays stable at the 2 ms step. A second solver, soft contact on MuJoCo's model, sits behind the same ContactSolver trait. It is tested against the first, and lets side-by-side runs with MuJoCo match closely. A spring-damper model was not chosen. Decided (24 December 2026): both solvers come in 0.6.0, the first is the default, and its details are on the dynamics and gym pages.

## Gait testing in the simulator

Release 0.7.0. Nothing here is a new algorithm. It is the harness that runs the quadruped's own control code against the simulator, and it lives in `thunderjaw-sim` and the Simulator workspace.

**Decided (24 December 2026):** a velocity in a scenario's script goes to the robot's own loop, stands in the log as asked and not as an order, and is an error if the robot has no loop. A walk in MuJoCo and a real robot's log are written in the simulator's own log format. The ground's friction and extra loads are fixed when a run begins, and only pushes and commands come while it runs.

## Lockstep robot interface

- **How it works.** The simulator hands out joint states and an IMU sample, waits for joint commands, and advances exactly one control period. The quadruped's Rust loop is linked as a library and sits on the other side, running its ONNX policy through `tract` as it does on the robot. The loop and policy are private and link in the private build only, while the quadruped's model and actuator fit are public (decided 21 December 2026).
- **What it gives.** The code under test is the code that will run on the robot. Because the two advance in lockstep, a run repeats exactly and can go faster or slower than real time.
- **Limits.** The policy network and its inference belong to the quadruped and to `tract`, not to Thunderjaw. The public policy is run by the gym's own small network runner instead.

## Log replay

- **How it works.** A log recorded on the real robot is fed through the same interface. The recorded commands drive the simulated robot, and its joint motion is compared with what the real joints did, from the start of the log to its end.
- **What it is for.** This is the real-robot check on the overview, run as soon as the quadruped walks.

## Disturbances

| Disturbance | What it does |
| --- | --- |
| Push | A force on the body for a short time, of set size and direction |
| Friction change | A different ground friction, everywhere or in a patch |
| Terrain change | A different height field |
| Payload | Extra mass added to the body |

## Gait measures

| Measure | What it reports |
| --- | --- |
| Speed tracking | The gap between the commanded and the actual body velocity |
| Falls | Whether, and when, the body leaned by more than 1 rad or sank to half its height, the same rule as in the gym |
| Limits reached | The share of time each joint spent at its torque or speed limit |

The 0.7.0 gate uses the first two: a policy trained in MuJoCo trots at 0.5 m/s under the quadruped's own loop.
