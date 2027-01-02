# thunderjaw-sim

## Modules

`Simulation` owns the world, the robots, the sensors and the clock. One call to `step` applies commands, advances every robot, samples the sensors that are due and records the result.

```text
error.rs         Error and Result
world.rs         World: solids on a flat floor over parry3d, and what rays meet in it; terrain and Surroundings for dynamics join in 0.6.0
world/
├── cylinder.rs     where a ray meets a cylinder
├── space.rs        Occupancy in 3D
├── plane.rs        Occupancy in 2D
├── travel.rs       how far a body gets on its way, and what stops it
└── shadow.rs       what a solid covers of the floor, and how far a way keeps from it
terrain.rs       Terrain: a grid of heights that leads down to the flat floor at its edges (0.6.0)
contact.rs       what a part of a robot of links touches: World's answer to that trait (0.6.0)
geom.rs          converts between nalgebra and parry3d's glam types, the one place sim meets glam (decided)
generate.rs      WorldGen: seeded aisles, rooms, halls and yards with uneven ground; the showcase worlds are fixed seeds
clock.rs         Clock: fixed step, simulation time; Pacer: pause and playback speed, outside the simulation
robot.rs         the Robot trait, and BodyState: where a robot truly is and how it moves
robot/
├── kinematic.rs    Kinematic over the Drive trait: DiffDrive, Ackermann, Omni; each stops where it runs into something
├── quadrotor.rs    Quadrotor: one rigid body, thrust and body torques, velocity mode (0.5.0)
└── dynamic.rs      DynamicRobot, stepped by thunderjaw-dynamics (feature: dynamics); meets walls and boxes through contact (0.6.0)
plant.rs         Plant, Pendulum, CartPole; Standing puts one in a world as a robot with joints
target.rs        moving targets for the trackers
sensor.rs        the Sensor trait, the Scene that a sensor looks at, and how one is mounted
mover.rs         Mover: shapes on scripted paths that rays and collisions see (0.9.0); a reactivity setting from 0, scripted, to 1, gives way (decided 22 December 2026); a person mover has a body and two legs that swing with its pace (decided)
sensor/
├── fault.rs        delay, jitter and loss for any sensor, off by default; drift, slip and sweep are settings of their own sensor (decided 22 December 2026; from 0.2.0)
├── odometry.rs
├── imu.rs
├── gps.rs
├── lidar.rs        2D and 3D lidar by ray casting
├── depth.rs        depth camera, gives a DepthImage
├── detector.rs     detections with misses and false alarms
├── radar.rs        Radar: direction, distance and closing speed of what flies or moves, all round (0.5.0)
├── spotter.rs      Spotter: a camera that gives directions and no image, and PanTilt, the head that turns it (0.5.0)
├── beacon.rs       BeaconReceiver: range and bearing to known landmarks, each with or without its name
└── joints.rs       JointEncoders for any robot with joints (0.4.0), and foot contact for dynamic robots
radio.rs         Radio: messages between robots that can be late, lost or out of range, and a count of them (0.11.0, decided 1 January 2027)
scenario.rs      Scenario: world, robots, sensors and seed, read from TOML, with a script of timed commands and pass conditions; disturbances join in 0.6.0
scenario/
├── part.rs         At, a solid, a robot, a sensor and a line of the script, as a file has them
├── model.rs        the kinds of robots and sensors that a file can name, and the usual body of each robot
└── text.rs         where in a file a mistake is, and how that is shown
check.rs         Check: a measure, a limit and when it counts; Verdict
fingerprint.rs   one number for the state of a whole simulation
simulation.rs    Simulation and its step, with its Report and every Collision in it; takes core's Command for a robot (velocity, thrusts, joints, stop) from the shell's controls, scripts and link; the Pacer takes those for the clock, and waypoints, goals and exploring go to nav
run.rs           Run: a scenario being played, with its script, its checks and its log; the app, the runner and Python all step it; put adds a solid while it runs, and the log keeps it
lockstep.rs      Lockstep: a robot's own control loop against the simulator, one control period at a time; replays a log (0.7.0)
gait.rs          speed, joint error, falls, foot slip and the other measures of a walk (0.7.0)
record.rs        Recorder: writes the log of a run, or of a simulation that a program steps itself
record/
└── format.rs       what the bytes of a log are, in Thunderjaw's own format (decided 22 December 2026)
replay.rs        Replay: a log read back, step by step or from any moment
replay/
├── read.rs         the header, the index and the blocks, each checked before it is used
└── again.rs        running a log again and comparing two, which give a Comparison
mcap.rs          feature mcap: writes a run log out as MCAP for outside tools, with Foxglove's message types (decided 22 December 2026; 0.4.0 is a proposal)
bin/run.rs       the headless runner, thunderjaw-run; it refuses goals, which need a runner that has nav
```

**Decided (22 December 2026):** `World` carries no number type, because its geometry is always `f64`, and it answers in 2D or 3D and in either type. Every robot implements one `Robot` trait, and a kinematic one implements only `Drive`. The rest of the choices made then are on the sim page, after the fixed-step loop.

**Decided (22 December 2026):** a sensor's settings and its running state are two types, so settings can be copied, compared and written in a scenario file. The rest of the choices made then are on the sim page, under "What every sensor shares".

**Decided (22 December 2026):** scenarios, scripts, logs and the MCAP export take the shape described on this page. The choices are on the sim page, under "Recording and replay".

## World and clock

Release 0.2.0, with terrain added in 0.6.0.

### World and geometry queries (`World`)

The world is a set of solids on a flat floor at z = 0, and from 0.6.0 a height-field terrain, that everything else asks questions of. A solid is a box, a ball, a cylinder or a capsule, anywhere and turned any way. Each gets a number when it is added (`SolidId`), and the floor has one of its own.

- **How it works.** Solids are handed to `parry3d`, which keeps them in a bounding-volume tree. A question walks that tree, so its cost grows with the logarithm of the number of solids: on an Intel Xeon at 2.3 GHz a ray took 0.18 µs among 40 of them and 0.8 µs among 4,000, equally dense, and a way in 2D 0.14 µs and 0.4 µs.
- **Rays.** `cast_ray` gives how far away a ray meets something, which way that faces and which solid it is, for the lidar and the depth camera. A ray that starts in a solid or on its surface meets it at once, with a range of zero and no normal, so a sensor belongs a little in front of what it is mounted on. Up to 30 m away every shape is met to within 1e-9 m. Rays at a cylinder are worked out here, because about one in a million went through it with `parry3d` 0.31.1.
- **In space.** The floor is in the way like any solid. How near a way comes to a solid is found by golden section, since the distance to something convex falls and then rises along it.
- **In the plane.** A solid is in the way if any part of it stands in a band of heights, from 5 cm to 1 m unless `set_band` says otherwise, and then with its whole shadow on the floor (decided 1 January 2027). So a robot passes under a beam and over a doorstep. Under a plank that leans on a wall it is kept out from end to end, also where it would fit.
- **How a shadow is made.** It is a disc, a rectangle with round ends or a convex polygon, and every distance to it is a closed form. Only a leaning cylinder's has none. Its ends get 32 corners each, drawn around them, so it reaches too far by 0.5% of the radius at the most.
- **Takes and gives.** `World` implements `Occupancy`, so every planner can run on the true world before any map exists.
- **Limits.** Shapes stay still until moving obstacles arrive in 0.9.0, described below. Planners treat the robot as a point, and use a wrapper that grows obstacles by its radius (0.4.0). A kinematic robot that drives into a shape stops, and the step reports the collision (0.2.0). Both were decided on 19 December 2026 (gaps G5 and G12). A dynamic robot meets shapes through contact instead: from 0.6.0 the contact solver pushes it back from walls and boxes (decided 21 December 2026). Any touch counts as its collision, except a foot on something that faces up, and it counts once for as long as it lasts (decided 24 December 2026). A kinematic robot does not climb terrain: it stays on the flat floor, and a hill is an obstacle to it.

### Moving obstacles (`Mover`)

Release 0.9.0. **Decided (19 December 2026):** brought forward from after 1.0.0, so that lidar tracking and scenes with people or traffic work before 1.0.0 (gap G3 on the algorithms page). The details below are proposals.

- **How it works.** A shape in the world follows a scripted path: timed waypoints, played once or looped, or a constant velocity. Each step moves every mover before the sensors run, so lidar rays, depth cameras and collision checks all see it where it is at that instant. Decided (19 December 2026): a mover that stands for a person is person-shaped, a body and two legs that swing in step with its pace, so a lidar sees the leg pair and body a real person gives; the app draws it as a walking figure (question D3 on the demos page). The stride cycle and body sizes are proposals still to write.
- **Takes and gives.** Read from the scenario file. Gives its true track each step, for scoring trackers.
- **Parameters.** Shape, path, speed, and whether it loops.
- **Limits.** Decided (22 December 2026): each mover has a reactivity setting from 0, where it follows its script and does not react to robots, to 1, where it gives way to a robot by a simple rule. Decided (22 December 2026): it gives way by slowing down on its own path, from 2 m away, and stops at 0.8 m; it never steps aside. A value in between slows it by that share. It reacts to where the robots stood at the end of the last step, so a run still repeats. A planner learns of them only through the robot's sensors and its map, never from the world directly.

### World generator (`WorldGen`)

Release 0.4.0. **Decided (19 December 2026):** a seeded world generator in `sim`, so that tuning runs cover many worlds and each showcase world is a fixed seed (need D2 on the demos page). The details below are proposals.

- **How it works.** A world type, its parameters and a seed go in, and a `World` comes out: aisles of shelving for a warehouse, rooms joined by doors for an office, or an open hall with scattered obstacles, and from 0.6.0 a yard: uneven ground with bumps of 4 cm, crates, and a house with two rooms at its far end (the yard decided 25 December 2026). The parameters set things such as aisle width or room count, and the seed fixes every other choice, so a seed names one world exactly.
- **Takes and gives.** Gives a `World`. A scenario can name a world by type, parameters and seed instead of listing its shapes.
- **Parameters.** World type, size, the type's own parameters, seed.
- **Limits.** A generated world must have a free path between its start and goal areas. In a yard it is at least 80 cm wide, because on a robot's own map a way can look up to 10 cm narrower than it is. A seed that gives none is reported, not silently redrawn, so that a seed always names the same world. Generated worlds hold no movers; the scenario adds those.

### Fixed-step clock and step order (`Clock`, `Simulation`)

One call to `step` moves the whole simulation forward by one fixed interval, in a fixed order.

- **How it works.** Each step applies the commands that have arrived, advances every robot, moves the clock on, samples each sensor that is due, and reports what happened and which readings arrived. Robots and sensors are visited in the order the scenario lists them, which is the order they were added in.
- **Orders.** `send` refuses an order that the robot has no way to carry out, so a mistake shows where it is made. A car and a robot on two wheels cannot go sideways. The rest wait for the next step. Each holds until the robot's next one.
- **Sensor rates.** A sensor fires every whole number of steps. A 10 Hz lidar on a 1 ms step fires every 100th step.
- **Why it repeats exactly.** Time is an integer, the order is fixed, and each sensor draws from its own generator stream, which goes by the sensor's [name](core.md#seeded-noise-rng-gaussian). The same seed, scenario and commands therefore give the same log, headless or in the app. CI holds two whole runs to that [on every platform](core.md#the-same-result-on-every-platform).
- **Comparing runs.** `fingerprint` gives one number of 64 bits for the time and for every robot: where it is, how it moves and what it remembers, such as where a car's wheels point. Compared after every step, it finds the first step where two runs part. It is the hash FNV-1a (RFC 9923).
- **How long it takes.** On an Intel Xeon at 2.3 GHz, a step of one robot among 100 solids takes 0.25 µs in the open and 0.5 µs close beside a solid. While it pushes against one, a box against a box takes 3 µs and a round robot against a round post 35 µs, which is 2% of real time with steps of 2 ms. `f32` and `f64` are about the same. `just bench sim` measures it.
- **For somebody who watches.** A `Pacer` says how many steps are due after so much real time. It pauses, goes ahead by some time and changes speed. After a gap, such as a window that was hidden, it makes up for 0.25 s at the most.
- **If a step fails.** A robot fails in one if it is to go more than 2,500 times its own width, or if it is one of your own and gives an error. Some robots have then moved and others not, so the simulation refuses every later step.
- **Parameters.** The step length is set by the scenario. Dynamic robots need 2 ms or finer, because the quadruped's loop runs at 500 Hz.
- **Limits.** All robots in a simulation share one step length. A sensor rate that does not divide the step rate moves to the nearest one that does, and is refused if that is more than 5% away (decided 22 December 2026).

**Decided (22 December 2026):** the world always works in `f64` inside, whichever type a robot uses. A 2D question counts only what stands between 5 cm and 1 m above the floor, and a scenario can change that band. A collision is reported once, on the step it begins, with the shape, the point, the surface normal and the speed, and counts as new only after the robot has been 1 cm away. A new kinematic robot is one function from an order to a motion (`Drive`). Rotor thrusts are an action in core's `Command`. The simulator refuses goals and waypoints and points to the `Navigator`, which plans. Pausing and playback speed live in a `Pacer` outside the simulation. Runs are compared by a fingerprint of the whole state after each step.

### Collisions (`Collision`)

Release 0.2.0. A kinematic robot has no forces to push it back. It stops where it runs into something, and the step reports that once.

- **How it works.** A robot goes along an arc in each step. The arc is looked at in parts shorter than a quarter of the robot's width, so it jumps over nothing. The first part that is blocked is searched, first right ahead and then by halves, until the place is known to a micrometre. `parry3d` says at each place whether the two overlap.
- **Where it stops.** One or two micrometres before the solid. Without that gap, rounding would decide whether the robot overlaps what it stands at, and hold it there. So a robot can always back off or slide along a wall, and a round one can turn.
- **What is reported.** The time, the robot, the solid, the point, which way the surface faces there, and how fast that point of the robot went. In a corner there is one for each wall.
- **When it is new.** After the robot was 1 cm away from that solid. Until then, pushing on and sliding along it belong to the same collision.
- **Limits.** Between two looks a corner of the robot can brush a corner of a solid, by half of what the robot goes in a step at the most: 1 mm at 1 m/s and steps of 2 ms. Robots pass through one another until 0.11.0.

## Robots and plants

A kinematic robot moves by its motion model with no forces. A plant is a small system with real dynamics, built in so the controllers have something to balance.

| Model | Type | State | Command | Release |
| --- | --- | --- | --- | --- |
| Differential drive | `DiffDrive` | x, y, heading | Forward speed and turn rate | 0.2.0 |
| Ackermann | `Ackermann` | x, y, heading, steering angle | Forward speed and turn rate, which the car turns into a steering angle | 0.2.0 |
| Omni | `Omni` | x, y, heading | Body-frame velocity in x and y, and turn rate | 0.2.0 |
| Quadrotor | `Quadrotor` | Position, velocity, orientation, angular rate | Rotor thrusts, or velocity and yaw rate | 0.5.0 |
| Pendulum | `Pendulum` | Angle and angular rate | Torque at the pivot | 0.4.0 |
| Cart-pole | `CartPole` | Cart position and speed, pole angle and rate | Force on the cart | 0.4.0 |
| Moving target | `Target` | Position and velocity | None; follows a motion model or a script | 0.3.0 |

### Differential drive (`DiffDrive`)

Two driven wheels on one axle, the model of most indoor robots.

$$\dot{x} = v\cos\theta,\qquad \dot{y} = v\sin\theta,\qquad \dot{\theta} = \omega$$

- **How it works.** Over one step the speed and turn rate are constant, so the robot moves along a circular arc. The arc has a closed form, which is used in place of a numerical integrator.
- **Parameters.** Wheel base, and limits on speed and acceleration, forward and in turning. Every kinematic model keeps to its limits, so a controller cannot ask for an instant change. Decided (26 December 2026): a command that is too fast is slowed as a whole and [keeps its curve](core.md#the-velocity-command-velocitycommand). A change that is too quick is shared out in the same way, so both speeds arrive together and no wheel goes too fast on the way.
- **Limits.** Wheels never slip. Wheel slip appears only as noise in the odometry sensor.
- **Follows.** LaValle, *Planning Algorithms* (2006), section 13.1.2.2.

### Ackermann (`Ackermann`)

A car: the front wheels steer and the robot cannot turn on the spot.

- **How it works.** The kinematic bicycle model. The turn rate is the speed times the tangent of the steering angle, divided by the wheelbase. The steering angle moves toward its command at a limited rate.
- **Parameters.** Wheelbase, maximum steering angle, steering rate, speed and acceleration limits. It has no limit on its turn, because its steering is that limit. Asked for a tighter turn than it can make, it makes its tightest.
- **Limits.** Valid at low speed, where tyres do not slip sideways. It gives the planners and the Stanley tracker a robot with a minimum turning radius.
- **Follows.** LaValle, *Planning Algorithms* (2006), section 13.1.2.1.

### Omni (`Omni`)

A robot that can move in any direction while turning, as with mecanum or omni wheels.

- **How it works.** The commanded body-frame velocity is rotated into the world frame and integrated.
- **Limits.** No wheel model. It is the simplest robot for testing filters and planners.

### Quadrotor (`Quadrotor`)

A flying robot for planning and tracking in three dimensions.

- **Decided (19 December 2026).** The quadrotor is one rigid body driven by thrust and body torques, with a velocity-command mode on top.
- **How it works.** The state is position, velocity, orientation as a quaternion and angular rate. Four rotor thrusts give a total thrust along the body's up axis and three body torques, and the Newton-Euler equations of one rigid body are integrated at the simulation step. The equations are closed form, so the model lives in `thunderjaw-sim`, needs no `thunderjaw-dynamics`. It lands in 0.5.0, moved from 0.4.0 to keep the first public release small (decided 21 December 2026).
- **Two command levels.** As proposed: rotor thrusts, for control demos; or velocity and yaw rate, which an inner attitude loop turns into thrusts, so that planners and path trackers can use it like the ground robots. The inner loop sits in the model, as joint gains sit in the actuator model. The velocity arrives in the shared velocity command, which carries an upward speed so the quadrotor can climb (decided 22 December 2026).
- **What it enables.** LQR hovering a flying plant about a linearised operating point, attitude control, and 3D flight on paths from A\*, Theta\* or RRT, over a 3D grid of the true world from 0.5.0 and over the voxel map from 0.9.0. The IMU sees real tilt.
- **Limits.** Drag is a linear term at most. No rotor spin-up, ground effect or wind.
- **Follows.** Mahony, Kumar and Corke, "Multirotor aerial vehicles" (2012); Mellinger and Kumar, "Minimum snap trajectory generation and control for quadrotors" (2011).

### Pendulum and cart-pole (`Pendulum`, `CartPole`)

The two classic control plants: swing a pendulum up, and balance a pole on a moving cart.

- **How it works.** Each is a set of closed-form equations of motion with mass, length, friction and gravity as parameters. They are integrated with fourth-order Runge-Kutta at the simulation step. Decided (23 December 2026): each is a robot with joints, so joint torques push it, joint encoders read it, and a scenario file can say where each joint begins. The dynamics crate keeps semi-implicit Euler.
- **What they are for.** They give PID and LQR an unstable system to hold, and give LQR a model to linearise. They are also the first check of `thunderjaw-dynamics`, which must reproduce the same pendulum.
- **Follows.** Tedrake, *Underactuated Robotics* (course notes); Barto, Sutton and Anderson (1983) for the cart-pole.

### Moving targets (`Target`)

Points that move through the world so that the trackers have something to follow.

- **How it works.** A target follows one of the tracking motion models with random accelerations, or a scripted route. The simulator keeps each target's true path, so a tracker's output can be scored against it.
- **Limits.** A target is a point seen only by the detection sensor, and from 0.5.0 by the radar and the tracking camera. Lidar rays do not hit it. For objects that lidar sees, use the moving obstacles described above, from 0.9.0 (gap G3).

## Sensors

Each sensor reads the true state of the world and returns a measurement with realistic errors, drawn from its own seeded stream. The four of 0.2.0 are built as described here, and the noise models of the others are proposals.

| Sensor | Output | Measures | Noise model | Release |
| --- | --- | --- | --- | --- |
| Wheel odometry | `Odometry` | Pose and twist integrated from wheel motion | Error that grows with the square root of distance and rotation, so the pose drifts without bound | 0.2.0 |
| IMU | `ImuSample` | Angular velocity, and acceleration including gravity, along the sensor's own axes | White noise plus a slowly wandering bias on each axis | 0.2.0; on dynamic robots 0.6.0 |
| GPS | `PositionFix` | Position with a covariance, at a low rate | White noise, with optional dropouts | 0.2.0 |
| 2D lidar | `LaserScan` | Range along evenly spaced beams in a plane | Gaussian range noise, no return beyond maximum range | 0.2.0 |
| Detection sensor | `Detection` | Position of each target in view | Each target missed with a set probability, plus false alarms | 0.3.0 |
| Beacon sensor | `RangeBearing` for each landmark | Range and bearing to each known landmark in view, with its identity; each of the three can be left out | Gaussian noise on range and on bearing; nothing beyond maximum range | 0.3.0 |
| Radar | `Sighting` for each target | Direction, distance and the speed toward or away, all round once a turn | Gaussian noise on each; misses that grow with distance, false alarms, and near targets that blur into one | 0.5.0 |
| Tracking camera | `Sighting` for each target | Direction only, of what is in its picture | Gaussian noise; misses, false alarms, and nothing that is too small in the picture | 0.5.0 |
| Joint encoders | `JointState` | Joint positions and velocities | Position rounded to the encoder's resolution | 0.4.0 |
| Foot contact | Contact flags | Whether each foot is touching | A force threshold on the contact solver's result | 0.6.0 |
| 3D lidar | `PointCloud` | Range along beams in several stacked rings | Gaussian range noise | 0.9.0 |
| Depth camera | `DepthImage` | Depth at each pixel of a pinhole camera | Noise that grows with the square of depth, with a minimum and maximum range | 0.9.0 |

### What every sensor shares

- **One trait.** `Sensor::sense` is called when a reading is due. It takes what the sensor remembers, the scene (the world, the robot's true state, its own place, the time, and later the targets and the landmarks) and a generator for its noise. It returns a measurement, or nothing, and the simulation stamps it. A second generator, for faults, joins in 0.3.0 with the first sensor that has one of its own.
- **Every step.** `Sensor::follow` is called after each step, for a sensor whose reading depends on the way and not only on where it ended (decided 1 January 2027). Wheel odometry is the one that needs it.
- **Mounting.** Each sensor has a fixed transform from the robot's body, so a lidar can sit off-centre or tilted. A head that turns joins in [0.5.0](#radar-and-tracking-camera). Wheel odometry is of the whole robot and has none. The first reading comes one interval after the mounting.
- **Names.** A sensor draws from the run's seed, by the robot's name and its own, such as `rover/lidar`. One more sensor then changes no reading of another. A name can be given once on each robot.
- **Readings.** The step's report holds every reading of the step, and gives those of one sensor back as the type that they are. A sensor of your own gives one of the types in `core`, or a list of numbers.
- **How long they take.** On an Intel Xeon at 2.3 GHz a reading of the wheels, the IMU or the GPS takes 0.2 to 0.3 µs, and wheel odometry 0.1 µs more for each step. A scan of 360 beams takes 76 µs among 60 solids and 86 µs among 1,000.
- **Noise can be switched off.** Every noise term has a zero setting, which gives a perfect sensor for debugging an algorithm before testing it under noise.

**Decided (22 December 2026):** a sensor's settings are plain data, and what it remembers sits in a separate state type. A sensor rate that would have to move by more than 5% to fit the step is refused. Delay, jitter and loss can be set beside any sensor, drift, slip and sweep belong to their own sensor, and one switch turns them all on or off. Readings from one sensor never overtake each other. In a scan or a depth image, infinity means nothing was hit, minus infinity something too near to measure, and NaN a lost reading. An odometry pose starts at zero in its own frame, and a camera looks along its x axis like every other sensor.

### Wheel odometry

- **How it works.** The true motion of each step is taken as a move forward, a move sideways and a turn. Noise is added to each part, with a variance in proportion to the distance driven and the angle turned, so the error does not depend on how often the sensor reads (decided 22 December 2026). The noisy parts are added to the sensor's own running pose. By every step, and not from one reading to the next, a robot that drives to and fro gets the error of all that it drove.
- **What it gives.** The pose since the sensor was mounted, and the mean velocity since the last reading with its covariance. A part that has no error has a variance of zero, so a filter that cannot do with that adds its own.
- **Parameters.** Four noise weights, and optional fixed errors in wheel radius and wheel base. The first makes every way and every turn too long or too short, and the second only the turns, so the estimate bends steadily to one side. With the weights at first, a robot is off by 6 cm along and 18 cm across after 10 m ahead, as a deviation.
- **Why it matters.** This is the drifting estimate that the filters, the scan matcher and SLAM all exist to correct.
- **Follows.** The odometry motion model in Thrun, Burgard and Fox, *Probabilistic Robotics* (2005), section 5.4, with the noise placed on forward, sideways and turn, and with variances that grow with the way and not with its square.

### IMU

- **How it works.** The average turn rate and acceleration since the last reading are taken from the robot's true motion (decided 22 December 2026), gravity is added, and both are given in the sensor frame. Each axis then gets white noise and a bias that performs a random walk.
- **What adds up.** The average comes from the pose and the velocity at its two ends, along the axes that the sensor has half way between. So readings without noise add up to the true speed, over a crash too: after a minute they are off by less than 0.1 µm/s, and by 0.01 mm/s in `f32`. The motion is worked out in `f64` for both types, since the roundings of an `f32` add up to a tilt.
- **Parameters.** Noise density, bias walk and the spread of the bias at the start, for the gyroscope and for the accelerometer. They are `core`'s `ImuNoise`, which a filter takes as well. One that nobody has set is like a small real chip, Bosch's BMI088, whose data sheet does not say how the bias walks, so that comes from the sensor file of the EuRoC data set.
- **Limits.** No scale-factor error, axis misalignment, temperature effects or highest reading. The bias walks without an end, which fits some minutes better than days. A turn by more than half a round between two readings looks like a smaller one the other way, which at 100 Hz takes 50 turns a second. A kinematic robot's acceleration comes from differencing its velocity, so it is only as smooth as the commands.
- **Follows.** Woodman, "An introduction to inertial navigation" (2007), sections 3.2 and 4.2.

### GPS

- **How it works.** The true position of the antenna plus Gaussian noise, in the world's frame, reported with its covariance. A receiver can have times, and boxes in the world, with no fix. There it gives no reading.
- **Parameters.** One deviation for the two level axes, one for the height, and the outages. They are 1.5 m and 2 m unless set, as a small receiver has under an open sky (u-blox NEO-M9N).
- **Limits.** Real GPS error drifts slowly and is not white. A slowly drifting bias with rare jumps is part of the optional fault layer described below (decided 22 December 2026; the model is a proposal).

### Lidar, 2D and 3D

- **How it works.** One ray is cast into the world for each beam, and the hit distance is returned with range noise. A 2D lidar, `Lidar2`, sweeps one plane. A 3D lidar stacks several rings at set elevation angles and returns a point cloud (0.9.0).
- **Where the beams go.** They are spread evenly over the field of view, from the right to the left, with the sensor's x axis in the middle. A lidar that looks all the way round does not measure its first direction twice, and one with a single beam looks ahead.
- **Noise.** Each beam draws its error whether it hits something or not, so what one beam meets changes no other. The range with its error is then held against the shortest and the longest: too near gives minus infinity, and too far infinity.
- **Parameters.** Number of beams, field of view, minimum and maximum range, range noise, and for 3D the rings and their angles. Unless set, a 2D one has 360 beams all round, from 10 cm to 12 m, with a deviation of 1 cm.
- **Limits.** It does not see the robot it is on, nor any other. A scan is taken at one instant, so there is no distortion from the robot moving during a sweep, unless the optional fault layer described below gives each beam its own time. Surfaces have no reflectivity, so intensity carries no information.

### Depth camera

- **How it works.** One ray per pixel of a pinhole camera gives a depth image, a DepthImage in core, which the depth-to-cloud function in thunderjaw-cloud turns into a point cloud in the camera frame (0.9.0).
- **Parameters.** Resolution, field of view, range limits and the noise growth with depth.
- **Limits.** One ray per pixel is costly at high resolution, so the default resolution is kept low. No colour image is produced.
- **Follows.** Khoshelham and Elberink (2012) for the growth of depth noise with range.

### Detection sensor

- **How it works.** For each target inside the field of view, with nothing solid in between, the sensor reports its position with Gaussian noise, or misses it with probability one minus the detection probability. It then adds a random number of false alarms, drawn from a Poisson distribution and placed uniformly in the field of view, and puts the list in random order (walls and order decided 22 December 2026).
- **Parameters.** Detection probability, false-alarm rate, position noise, range and field of view.
- **Why it matters.** Misses and false alarms are what make data association hard, and they are the standard assumptions the tracking algorithms are derived under.
- **Follows.** Bar-Shalom, Li and Kirubarajan, *Estimation with Applications to Tracking and Navigation* (2001).

### Beacon sensor

Release 0.3.0. **Decided (19 December 2026):** a beacon sensor in `sim` gives range and bearing to known landmarks, with noise (gap G11 on the algorithms page). **Decided (1 January 2027):** the name, the distance and the direction can each be left out.

- **How it works.** The scenario places landmarks at fixed positions, and each has a number. When the sensor is due, it casts one ray to each landmark within its range and field of view. Each one that nothing solid hides gives a reading, with Gaussian noise on what is measured.
- **What can be left out.** `names`, `ranges` and `bearings` are all on unless set. A sensor that measures neither distance nor direction is refused. Readings without names come in random order, so that the order gives nothing away.
- **Takes and gives.** A list of `RangeBearing`, in which each of the three may be missing. `thunderjaw-filters` has a measurement model for both numbers and one for each alone, so any of its filters can localise against the landmarks before a map exists.
- **Without names,** the program says which landmark a reading belongs to. The filters tell it how likely each one is, and in the particle filter each particle can take the likeliest for itself.
- **Parameters.** What is left out, the deviation of the distance (0.1 m) and of the direction (0.03 rad), the maximum range (10 m), the field of view (all round), and `detects`, the chance that a landmark in view is heard, 1 unless set. The landmarks belong to the scenario, so every robot hears the same ones.
- **Follows.** The landmark measurement model in Thrun, Burgard and Fox, *Probabilistic Robotics* (2005), chapter 6.

```toml
sensor = { beacon_receiver = { names = false, detects = 0.95 } }
```

What is left out decides whether a robot that was picked up and put down elsewhere finds its place again. In the trial code, 100 robots (seeds 0 to 99) were moved by at least 4 m in a room of 12 by 16 m with six landmarks, and had 12 s to find themselves. How many were right to 0.5 m and 0.3 rad and stayed so:

| What the sensor gives | Stands for | EKF | Particle filter, spread out again |
| --- | --- | --- | --- |
| Name, distance and direction | A marker with a code on it, seen by a camera | 92 | 100 |
| Distance and direction | Reflectors, as many factory vehicles steer by | 4 | 100 |
| Name and distance | Radio anchors | 39 | 100 |
| Name and direction | Lamps or radio beacons | 35 | 100 |

Without names, the EKF takes each reading for the likeliest landmark, and each particle does the same for itself. The particle filter did not find a single one by itself, because its particles are all at the old place. The program has to see that no particle fits any more, three times in a row here, and spread them over the room again. Spreading 2,000 was too few: one survived, 94 robots were found again and the filter was far too sure of where. With 50,000 spread once, held against readings taken to be four times as rough, and 2,000 of them drawn by weight and moved by about 0.1 m each, half of the robots knew their place after 0.5 s, and after 1.5 s with distances only.

### Radar and tracking camera

Release 0.5.0, or later in 0.5.x. **Decided (1 January 2027):** a radar that looks all round, and a small camera that turns and zooms, for the [Sky watch](demos.md#sky-watch-050) demo. Everything below is a proposal, and so are the names.

- **Radar (`Radar`).** Once a turn it gives the direction, the distance and the speed toward or away of each target. An echo gets weaker with the fourth power of the distance, and the chance to see a target falls with it. Two targets that are close in all four numbers give one reading between them.
- **Camera (`Spotter`).** It gives the direction of each target in its picture, as a detector network behind a real camera would, and no image. Camera vision stays [out of scope](overview.md#non-goals). A target has to fill some pixels to be seen, so a narrow view reaches further than a wide one.
- **The head (`PanTilt`)** turns and tilts at a limited speed on command and carries the camera. Until then every sensor is fixed to its robot.
- **What they see.** Moving targets and robots that fly. The detection sensor sees only the first.
- **Takes and gives.** A list of `Sighting`, in which the distance and the speed may be missing, as the parts of a beacon's reading may. `filters` has a measurement model for each.
- **The radar in the trial.** One turn a second. Deviations of 2 m, 0.75° sideways, 1.5° in height and 0.5 m/s. It sees a small drone 96 times in 100 at 500 m, 85 at 700 m and 52 at 1 km, and gives three false alarms a turn. Targets within 5 m, 3° sideways, 6° in height and 1 m/s of each other give one reading. The angles and the turn are near those of small radars on sale ([EchoGuard](https://www.echodyne.com/media/zixmcptm/ts-echoguard-echodyne_6ja.pdf), [IRIS](https://www.robinradar.com/hubfs/IRIS%20product%20sheet%20042026.pdf)). The rest is a guess.
- **The camera in the trial.** Ten pictures a second of 1,920 pixels across, 3° to 40° wide, on a head that turns at 60° a second. A deviation of 1 mrad, or half of that if it is fixed. It sees a drone that fills 8 pixels nine times in ten, and gives a false alarm in one picture of twenty. The 8 pixels fit [a test with a drone 289 mm wide](https://www.acin.tuwien.ac.at/file/publications/iat/pre_post_print/2024_ojdanic_spie.pdf), which a detector found reliably (a mean average precision above 0.9) once 38 mm could be told apart against clear sky. In front of a busy background it took 9.3 mm, so about 31 pixels.
- **Limits.** All directions of a turn are taken at one instant. No birds, no wind, and the station knows its own place and heading exactly.

### Joint encoders and foot contact

- **How it works.** Joint positions are read from any robot with joints, which are the pendulum and the cart-pole from 0.4.0 and dynamic robots from 0.6.0, and rounded to the encoder's resolution, and velocities are reported with noise. A foot is reported in contact when the contact solver's normal force on it passes a threshold.
- **Limits.** Foot contact exists only on dynamic robots, which need the `dynamics` feature.

### Limits shared by all sensors

By default a measurement is delivered in the step it is taken, with no transport delay. Latency matters for control on real robots, and for joints it is modelled in the actuator, not the sensor.

**Decided (22 December 2026):** sensors gain an optional layer of faults, off by default, so that a scenario can make them misbehave as real ones do: readings that arrive late, drift, slip or drop out. Every headline demo is reported with faults off and on. With faults off, each sensor behaves exactly as described above. The details were settled on 28 December 2026.

**Decided (28 December 2026):** each fault arrives with the release whose algorithms have to cope with it.

| Fault | Where it is set | Release |
| --- | --- | --- |
| Late readings: `delay`, and `jitter` on top of it, spread evenly from nothing to its value | `faults`, beside any sensor | 0.2.0 |
| Lost readings: `loss`, the chance that one never arrives | `faults`, beside any sensor | 0.2.0 |
| Wheel slip: now and then the wheels count more than the robot moves | `slip` of the wheel odometry | 0.3.0, for the filters |
| GPS drift: an error that wanders slowly and at times jumps, which the receiver does not report | `drift` of the GPS | 0.3.0, for the filters |
| The lidar's sweep: each beam has its own time, so a scan bends while the robot moves | `sweep` of the lidar | 0.9.0, with the step in `cloud` that undoes it |

```toml
[[robots.sensors]]
name = "lidar"
hz = 10.0
sensor = { lidar2 = { beams = 181 } }
faults = { delay = 0.03, jitter = 0.02, loss = 0.05 }
```

- **When a late reading comes.** It is in the report of the first step at or after its arrival, and keeps the time at which it was taken. Where the robot was then is for the program to remember, since the [frame tree](core.md#frames-and-stamped-values-frameid-stamped-framed-frametree) knows only the latest place.
- **In what order.** The readings of one sensor never overtake each other, as on a cable. If the jitter is longer than the time between two of them, some wait for the one before. At 50 Hz and with a jitter of 200 ms they are 137 ms late on average and not 100, and none is more than 200. What arrives in the same step is listed by sensor, and then from old to new (decided 1 January 2027).
- **What is lost** leaves no trace in the report, as a robot would not know of it either. Each reading is lost or not by itself. A real link loses several in a row, which is left out.
- **How a run still repeats.** Each sensor draws its faults from a stream of its own, so they never change what a reading says, nor anything of another sensor. Every reading takes its draws, also if nothing is set, so which ones are lost goes by the loss alone and not by the delay or by what was set before. Switched off before the first step, they leave a run that is the same to the last bit as one without.
- **During a run** the settings (`set_faults`) and the switch (`switch_faults`) count from the next reading on. What is on its way arrives as it would have, and later readings wait for it.
- **What is refused** as it is set: a delay or a jitter below zero, and a loss outside 0 to 1. The trial code took a loss of 5.0 and dropped every reading without a word.
- **Off with one switch.** A sensor without a `faults` entry has none, and the runner's `--no-faults` turns off those that a file sets.

## Radio between robots (`radio.rs`)

Release 0.11.0. **Decided (1 January 2027):** a scenario can put a radio between its robots, which is off by default. Studies of robot teams that explore with limited communication need messages that can fail, and a robot that works but is not heard.

- **What goes through it.** Every message from one robot to another: what robots [tell each other](nav.md#what-robots-tell-each-other-sharers), and messages of a program's own. Those are plain bytes, to one robot or to all, such as a bid for a task.
- **What can be set.** The range, what a wall costs, random loss, a delay and a data rate, in a `[radio]` section of the scenario.
- **Where it is.** In `sim`, which has the walls, the clock and the random streams. The server in [`link`](link.md) passes messages through the same radio, so robots driven by one program and by several are treated alike. `link` still depends on `core` alone.
- **What stands in the way.** Shelves, machines and crates count as walls do. Proposed: a radio that is set by its range needs line of sight, so anything solid between two robots blocks it, unless the scenario says what a wall costs.
- **Passing on.** The radio passes a message on through other robots when the way to the one it is for is too long or blocked, as the mesh radios that are sold do (decided 1 January 2027). A robot passes on without its program knowing, and it can be switched off.
- **What it counts.** For each pair of robots, the messages and the bytes sent, heard and lost, and the longest time that one did not hear the other. The log keeps the counts, and a pass condition or the lab can use them.
- **How a run still repeats.** Each pair draws from a stream of its own in each direction, which goes by the robots' names. Late messages wait in a queue, as late readings do.
- **Limits.** It decides for each message whether and when it arrives. It does not model waves, or robots that disturb each other by sending at the same time.

**Decided (1 January 2027):** a scenario can also name a radio that is sold, in place of setting each value, and can then change single values.

```toml
[radio]
model = "microhard-pmddl2450"
power = 20.0 # dBm, in place of the 30 dBm of its data sheet
```

- **What a name stands for.** One product and not its maker, since most makers sell several: its frequency, transmit power, channel width, and the weakest signal it still hears at each data rate. Each value comes from the maker's public data sheet, which the code names with its date. A value that the maker does not publish is worked out, and marked as that.
- **Signal strength.** These values need a model in decibels, so a wall costs decibels: what arrives is the power sent, less the loss over the distance and the loss in each wall. The data rate falls with the signal, as far as the product says at which signal. A plain range stays as the other way to set a radio, for tests that need a robot out of reach.
- **Which ones.** Products of Persistent Systems (MPU5), Rajant, Domo Tactical Communications and Microhard first, and others by the same rule. Their names say where the numbers come from. The makers have no part in Thunderjaw, and nobody has compared the results with their radios.
- **Walls decide, not distance.** Indoors it is walls and other solid things that cut radios off, and seldom the distance. By ITU-R P.2040-2, 20 cm of plain concrete take about 15 dB at 2.4 GHz and 26 dB at 5.5 GHz, 10 cm of brick 3 to 4 dB, and metal nearly everything. Steel in the concrete, echoes and the low antennas of robots come on top, and a data sheet says nothing about them. A radio worked out from data sheets alone would therefore get through more walls than a real one.

Settled when 0.11.0 opens: the loss in each material, and how the world says what lies in a way and how thick it is, for today it says only whether a way is free. A named radio also needs a margin for what its data sheet leaves out, and a check against a real radio behind real walls. Also open is how a message finds its way through other robots, what each of them adds in time and takes of the data rate, and how passed-on messages are counted.

## Scenarios, recording and replay

Release 0.2.0. These are not algorithms, but they decide what a demo can be made of.

### Scenarios (`Scenario`)

- **What it holds.** The world's shapes, and its terrain from 0.6.0, each robot with its model, start pose and body, each robot's sensors with their mounting, noise and faults, the step length, the length of the run and the seed.
- **How it works.** A scenario is a plain value that reads from and writes to a TOML file. A scenario built in code, in Rust or in Python, is the same value, so anything arranged in code can be saved and opened in an app. `build` makes the simulation, and a robot or a sensor that no file can name is added to that. `find_robot` and `find_sensor` give the ids of what the file names.
- **The file.** It says `format = 1`, and another number is refused before all else. What it leaves out has its default, and a saved one leaves out only the zeros of a place and lists without an entry. A place is turned by its yaw, its pitch and its roll in that order, as [the conventions](conventions.md) have it. [`scenarios/route.toml`](../scenarios/route.toml) is the run behind the gate of 0.2.0, and [`scenarios/everything.toml`](../scenarios/everything.toml) has every kind of robot, sensor, fault and shape. [`late_lidar.toml`](../scenarios/late_lidar.toml) and [`parking.toml`](../scenarios/parking.toml) are smaller examples. The first sentence of each file says what it shows.
- **The body.** A robot that is given none gets the usual one for its kind (decided 1 January 2027). On two wheels it is a cylinder 1.4 times as wide as the wheels are apart, and as high as that distance. A car gets a box over both axles, 1.4 times as long as they are apart and 0.6 times as wide and high. One that goes any way has no size in its settings, and gets a cylinder 42 cm wide and 30 cm high.
- **What is refused.** A mistake in the text, with its line: a word that means nothing or is missing, and a number that no shape and no order can have. A mistake in what the text says, before the first step and with the solid, robot or sensor that it is in: settings, rates and faults that make no sense, a name used twice, and a robot that starts in something or not on the floor.
- **Limits.** From 0.2.0 a scenario also holds a script of timed commands and pass conditions, so a gate is a scenario that checks itself. Disturbances join as their physics arrives, such as pushes in 0.6.0, which a script gives beside its orders (decided 24 December 2026). This was decided on 19 December 2026 (gap G7). Its syntax is [below](#the-script-and-the-pass-conditions).

### The script and the pass conditions

**Decided (28 December 2026).** Both are lists in the scenario file, and each entry stands by itself.

```toml
[[script]]
time = 4.0
robot = "rover"
order = { velocity = { forward = 0.5, turn = 0.5 } }

[[script]]
time = 10.0
robot = "rover"
order = "stop"

[[pass]]
name = "gets there"
measure = { distance = { robot = "rover", to = [3.0, 0.0, 0.0] } }
at_most = 0.05
```

- **An order** acts on the first step that begins at or after its time, and holds until the next one for that robot. Orders of the same time act as the file lists them. TOML also takes the script as one array, with an order on each line.
- **What a script can say.** `velocity` and `stop` in 0.2.0. `put` joins in 0.3.0. Goals and waypoints join in 0.4.0, with the planners that carry them out.
- **A robot picked up and put down elsewhere** (decided 1 January 2027, for 0.3.0): `order = { put = { x = 2.5, y = 5.8, yaw = 1.5 } }` has the robot stand there from the step it acts on. What it was ordered before still holds, so it drives on from there. As proposed, nothing tells it: the wheels do not count the way, the IMU does not feel it, and the step reports no collision. A place in which the robot would stand in something is refused, as its start is. An app or a program can send the same order, and the log keeps it, so the run can be repeated and saved.
- **A pass condition** has a name, a measure and a limit, `at_most`, `at_least` or both. `when` says which moment counts: `at_end` unless it is set, `always` for the worst one, and `once` for the best. `because` can say where the limit comes from. In 0.2.0 the measures are the distance from a robot to a place, how often a robot ran into something, and a number that the program gives by name.
- **The verdict** has for each condition the one value that decided it, how far that is inside the nearer limit, and when it was measured, which for equal values is the first time. Everything is measured after every step. What was never measured has not passed, and neither has a value that is not a number. While a run goes on, `Run::standings` says of each condition whether it is decided already, which is what a view shows: one that always has to hold has failed for good after one miss, and a count of collisions never goes down again.
- **A program of its own** steps the run, reads its reports and sends orders. Of two orders for one step, the script's counts. A run ends with the first step that reaches its duration, and a step after that is refused (decided 1 January 2027).
- **What is refused** before the first step, with the entry's name or its place in the list: a robot that is not there, an order that its robot cannot carry out, an order timed before the start or after the last step begins, which would never act, two pass conditions with one name, a pass condition without a limit, a limit that is not finite, and limits that nothing can meet, such as a distance of at most -1 or an `at_least` above the `at_most`. In the trial code a condition without a limit, and one of at most infinity, passed with the robot 96 m from its mark.
- **Without pass conditions** a scenario runs, and the runner says that it checked nothing. Such a run has not passed, so that a test never rests on an empty list.

### Headless runner

- **How it works.** A command-line binary loads a scenario, steps it as fast as the machine allows and writes a log. Every release gate is a headless run that checks a number.

```text
thunderjaw-run <scenario> [--log <log>] [--seed <number>] [--no-faults] [--f32]
thunderjaw-run --again <log>
thunderjaw-run --compare <log> <log>
```

- **What it answers.** One line for each pass condition, such as `pass  gets there: 0.000266 at 16 s, with 0.00973 to spare`. It ends with 0 if all are met, with 1 if one is not or there is none, and with 2 if it could not run. So a script needs nothing but the exit code.
- **Two more questions.** `--again` runs a log once more and `--compare` holds two against each other. Both end with 0 for the same run, and with 1 if the runs differ or a log was cut off.
- **What it writes over.** An older log, once the new scenario is known to make sense, and no other file that holds something.
- **From a clone,** `just run` builds it and passes on what follows.

### Recording and replay (`Recorder`, `Replay`)

- **How it works.** `Run::record` writes each step's orders, collisions and readings, a fingerprint, and now and then the true poses. A `Recorder` does the same for a simulation that a program steps itself. `Replay` has two uses. Playing a log back gives the reports that the run gave, from the start or after a `seek` to any moment, without simulating. Giving a log's orders to a fresh simulation with the same seed must repeat the log exactly, which is the determinism test behind the 0.2.0 gate. A log is written once a second, and `Run::log_rest` gives what is missing of it meanwhile. With that behind it, the log of a run that still goes on can be read up to its last step.
- **What it enables.** A recorded stream of sensor data can be fed to any algorithm crate offline, since the crates take the same types whatever the source. From 0.7.0, logs recorded on the real quadruped replay through the same path.
- **Limits.** Logs are written in Thunderjaw's own format (decided 22 December 2026, over MCAP). No outside tool opens a log directly, so Thunderjaw writes its own index, version rule and converters. Decided (22 December 2026): a log can be exported to MCAP, behind a feature, for tools such as Foxglove and PlotJuggler; its message types are described below. What a log holds, how it is laid out and which older logs open are described below.

**Decided (22 December 2026):** a scenario file gives a place as `x`, `y`, `z`, `yaw`, `pitch` and `roll`, in metres and radians, and names a kind as `sensor = { lidar2 = { beams = 181 } }`. A word Thunderjaw does not know is an error that gives the line. A saved file holds every setting, so a default that changes later cannot change an old scenario. A script acts at set times only. A goal in a script is carried out by the program that steps the run. The runner in `sim` refuses goals, so demos with planners get a second runner that has `nav`.

**Decided (24 December 2026):** a scenario names a robot of links by its MJCF or URDF file, with what may be left out of that file and the posture to start in. Loading the scenario takes in what stands in the file, so a log runs again without it. The truth in a log holds the joints of every robot that has some.

**Logs, decided (22 December 2026):** a log keeps the version, the target, the number type, the scenario with its seed, and every order, collision and sensor reading, with a fingerprint of each step. True poses are kept every 20 ms, for drawing. Its records are written in postcard, a compact format with a written specification, under a format number. Before 1.0.0 only logs with the same format number open, and from 1.0.0 all of them do. The MCAP export uses Foxglove's message types, from their crate, and JSON for the rest.

**Decided (28 December 2026):** a log also keeps the verdict, and is laid out as below.

```text
TJLOG, format number        9 bytes
header                      length, checksum, then TOML: who wrote it, the names, the scenario
a block with the world      a head, then the record
blocks of about a second    the same, with the records one after the other
a block with the verdict    the same, with the result of each pass condition
index                       a head of length 0, then the time and place of every block
the end                     the place of the index, TJLOG
```

- **The verdict** is each pass condition's name, whether it passed, the value that decided it, its margin and its time. Replay can then show how a run went for any log. Without it, Replay would have to simulate the run again, which it cannot do for a real robot's log.
- **The start never changes.** All that comes before the header and the version named in it stay as they are in every format. A log that is too old or too new is then refused with the version that wrote it.
- **From any moment.** Each block begins with the true poses and ends with a step that has them, so after a `seek` the frames stand as if everything before had been read. Within a block they are there every 20 ms, unless `Keep` says otherwise, and also for the last step of the log. Only one that was cut off just as it was being closed can lack those. `Keep` can also leave out the readings, which are most of a log, and then there is still one number for what was read in each step.
- **A log that was cut off** has no index, and no verdict unless only the index is missing. Its blocks are found one by one, so at most the last second is lost, and whatever opens it is told that it was cut off. It never counts as the same run as another one, for nobody knows how it went on (decided 1 January 2027). A run that was stopped early has an index and no verdict.
- **A log that was damaged** is refused with the part that it is in, down to a single bit. The head of a block is its length, the time as it begins, a checksum of both and the block, and one of the head itself. So a length that was changed is not taken for the place where a log was cut off. Each length is held against the length of the file before any memory is taken for it.
- **Two logs are compared** step by step, and so is a log with the run that its scenario gives once more. The answer is the first step where the two part, and what parted: the orders, the switch of the faults, the motion, the collisions, the readings, the notes, the verdict, or the length. The headers are left out, since they name the platform.
- **What no scenario holds.** A robot of somebody's own cannot be made again from a log, so such a log is refused when it is to run again. A sensor of their own changes nothing else, so its readings are left out, and the answer names it.
- **A lost reading** is not in the log as such (decided 1 January 2027). The gap shows, the faults are in the scenario, and a real robot could never say what it lost.
- **Size.** A minute of the route of the 0.2.0 gate, with wheel odometry 50 times and a lidar of 360 beams 10 times a second, takes 4.0 MB. In the trial code a minute with an IMU and GPS as well took 4.8 MB. It is not compressed. LZ4 would have made that 3.1 MB in a small room, and less where many beams hit nothing. It can join under a new format number when logs get large, as with the 3D lidar in 0.9.0.
- **How long it takes.** On an Intel Xeon at 2.3 GHz, writing that log to a file adds 0.35 µs to a step of 1.3 µs. It opens in 0.13 ms, any moment in it is found in 0.08 ms, and all 16 s of it run again in 21 ms. `just bench sim record` measures it.

**Decided (25 December 2026):** a scenario file can hold a `[program]` section, which names the program that drives it and that program's settings. `sim` keeps the section as it stands and does not look into it, so it still knows nothing of planners. The programs live in the unpublished `demos` crate, whose command-line binary is the second runner named above. A viewer or a program can put a solid into a run while it runs. The log keeps it, so the run can be played again with it.
