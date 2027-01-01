# Showcase demos

This page turns the eleven demo seeds on the algorithms page into a plan for the demos Thunderjaw is shown by, and uses them to find what the plan still needs. It reflects every decision up to 25 December 2026. A statement marked Decided is a decision; everything else on this page is a proposal.

## How to read

- **A headline demo** is one Thunderjaw is known by. It goes on the README and in the release notes, it runs in CI as a scenario that checks itself, and it is recorded again at each release.
- **A supporting demo** shows one algorithm well and ships as an example in its app.
- Each headline demo below says what it proves, what a viewer sees, the parts it uses, its earliest release, the numbers shown on screen, what makes it pass, and what to tune before it is shown.

## Rules every demo follows

- **It is a scenario file with a script.** Timed commands and pass conditions (decided, gap G7) mean the same file runs headless in CI and in the app, with the same seed and the same result. Decided (25 December 2026): the file also names the program that drives it, with that program's settings, in a section called program.
- **It runs from Python in one call**, from the release in which its parts reach Python. The headline demos are whole programs in one unpublished crate, demos, which the app, the command line, CI, the lab and Python all play (decided 25 December 2026).
- **The numbers on screen come from ground truth against the estimate**, never from the estimate alone.
- **It is recorded from Replay.** The same seed gives the same frames, so a recording that changes between releases shows a behaviour change.
- **Its tuning goes through the benchmarking tool** (decided 18 December 2026), so the parameters a demo uses are the result of a recorded experiment and not of hand fiddling. Its pass thresholds are found the same way: measured with lab sweeps when the demo is built, then written into its scenario script (decided 20 December 2026). The "stated" values in each demo's pass conditions below are filled in then. Decided (22 December 2026): a threshold comes from a requirement, or from a baseline sweep plus a stated margin, never from the sweep's own extremes. Each demo is also checked two ways: on fixed seeds at every change, against stored values, and on fresh seeds nightly or before a release, against a stated rule such as at most 3 failures in 100.

## Headline demos

Six headline demos, one for each stage of the plan, ending in a capstone.

**Decided (19 December 2026):** these six are the headline set, with Errand as the capstone. What each one shows, its pass conditions and its tuning work below are still proposals.

| \# | Demo | What it proves | Release |
| --- | --- | --- | --- |
| H1 | Planner race | Thunderjaw's algorithms are correct, fast and easy to compare | 0.4.0 |
| H2 | Shove test | The physics is good enough that a gait trained elsewhere survives in it | 0.7.0 |
| H3 | Crowd | Perception, tracking and avoidance work together on moving things | 0.9.0 |
| H4 | Explorer | A robot maps somewhere new with no one driving | 0.10.0 |
| H5 | Errand (capstone) | Most of Thunderjaw in one loop, on a walking robot | 0.10.0 |
| H6 | Fleet | Outside programs drive several robots through one interface | 0.11.0 |

**Decided (20 December 2026):** each headline demo runs in a view of the app. H1 runs in the Planning workspace (the Planner race view, then Follow) and on the browser page. H2 runs in the Simulator's Walking view, and H3 and H5 run as scenarios in its World view. H4 runs in the Mapping workspace's SLAM view, and H6 in the Simulator's Connections view.

**Decided (22 December 2026):** every headline demo is reported twice, with the simulator's optional sensor faults off and on (readings that arrive late, drift, slip or drop out). The fault models join release by release from 0.2.0, so a demo is reported with the faults that exist when it is built. Decided (25 December 2026): a demo's pass thresholds count in both runs, so the rule on fresh seeds, such as at most 3 failures in 100, has to hold with faults off and with faults on.

### H1 Planner race (0.4.0)

The launch demo for the first public release.

- **What a viewer sees.** Six planners (A\*, Theta\*, D\* Lite, RRT, RRT\*, PRM) search one drawn world at once, each search animated, with nodes opened, time and path length counting up. The viewer drops a new wall mid-race. D\* Lite repairs its path beside the wall, RRT\* and PRM go on with what they have built, and the others search again. The wall goes into the running simulation and into its log, so the race can be played again with it (decided 25 December 2026). The winner's path is then driven by a robot with pure pursuit on a speed profile, slowing for bends.
- **Parts.** All six planners, obstacle inflation (G5), the speed profile (G6), pure pursuit, the Navigator.
- **On screen.** Nodes opened, planning time, path length against the grid optimum from A\*, clearance from walls.
- **Passes when.** Every planner finds a path, A\* matches the known optimum, and the robot reaches the goal without touching a wall.
- **Tune first.** RRT and RRT\* step sizes and PRM sample counts across a suite of worlds, so the race is fair rather than staged. RRT\* and PRM take 10,000 samples each (decided 25 December 2026): in trial code both then found a way in 100 of 100 offices, and with 5,000 one of them found none in 8.

### H2 Shove test (0.7.0)

The credibility demo for the physics.

- **What a viewer sees.** The quadruped trots under a policy trained in MuJoCo. The viewer pushes it, turns the floor to ice and adds a payload, and watches it recover or fall. A split screen plays a recorded MuJoCo run of the same scripted pushes beside it, so a change the viewer makes live shows on the Thunderjaw side only (decided 21 December 2026).
- **Parts.** Dynamics with joint damping and rotor inertia (G10), contact, joint limits, actuators, scripted pushes (G7), the policy. The policy and the quadruped's loop are private, so the public demo ships as a video (decided 21 December 2026). Decided (22 December 2026): from 0.8.0 a policy trained only in the public gym on the public model is published, and the public demos run on it.
- **On screen.** Push size, recovery time, base height and tilt, and the same numbers from MuJoCo beside them.
- **Passes when.** Pushes below a stated size are always recovered, and recovery time stays within a stated margin of MuJoCo's.
- **Tune first.** A push-size against recovery curve, swept in the benchmarking tool, so the demo shows the limit honestly rather than one lucky push.

### H3 Crowd (0.9.0)

- **What a viewer sees.** A wheeled robot crosses a hall of moving people. Each person gets a box and an ID from lidar, the robot weaves around them, and identities hold when people cross.
- **Parts.** Moving obstacles (G3) as person-shaped people with swinging legs (D3), 3D lidar, ground removal by RANSAC, clustering, the tracker with Hungarian assignment, the dynamic window planner (G4) fed the tracks with their velocities (decided 21 December 2026), the Navigator.
- **On screen.** Tracks with IDs, identity swaps, closest approach, collisions (G12) and time to goal.
- **Passes when.** No collisions with the robot at fault, closest approach above a stated distance, and swaps below a stated count. Decided (22 December 2026): a collision counts only when the robot is at fault, and Crowd is reported with the walkers' reactivity at 0, scripted, and at 1, giving way, at a stated density of people.
- **Tune first.** Gating thresholds, and the room that the dynamic window likes to keep and its price, scored on clearance and time to goal over many seeds.

### H4 Explorer (0.10.0)

The 0.10.0 gate, made watchable.

- **What a viewer sees.** A robot is dropped into an office building it has never seen. Frontiers glow at the edge of the known map, the robot drives to them one after another, the map bends with drift and snaps straight at a loop closure, and it stops when the building is done.
- **Parts.** 2D SLAM with the correlative matcher and loop closure, the frontier Explorer (G2), the Navigator, inflation, the dynamic window planner.
- **On screen.** Coverage against time, map error against ground truth, pose error, loop closures, distance driven.
- **Passes when.** It covers a stated share of the reachable area within a time limit, map error stays below a stated bound, and it never collides.
- **Tune first.** Minimum frontier size, scan-matcher search window and loop-closure thresholds.

### H5 Errand, the capstone (0.10.0)

- **What a viewer sees.** The walking quadruped is told to fetch something from a room across uneven ground it has never mapped. It maps as it walks, plans, and trots there under its learned gait, recovering from a scripted push on the way.
- **Parts.** Most of Thunderjaw, without tracking and `link`: dynamics, contact, terrain, the trained velocity policy (in public, the one trained only in the public gym, so anyone can run Errand; decided 22 December 2026), a 3D lidar flattened to a 2D scan and levelled with the IMU attitude (G9), 2D SLAM and the Navigator. Decided (25 December 2026): Errand does without the dynamic window planner, because nothing moves in the yard, and without the error-state EKF (G8), because SLAM levels its scans with the IMU itself.
- **Uneven ground.** Decided (21 December 2026): the quadruped carries a 3D lidar, and the points in a band above the ground under it become the 2D scan that SLAM matches, so the yard can have slopes that a level 2D lidar would take for walls. How rising ground is told from a wall, the band's heights and the steepest slope are measured with lab when Errand is built. Decided (25 December 2026): the yard is a fourth kind of place for the world generator, with bumps of 4 cm, crates and a house with two rooms at the far end, so Errand is checked in fresh yards. Its narrowest way is 80 cm wide. Errand learns its gyroscope's offset from the walls it sees; whether SLAM should do that for every robot is settled with 0.10.0.
- **On screen.** Route, map, pose error, falls, time to goal, and the velocity the Navigator asks for against the velocity the gait delivers.
- **Passes when.** It reaches the goal within a time limit with no falls and pose error below a stated bound.
- **Tune first.** The handover between the Navigator and the gait: how fast the Navigator may ask the gait to turn or change speed. The handover is a part of the demo, with settings that the lab can tune, and moves to nav when a second gait needs it (decided 25 December 2026).
- **Design point.** The Navigator's trackers produce a velocity command, and the gym's quadruped task trains a policy that follows one. That match is what makes Errand possible, and It was decided on 19 December 2026 that both sides share one command type in `core` from 0.1.0 (D6).

### H6 Fleet (0.11.0)

- **What a viewer sees.** A Python script connects through `link` and sends three robots to explore a site together. Their maps fill in side by side, and the script reads back their status live.
- **Parts.** `link` sessions and clock control, an Explorer and Navigator on each robot, shared frontiers (D4), goal and explore commands, and the Python client for link (both decided 21 December 2026).
- **On screen.** Coverage per robot and combined, and time to finish against a single robot. Decided (1 January 2027): also the share of squares that the joined map has wrong against the true world, and the share on which the robots' maps disagree.
- **Passes when.** Three robots are at least 1.5 times as fast as one in the middle of 16 offices, which the lab checks (decided 25 December 2026), with no collisions between them, and every robot finishes within a stated time limit (the time limit decided 22 December 2026).
- **Design point.** Explorers working alone would chase the same frontier. It was decided on 19 December 2026 that they claim frontiers on a shared board passed through link from 0.11.0 (D4), so the robots split the site. On 25 December 2026 that was widened: they also share a coarse map, because with claims alone three robots were hardly faster than one.
- **Keeping clear of each other.** Decided (22 December 2026): each robot shows up in the others' lidar and collision checks, shares its pose as a track, and its dynamic window planner steers round the others, reusing the 0.9.0 parts. Decided (25 December 2026): the poses travel on the shared board, one robot goes back when two meet at a door too narrow for both, and the tests include robots meeting head-on in a corridor and at a door.
- **Start, end and doors.** Decided (25 December 2026): each robot is told where it was put down, and robots that work this out from what they see need a design of their own after 1.0.0. A run that outside programs drive starts when all of them are there and ends when they have gone. The Explorer looks for openings of 0.8 m here and of 1 m elsewhere, because a door of 1 m can look a little narrower on a robot's map.

## Supporting demos

| Demo | What a viewer sees | Release | App |
| --- | --- | --- | --- |
| Crossing targets | Two rows of walkers pass through each other. Nearest neighbour swaps their identities while global nearest neighbour holds most of them ([measured](tracking.md#when-the-solver-matters)) | 0.3.0 | Estimation |
| Lighthouse (new) | Beacons (G11) that all look alike localise a robot; a particle filter and an EKF run side by side, and only the particle filter, which the demo spreads out again when nothing fits, survives a kidnapping ([measured](sim.md#beacon-sensor)) | 0.3.0 | Estimation |
| Balance | LQR holds a cart-pole from noisy sensors through a shove; PID on the same plant keeps the pole up, but its cart runs away | 0.4.0 | Planning |
| [Sky watch](#sky-watch-050) (decided 1 January 2027) | A ground station with a radar that looks all round and one small camera follows six drones. The camera turns to one after another, and the place of each shrinks from a wide shape to a dot | 0.5.0, or later in 0.5.x | Estimation |
| Drone slalom (new) | The quadrotor plans with 3D Theta\* on a 3D grid of the true course (the voxel map arrives in 0.9.0) and flies it on its error-state EKF pose | 0.5.0 | Planning |
| Pose puppet (new) | Inverse kinematics (G14) poses the quadruped: crouch, stand, lift a paw, all from a scenario script | 0.6.0 | Simulator |
| Two-way trot (new) | A policy trained in Thunderjaw trots in MuJoCo and one trained in MuJoCo trots in Thunderjaw, side by side, the MuJoCo side as a recorded run; public as a video, since the MuJoCo-trained policy is private; the policy trained in the public gym is published from 0.8.0 (decided 22 December 2026) | 0.8.0 | Simulator |
| Roadblock | A robot crossing an unseen warehouse finds a blocked aisle and its path repairs mid-drive | 0.9.0 | Planning |
| Lost robot | Thousands of pose guesses fill a known building, then collapse onto the truth | 0.10.0 | Mapping |
| Closing the loop | A long loop bends with drift, then snaps straight when the robot recognises where it started | 0.10.0 | Mapping |

Closing the loop is part of H4, and Lost robot runs in the same Mapping SLAM view on the same office floor, so both cost little once H4 exists.

### Sky watch (0.5.0)

**Decided (1 January 2027):** a supporting demo in which a station on the ground tracks several drones with a radar and a small camera that turns and zooms. It may follow in 0.5.x, so it never holds the release up. The details below are proposals.

- **What it shows.** Two sensors that are each half blind know a place together. The radar sees every drone once a second and knows well how far away it is, but is vague about its height and its direction. The camera knows a direction very well and no distance.
- **What a viewer sees.** Each drone starts as a wide shape in the air. The camera swings to the one it is least sure of, zooms in, and the shape shrinks to a dot. It grows again while the camera looks at the next.
- **Parts.** The [radar, the camera and the turning head](sim.md#radar-and-tracking-camera), quadrotors on routes of their own, and the [tracker](tracking.md#readings-of-more-than-one-kind) with a constant-velocity model in space. Where the camera looks next is a part of the demo, as the handover is in Errand.
- **On screen.** The sweep, the camera's cone and its picture with a box round each drone, a number on each drone, and how far each track is from the true place.
- **Passes when.** Every drone is followed, and a drone that the camera has just looked at is within a stated distance of its track. The distance is measured with the lab when the demo is built.
- **What it is not.** It only watches. The drones fly apart from each other, because the camera makes mix-ups in tight groups more likely.

| Station | How far off the six drones were | Their height | Runs of 100 in which a drone's number changed |
| --- | --- | --- | --- |
| Radar alone, direction and distance | 7.3 m | 6.1 m | 3 |
| Radar that also measures speed | 7.1 m | 6.0 m | 0 |
| The same with a fixed camera, 60° wide | 7.1 m | 6.0 m | 2 |
| The same with a camera that turns and zooms | 5.8 m | 4.7 m | 2 |

Measured in a copy of the trial code on 1 January 2027: 100 runs of two minutes, seeds 0 to 99. One look took a drone from 6.6 m off to 1.0 m in the median, and its height from 4.4 m off to 0.25 m. There were about 27 looks a minute, turning included. With one camera for six drones the average gains only a fifth, so the demo shows each drone's own figure and not only the average. A fixed camera with a wide view adds nothing, because a drone 35 cm wide fills 8 of its 1,920 pixels only up to 80 m away.

- **Drones in the trial.** Points that fly from place to place, 150 to 700 m from the station and 20 to 120 m high, at 6 to 15 m/s, and change their speed by 3 m/s² at the most. On the way they can come nearer.
- **Sensors in the trial.** As on the [simulator's page](sim.md#radar-and-tracking-camera). A look ends after three pictures with the head pointed at the drone.
- **Tracker in the trial.** The one of the [sketch](sketches/07-tracking.md), with an extended Kalman filter, the Hungarian solver and constant velocity that strays by 2 m/s in a second. It expects a new drone to fly at up to about 10 m/s, and gives a track up after 4 s and not 1 s. With 1 s a single missed turn of the radar is too much, and a number changed in 18 of 30 runs.
- **Scoring.** Once a second from the sixth second on, against the true places. A track counts as a drone's within 40 m.

## What the demos ask of the plan

Working through the demos turned up things the plan does not yet name. All six were decided on 19 December 2026.

| \# | Need | Which demos | Proposal |
| --- | --- | --- | --- |
| D1 | Video export from Replay | All headline demos | Decided (19 December 2026), 0.4.0: the shared app front end plays a Replay at a fixed frame rate to video, and CI regenerates every headline video headlessly, once per release (decided 21 December 2026) |
| D2 | A set of showcase worlds | H1, H3, H4, H5, H6 | Decided (19 December 2026): a seeded world generator in `sim` from 0.4.0 (aisles, rooms and halls, later terrain). The warehouse, office floor, crowd hall and uneven yard are fixed seeds of it, and tuning runs over many seeds. Decided (25 December 2026): the uneven yard is a kind of place of its own beside aisles, rooms and halls |
| D3 | People that look like people | H3 | Decided (19 December 2026), 0.9.0: movers that stand for people are person-shaped for the lidar too, a body and two swinging legs that the beams hit, so clusters look like real people; the app draws them as walking figures |
| D4 | Shared frontiers between robots | H6 | Decided (19 December 2026), 0.11.0: Explorers on several robots claim frontiers on a shared board passed through `link`, so they split the site. Decided (25 December 2026): they also share a coarse map |
| D5 | A browser version of H1 | H1 | Decided (19 December 2026), 0.4.0: the race built for the browser on the `wasm32` builds and hosted as a page, so the first release launches with a link anyone can open |
| D6 | A fixed velocity command type | H5 | Decided (19 December 2026): one `VelocityCommand` in `core` from 0.1.0 (forward, sideways and turn rate), used by the trackers, the dynamic window planner and the gym's velocity task. Decided (22 December 2026): it also carries an upward speed, zero for ground robots, so the same trackers can fly the quadrotor in Drone slalom |
