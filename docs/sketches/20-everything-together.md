# Sketch 20: Everything together

_One of the [API sketches](README.md): indicative code for the planned API, not the crates themselves._

This is the last chunk. It has the umbrella crate, and three of the headline demos as whole programs: Planner race, Errand and Fleet. It also checks that every part of the planned API has a sketch.

Each demo is played in new places that it was never tuned on, once with sensors that work and once with readings that come late, get lost or are smeared by the motion. A pass means that every condition in its scenario file holds.

| Demo | Passed, sensors as they should be | Passed, with sensor faults | One run |
| --- | --- | --- | --- |
| Planner race | 100 of 100 offices | It has no sensors | 41 s, computed in 1.6 s |
| Errand | 99 of 100 yards | 97 of 100 yards | 78 s, computed in 5 s |
| Fleet | 100 of 100 offices | 100 of 100 offices | 55 s, computed in 14 s |

## In use

```rust
use thunderjaw::sim::Scenario;
use thunderjaw_demos::{Demo, Play, play, start};

// From the file to the verdict in one call:
let verdict = play(Scenario::load("scenarios/errand.toml")?, &Play { faults: true, ..Play::default() })?;
print!("{verdict}");

// Or step by step, as the app does. Whatever a demo shows is a public field of it:
let mut demo = start(Scenario::load("scenarios/fleet.toml")?, &Play::default())?;
while !demo.run().done() && demo.step()? { /* draw it */ }
thunderjaw-demo scenarios/planner_race.toml --seed 12 --log race.tjlog
thunderjaw-demo accept scenarios/errand.toml --at-most 3 --of 100 --faults
```

## The umbrella (thunderjaw/lib.rs)

```rust
#![no_std]
pub use thunderjaw_core::*; // the shared types, at the root

#[cfg(feature = "filters")]
pub use thunderjaw_filters as filters;
// ... and one more for each crate
[features]
default = ["std", "filters", "tracking", "cloud", "mapping", "slam", "planning", "control", "nav"]
sim = ["dep:thunderjaw-sim", "thunderjaw-link?/sim", "thunderjaw-lab?/sim"]
dynamics = ["dep:thunderjaw-dynamics", "thunderjaw-sim?/dynamics"]
# ... gym, link, lab, then mcap, mavlink and serde
full = ["default", "sim", "dynamics", "gym", "link", "lab", "mcap", "mavlink", "serde"]
```

Two crates that work together need nothing more than both features. With `sim` and `link` on, the link has its server. With `sim` and `dynamics` on, the simulator has robots with legs.

The default brings 33 crates along in all, and `full` 169. The three demos use Thunderjaw through this one crate, so they also show that its names fit together.

## A demo (demos/lib.rs)

```rust
/// What a scenario file says under `program`: which of these drives it, and how.
pub enum Program { PlannerRace(PlannerRace), Errand(Errand), Fleet(Fleet) }

/// A demo that is being played. The app calls `step` as often as its clock says.
pub trait Demo: Send {
    fn step(&mut self) -> Result<bool>; // `false` once there is nothing left to do
    fn run(&self) -> &Run;
    fn run_mut(&mut self) -> &mut Run;
}

pub struct Play { pub seed: Option<u64>, pub faults: bool, pub log: Option<PathBuf> }
pub fn start(scenario: Scenario, how: &Play) -> Result<Box<dyn Demo>>;
pub fn play(scenario: Scenario, how: &Play) -> Result<Verdict>;

/// For the lab, which tunes a demo and checks it on fresh seeds.
pub struct Trials { /* the file, and whether the faults count */ }
impl Objective for Trials { /* plays the scenario, and hands over the verdict as scores */ }
```

The design wants the same scenario file to run in the app, without a screen and from Python. So the file has to say which program drives it, and with which settings:

```toml
[[pass]]
name = "seconds until seen"
measure = { note = "seconds until seen" }
at_most = 120.0
because = "three need 50 s in most offices and 100 s at worst, and one robot alone 102 s on average"

[program.fleet]
radius = 0.3
room = 0.05
```

The simulator keeps `[program]` as it stands and does not look into it, so it still knows nothing of planners. The lab can tune any number in it by its place, such as `scenario.program.errand.handover.delivers`.

## Planner race (demos/race.rs)

```rust
pub struct PlannerRace {
    pub planners: Vec<Racer>, // any planners, each with its settings
    pub radius: f64,
    pub room: f64,            // 0.05 m, kept free beyond that
    pub wall: Option<Wall>,   // in the app the viewer draws it
    pub off: Duration,        // when the robot sets off
    pub limits: SpeedLimits,
    pub tracker: PurePursuit,
}

/// One planner in the race, and all there is to draw of it.
pub struct Lane {
    pub racer: Racer,
    route: Box<dyn Route<2> + Send>, // what it remembers from one search to the next
    pub steps: Vec<Step<2>>,         // every node, in the order in which they were opened
    pub outcome: Option<Outcome<2, f64>>,
    pub path: Option<Path>,          // smoothed, with speeds
    pub room: Option<f64>,
    pub seconds: f64,
}

// The heart of it. `changed` is empty at first, and holds the wall once that has fallen:
for lane in &mut self.lanes {
    let outcome = lane.route.replan_watched(request, &changed, &world, &Budget::default(),
        &mut |step| lane.steps.push(step));
    lane.path = outcome.as_ref().ok().map(|plan| limits.along(&Smooth::default().path(plan, limits, &world), 0.0, 0.0));
    lane.outcome = Some(outcome);
}
```

All six search before the robot moves. A second later a wall falls across the first way that was found, and all six look again, each with what it remembers. The robot then drives the way that is quickest to drive. An app plays the steps of all six at the same pace, and so the searches seem to run side by side.

![Six plans of the same office, one for each planner, after a wall has fallen across the way. A* and Theta* have searched most of the office again. D* Lite has searched only a small patch beside the wall.](pictures/planner-race.png)

The second search, after the wall has fallen, in the office of the scenario file. D\* Lite opens 448 nodes for the same way as A\*, which opens 20,872.

The mean of 24 offices:

| Planner | First search | Time | Way | After the wall | Time | Way |
| --- | --- | --- | --- | --- | --- | --- |
| A\* | 16,205 nodes | 16 ms | 41.3 m | 16,853 nodes | 17 ms | 42.4 m |
| Theta\* | 14,683 | 59 ms | 38.9 m | 15,572 | 65 ms | 40.0 m |
| D\* Lite | 17,309 | 18 ms | 41.3 m | 3,693 | 6 ms | 42.4 m |
| RRT | 7,602 | 31 ms | 56.6 m | 7,406 | 30 ms | 57.6 m |
| RRT\* | 10,000 | 184 ms | 39.2 m | 5,765 | 73 ms | 40.4 m |
| PRM | 12,538 | 252 ms | 39.2 m | 2,705 | 14 ms | 40.3 m |

With 5,000 samples, RRT\* or PRM found no way in 8 of 100 offices. With 10,000 both found one in all 100, so that is what the scenario file has.

## Errand (demos/errand.rs)

A trained robot with four legs is told to fetch something 12 m away, in a place it has never seen. It is given nothing but how far ahead and how far to the side that is. It maps as it walks, somebody pushes it on the way, and it comes back.

```rust
pub struct Errand {
    pub policy: Option<PathBuf>, // the network that moves its legs; the public one if left out
    pub radius: f64, pub room: f64, pub cell: f64,
    pub limits: SpeedLimits,
    pub tracker: PurePursuit,
    pub handover: Handover,
    pub legs: LegOdometry,
    pub to_scan: ToScan,         // which of the lidar's points are walls, on ground that rises
    pub wait: Duration,          // at the goal
}

/// Between a navigator, which thinks of wheels, and a gait, which takes a stride to do as it is told.
pub struct Handover {
    pub speed_up: f64, pub turn_up: f64,     // how quickly the order may change
    pub delivers: f64,                       // 0.9: the gait is asked for so much more
    pub speed: [f64; 2], pub turn: [f64; 2], // the least and the most that it is asked for
    pub stuck: Duration,                     // 0.5 s on one spot, and then
    pub step: (f64, Duration),               // it takes a step to where it has the most room
}

// Fifty times a second:
let order = self.gait.step(self.walk.senses())?; // the network: what each of 12 joints does
self.walk.step(order)?;                          // the simulator goes on by one period
for (_, reading) in &self.walk.report().readings {
    let walked = self.legs.hear(reading)?;       // joints, feet and gyro become odometry
    let news = self.slam.hear(&mut self.survey, walked.as_ref().unwrap_or(reading))?;
    self.field.update(&self.survey.map().hopeful(), &news.changed);
}
let here = self.survey.pose();
let wish = self.navigator.step(trip, &here.to_spatial(0.0), &Around::new(&self.field), self.walk.period())?;
self.settings.handover.pass_on(&mut self.told, &wish, &here, room, self.walk.period());
self.walk.walk(self.told.order);
```

![The map that the walking robot drew of a yard with crates and a house with two rooms. Two lines show where it walked and where it thought it was. They lie almost on each other.](pictures/errand.png)

The map that the robot drew on its errand, with the way it walked there and back. It was never more than 11 cm from where it thought it was.

The parts fitted together at once, and it still took several rounds until the robot came back reliably. Each cause was something that no single part shows:

- **A gait does not do everything it is asked.** Told to walk at 0.55 m/s and turn at 0.8 rad/s, it hardly moved in 4 of 8 yards. With slower turns it always did. `Handover` keeps every order inside what the gait can do.
- **It can come to a stand with its legs crossed.** That happens when it goes from walking straight into turning on the spot. After half a second in one place it now takes a step to where its map has the most room.
- **It counted a third too few metres.** The leg odometry of [chunk 14](14-contact-and-actuators.md) lost the moments in which no foot stands firmly, and a trot has many of those. It now goes on between strides, and is 2 to 6 % off.
- **Its gyro turned the map.** An offset of 0.3° a second bends a map by 3° on the way. The robot now learns that offset from the walls it sees.
- **Some yards had no way to spare.** The generator promised a way 60 cm wide, which is just what the robot needs. On its own map such a way can be narrower, and then it is closed. The promise is now 80 cm, and the robot keeps 12 cm from everything and not 8. Until then about 1 run in 25 failed.

In the 100 fresh yards without faults it was at most 0.34 m from where it thought it was, and in half of them never more than 0.13 m. Four of the 200 runs with and without faults failed. In two the robot bumped into something on its way, and in the two others a door of the house was closed on its map, because that map was 10 to 17 cm off.

## Fleet (demos/fleet.rs)

```rust
pub struct Fleet {
    pub radius: f64, pub room: f64, pub cell: f64,
    pub limits: SpeedLimits,
    pub window: DynamicWindow,
    pub explorer: Explorer,
    pub slam: Slam2d,
    pub link: Option<Link>, // lets other programs in
}
pub struct Link { pub address: String, pub programs: usize }

/// One robot, and all that it knows.
pub struct Rover { pub id: RobotId, pub name: String, pub survey: Survey, pub shift: Shift, /* ... */ }

// With every step of the simulator:
for (robot, order) in &asked { self.pilot.take(&mut self.rovers[robot].shift, order)? }
for (sensor, reading) in readings { self.rovers[self.owners[sensor]].hear(&self.board, reading)? }

// Fifty times a second, for each robot:
let order = rover.drive(&self.pilot, &mut self.board, now)?;
self.run.send(rover.id, Action::Velocity(order))?;
server.tell(Telemetry { robot: rover.id, time: now, pose, velocity: order, activity: rover.shift.activity() });
```

Each robot has its own SLAM and its own map. In [chunk 19](19-exploring-and-outside-command.md) the poses still came from the simulator, so this is the first time that several robots explore on nothing but what they sense.

![Three plans of the same office, one for each robot. Each shows the rooms that this robot has seen itself, and the ways of all three. The first and the third took the rooms on the left and above, and the second those on the right.](pictures/fleet.png)

What each of the three robots has on its own map when all rooms have been seen.

In 16 offices one robot needed 102 s on average until 95 % of the floor was seen, two needed 61 s and three 58 s. Three are 1.8 times as fast as one in the middle of these offices, and 1.1 times in the worst. The third robot adds little where the rooms open one after another. In one office it stood at the start for 50 s, because the other two had claimed every opening that anyone knew of.

At first, two of 100 runs left a room out. The office has doors of exactly 1 m. On a map that is a few centimetres off, such a door can be 95 cm wide, and the explorer took that for a gap between two beams. With a smallest opening of 0.8 m, all 200 runs pass.

## Does every part have a sketch?

We went through the crate pages file by file, and through Milestones and the list of algorithms item by item. All 14 crates and the umbrella are there, and so is every algorithm planned up to 1.0.0, with two solvers left out on purpose. The source differed from the file lists in three places, and the lists now say what the source does:

- Mahalanobis gating is in `filters`, because pose fusion needs it as well as the tracker.
- `sim` has no `command.rs`. The simulation takes orders for robots itself, and the `Pacer` takes those for the clock.
- The type stubs for Python are a folder, not one file. They had no sketch until now, and are described below.

Left out on purpose:

- **The Jonker-Volgenant and auction solvers** for tracking. They have no release yet. The `Assignment` trait is ready for them.
- **The app:** its shell, its views, the browser page and the video export. The demos hand over all that a view has to draw.
- **The quadruped's own loop and its ONNX policy.** They are private.
- **The async client** for the link, and all that is planned for after 1.0.0.

The other demos have their parts running together in a script or a test, but they are not whole programs yet:

| Demo | Where to see it | What is still missing |
| --- | --- | --- |
| Shove test | `example_gym.py`: ice, a payload, pushes | The recorded MuJoCo run beside it |
| Crowd | `example_nav.py`, `nav/tests/crowd.rs` | The people come from the detection sensor, not from lidar clusters |
| Explorer | `example_exploring.py` | Its scenario file |
| Crossing targets | `example_tracking.py` | Its scenario file |
| Lighthouse | `example_filters.py`, `example_other_filters.py` | A robot that is picked up and put down elsewhere |
| Balance | `example_control.py` | Its scenario file |
| Drone slalom | `nav/tests/drive.rs`, `nav/tests/localize.rs` | It flies on its true pose, and estimates its pose in another test |
| Pose puppet | `example_contact.py` | A script that lifts a paw |
| Two-way trot | `check_walk.py` | The way from MuJoCo to Thunderjaw, for which a policy is needed |
| Roadblock | `mapping/tests/drive.rs` | A blocked aisle in a warehouse |
| Lost robot, Closing the loop | `example_slam.py` | Their scenario files |

## From Python, using it

```python
from thunderjaw import demos, lab, sim

verdict = demos.play("scenarios/errand.toml", faults=True)  # seed= and log= too
print(verdict)
assert verdict

race = sim.Scenario.load("scenarios/planner_race.toml")
assert lab.Rule(at_most=1, of=8).check(race, first=500).passed  # eight offices it has never seen

# The settings of the program are a dictionary, as in the file.
race.program = {"planner_race": race.program["planner_race"] | {"room": 0.1}}
demos.play(race)
```

The fleet can be driven by a Python program that knows nothing of how it is done:

```text
office = sim.Scenario.load("scenarios/fleet.toml")
office.program = {"fleet": {"link": {"address": "127.0.0.1:7447", "programs": 1}}}
# demos.play(office) now waits for one program. In that program:
with link.Session("away team", clock=True) as session:
    for name in ("red", "green", "blue"):
        session.robot(name).explore()
    news = session.advance(0.2)
    news.telemetry["red"].activity.state  # "exploring"
```

## From Python, the bindings

The type stubs come out of the Rust code. For that, each area says what it holds instead of filling a module by hand:

```rust
#[pymodule(name = "planning")]
pub mod area {
    #[pymodule_export]
    use super::{AStar, CellMap, DStarLite, Inflated, NoPlan, Plan, /* ... */ ThetaStar};
}
```

`maturin generate-stubs` then writes one file for each area:

```python
@final
class AStar:
    def __new__(cls, /, cell: SupportsFloat | SupportsIndex = ..., weight: SupportsFloat | SupportsIndex = ...) -> AStar: ...
    def plan(self, /, world: Any, start: Incomplete, goal: Incomplete, **options) -> Any:
        """
        `bounds`, `tolerance`, `nodes`, `seconds`, `stop` and `steps` go by name.
        """
```

That is 3,600 lines for the whole package, and nobody has to keep them in step by hand. A script writes them anew and lets mypy's `stubtest` compare them with the compiled library. Their weak spot is NumPy: where a function takes an array, the generator does not know the type and writes `Incomplete`, 399 times in all.

## Questions the code raised

| \# | Question | In the sketch | The other way |
| --- | --- | --- | --- |
| U1 | Where do the demos live? | In a crate `demos` that is not published. The app, the command line, the lab and Python all play it. | In the app. Then CI and Python need the app to play a demo. |
| U2 | Where do a demo's settings stand? | In its scenario file, under `[program]`. | In a file beside it, so that a scenario stays free of programs. |
| U3 | How does a viewer's wall get into a running race? | `run.put(solid)`. The log keeps it, so the race can be played again. | Only the script can add things, and nobody can draw one. |
| U4 | How many samples do RRT\* and PRM take in the race? | 10,000. Both then found a way in 100 of 100 offices. | 5,000, twice as quick. One of them found none in 8 of 100. |
| U5 | Where is the piece between Navigator and gait? | In the errand, with settings that the lab can tune. | In `nav`, for every robot with legs. We would move it there when a second gait needs it. |
| U6 | Does the errand use the dynamic window and the error-state filter, as its list of parts says? | No. Nothing moves in the yard, and SLAM levels its scans with the IMU itself. | Both join, only so that the capstone has everything in it. |
| U7 | Who learns how far off the gyro is? | The errand, from the walls that it sees. | `slam`, for every robot. That is the better place in the end, and we would settle it with 0.10.0. |
| U8 | Where does the errand take place? | In a yard, a fourth kind of place for the generator: bumps of 4 cm, crates, and a house at the far end. | In one yard drawn by hand. Then there are no fresh ones to check it in. |
| U9 | Do a demo's limits also count with sensor faults? | Yes. All three keep to at most 3 failures in 100 both ways. | Only without faults, as we first proposed in the design. |
| U10 | How do the maps of a fleet fit together? | Each robot is told where it was put down. | They find it out from what they see. That needs its own design, after 1.0.0. |
| U11 | How much faster must three robots be than one? | At least 1.5 times in the middle of 16 offices, checked by the lab. | In every single run. The factor could then be no more than 1.1. |
| U12 | How narrow a door does an explorer look for? | 0.8 m in the fleet, and 1 m elsewhere, as agreed with X2. | It follows from the width of the robot. We would try that when 0.10.0 starts. |
| U13 | When does a run end that other programs drive? | It starts when all of them are there, and ends when they have gone. | After a set time, whether they are there or not. |
| U14 | Who writes the type stubs? | The Rust code, one file for each area. | A person, in one file. It has 1,000 functions. |

All fourteen were agreed on 25 December 2026 and are in the design. U7 and U12 are looked at again when 0.10.0 starts.

## What was checked

Everything here compiles and runs, and so does everything from the 19 chunks before: 406 tests in Rust and 39 scripts in Python.

- **Planner race:** in all 100 fresh offices the six planners find a way both times, and the robot gets there and touches nothing. A run's log holds the wall that was put in its way, and runs again to the last bit.
- **Errand:** 99 of 100 fresh yards pass without sensor faults and 97 of 100 with them. The four that fail are described above.
- **Fleet:** 100 of 100 fresh offices pass without sensor faults and 100 of 100 with them. There the orders come from the script. In a test and in a Python script another program sends them over a socket instead. With faults, no robot's own pose was ever more than 25 cm off.
- **Platforms:** the three programs give the same bits on x86-64, on aarch64 in an emulator and on wasm32. So do the 35 fingerprints of earlier chunks.
- **The umbrella:** each feature builds by itself and in pairs, and the parts for a microcontroller build for `thumbv7em`.
- **Type stubs:** mypy's own `stubtest` compares them with the built module and finds no difference in 38 modules.
- **Coverage:** every crate, file and algorithm that the design lists was held against the source, one by one.

**Not checked.**

- A real robot, real sensors or a real network, for any of the three.
- The programs in the app or on a web page. They compile for the browser, apart from Fleet's link, and nothing has drawn them there.
- Anything that moves by itself. No people walk through any of the three.
- Ground rougher than bumps of 4 cm, and the Errand with the real quadruped. It walks with the public policy of [chunk 15](15-gym-and-gait-testing.md).
- Fleet with more than three robots, or with starts that nobody knows.

**Changed in earlier chunks while writing this.** The pages of those chunks show it.

- [Chunk 1](01-core-types.md): `RobotId` lives in `data/motion.rs`, because core did not build without `alloc`. Errors in Python are ordinary classes, and every area is a module that Rust declares, so that the stubs can be written from it.
- [Chunk 3](03-simulator-sensors.md): 2D clearance leaves out bumps that are lower than the band a planner looks at.
- [Chunk 4](04-simulator-scenarios.md): a run takes a solid in its way (`put`), a scenario has a `[program]` table, and the generator has a `Yard`.
- [Chunk 8](08-lab.md): a verdict turns into lab scores, and a scenario with a program in it is played by that program.
- [Chunk 10](10-sampling-planning-and-path-shaping.md): when a change cuts the start off from the tree of RRT\*, the start is joined to what is left, and if that fails the tree grows on.
- [Chunk 12](12-navigation.md): a robot that stands within its goal's tolerance for half a second has arrived.
- [Chunk 14](14-contact-and-actuators.md): leg odometry goes on between two strides, when no foot stands. It came out a third too short in a fast trot before, and is 2 to 6 % off now.
- [Chunk 15](15-gym-and-gait-testing.md): `Lockstep` waits until it has heard the joints and the IMU once, and gives the step's report.
- [Chunk 18](18-slam.md): `Slam2d::start_at` begins from a known place.

The source is in [`sketches/crates/thunderjaw`](../../sketches/crates/thunderjaw), [`sketches/demos`](../../sketches/demos), [`sketches/scenarios`](../../sketches/scenarios) and [`sketches/python`](../../sketches/python), with [`sketches/python/example_demos.py`](../../sketches/python/example_demos.py).
