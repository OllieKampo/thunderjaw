# Sketch 4: Simulator: scenarios

_One of the [API sketches](README.md): indicative code for the planned API, not the crates themselves._

A scenario is one file that says everything a run starts from: the world, the robots and their sensors, a script, and what counts as a pass. A run turns it into a verdict and a log, and the log can be drawn, run again and exported. This page covers those three. The app's scenario editor builds the same type.

| Part | Lands in |
| --- | --- |
| Scenario files, scripts, pass conditions, the headless runner | 0.2.0 |
| The log, replay and running it again | 0.2.0 |
| Goals in a script, handed to a navigator | 0.4.0 |
| MCAP export | 0.4.0, or in a 0.4.x after it |
| Scenarios, runs and logs from Python | 0.6.0, step 2 of the Python track |

## A scenario file

This one drives a robot past a wall and stops it at a mark. What is left out has its default. Lengths are in metres, times in seconds and angles in radians, as in the code.

```toml
format = 1
seed = 7
duration = 8.0

[world]
solids = [
    { shape = { box = { size = [4.0, 0.2, 1.0] } }, at = { x = 2.0, y = 1.5, z = 0.5 } },
]

[[robots]]
name = "rover"
model = { diff_drive = {} }

[[robots.sensors]]
name = "lidar"
hz = 10.0
at = { x = 0.1, z = 0.3 }
sensor = { lidar2 = { beams = 181 } }

[[script]]
time = 0.0
robot = "rover"
order = { velocity = { forward = 0.5 } }

[[script]]
time = 6.0
robot = "rover"
order = "stop"

[[pass]]
name = "gets there"
measure = { distance = { robot = "rover", to = [3.0, 0.0, 0.0] } }
at_most = 0.05

[[pass]]
name = "touches nothing"
measure = { collisions = { robot = "rover" } }
at_most = 0.0
```

A word it does not know is an error that shows the line, so a misspelt setting is never passed over.

```text
TOML parse error at line 19, column 23
   |
19 | sensor = { lidar2 = { beems = 181 } }
   |                       ^^^^^
unknown field `beems`, expected one of `beams`, `width`, `beam`, `sweep`
```

## The scenario type (`scenario.rs`)

The file and the code share one type of plain data. The sensor and robot settings from chunks 2 and 3 go into it unchanged, because they hold settings and nothing else.

```rust
/// Everything a run starts from. One read from a file and one put together in code are the
/// same value, so they give the same run.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Scenario<T: Float = f64> {
    pub format: u32, // of the file. Leave it as it comes
    pub seed: u64,
    pub step: Duration,
    pub duration: Duration,
    pub world: WorldSpec<T>,          // a generator, extra solids, or both
    pub landmarks: Vec<Point3<T>>,
    pub robots: Vec<RobotSpec<T>>,    // moved in this order
    pub targets: Vec<TargetSpec<T>>,
    pub movers: Vec<MoverSpec<T>>,
    pub script: Vec<Cue<T>>,
    pub pass: Vec<Check<T>>,
    pub program: toml::Table, // chunk 20: what drives the robots, and how. Nothing in `sim` reads it
}

/// Where something stands, as six numbers that a person can read. These are what is kept, and
/// the transform is worked out from them, so saving and loading never changes a run.
pub struct At<T: Float = f64> { pub x: T, pub y: T, pub z: T, pub yaw: T, pub pitch: T, pub roll: T }

pub struct RobotSpec<T: Float = f64> {
    pub name: String,
    pub model: RobotModel<T>,
    pub start: At<T>,
    pub body: Option<SolidSpec<T>>, // what bumps into things. A small cylinder if left out
    pub sensors: Vec<SensorSpec<T>>,
}

pub struct SensorSpec<T: Float = f64> {
    pub name: String,
    pub hz: f64,
    pub at: At<T>,
    pub sensor: SensorModel<T>,
    pub faults: Faults<T>,
}

// The kinds a file can name. The macro also writes `From` for each, so `mount` takes any of them.
models!(RobotModel { DiffDrive, Ackermann, Omni, Quadrotor });
models!(SensorModel {
    WheelOdometry, Imu, Gps, Lidar2, Lidar3, DepthCamera, Detector, BeaconReceiver, JointEncoders,
    FootSwitches,
});

/// One line of the script: at this time, tell this robot that.
pub struct Cue<T: Float = f64> { pub time: Duration, pub robot: String, pub order: Order<T> }

/// What a script can say. Pushes on a robot join in 0.6.0.
#[non_exhaustive]
pub enum Order<T: Float = f64> {
    Velocity(VelocityCommand<T>),
    Waypoint(Point3<T>),
    Goal(At<T>),
    Explore,
    Stop,
    Push(Shove<T>), // chunk 14
}

impl<T: Float> Scenario<T> {
    pub fn load(path: impl AsRef<Path>) -> Result<Self> { /* read, then from_toml */ }
    pub fn save(&self, path: impl AsRef<Path>) -> Result<()> { /* to_toml, then write */ }

    /// The same from text, which is all a browser has.
    pub fn from_toml(text: &str) -> Result<Self> {
        // The version is asked first, because a later one may hold words this one does not know.
        let Version { format } = toml::from_str(text).map_err(told)?;
        if format > FORMAT {
            return Err(Error::TooNew { found: format, known: FORMAT });
        }
        toml::from_str(text).map_err(told)
    }

    /// Writes every setting out, those left at their default too.
    pub fn to_toml(&self) -> Result<String> { /* ... */ }

    /// Puts it all in place, ready for the first step.
    pub fn build(&self) -> Result<Simulation<T>> {
        let mut s = Simulation::new(self.world.build()?, self.step, self.seed);
        for robot in &self.robots {
            let id = robot.add_to(&mut s)?;
            for sensor in &robot.sensors {
                sensor.mount_on(&mut s, id)?;
            }
        }
        /* landmarks, targets and movers likewise */
        Ok(s)
    }
}

// In code, the same scenario begins like this:
let mut scenario = Scenario { seed: 7, duration: Duration::from_millis(8_000), ..Default::default() };
let rover = scenario.add_robot("rover", DiffDrive::default(), At::default());
rover.mount("lidar", Lidar2 { beams: 181, ..Default::default() }, 10.0, At { x: 0.1, z: 0.3, ..At::default() });
scenario.cue(Duration::ZERO, "rover", Order::Velocity(VelocityCommand { forward: 0.5, ..Default::default() }));
```

A robot or a sensor of your own cannot be in a file. It is added to the simulation after `build`, and the rest of the scenario stays as it is. `simulation.find_robot("rover")` and `find_sensor::<LaserScan>("rover/lidar")` give the ids of what the file named, and the second checks the type.

## Pass conditions (`check.rs`)

A check is a measure, a limit and a rule for which moment counts. The verdict names the one value that decided each check, and when. It also gives the margin, which the lab can later use as a score.

```rust
pub struct Check<T: Float = f64> {
    pub name: String,
    pub measure: Measure<T>,
    pub at_most: Option<T>,
    pub at_least: Option<T>,
    pub when: When, // AtEnd unless set
    /// Where the limit comes from: a requirement, or a baseline and its margin.
    pub because: Option<String>,
}

#[non_exhaustive]
pub enum Measure<T: Float = f64> {
    /// Metres from a robot to a place, in a straight line.
    Distance { robot: String, to: Point3<T> },
    /// How often a robot has run into something so far.
    Collisions { robot: String },
    /// How a robot walks: chunk 15.
    SpeedError { robot: String }, Fallen { robot: String }, AtLimit { robot: String },
    /// A number the program gives with `Run::note`, such as how far off an estimate is.
    Note(String),
}

pub enum When {
    AtEnd,
    Always, // from start to end, so the worst moment decides
    Once,   // at some moment, so the best one decides
}

pub struct CheckResult<T: Float = f64> {
    pub name: String,
    pub passed: bool,
    pub value: Option<T>,  // `None` if it was never measured, which is a failure
    pub margin: Option<T>, // to the limit, negative past it
    pub time: Time,
}

pub struct Verdict<T: Float = f64> { pub results: Vec<CheckResult<T>> }

impl<T: Float> Verdict<T> {
    pub fn passed(&self) -> bool { self.results.iter().all(|result| result.passed) }
}

// The heart of it, called for each check after each step:
let margin = check.margin(value); // how far inside the limits, the smaller of the two
let better = match (check.when, decides) {
    (_, None) | (When::AtEnd, _) => true,
    (When::Always, Some((_, worst, _))) => margin < worst,
    (When::Once, Some((_, best, _))) => margin > best,
};
if better {
    decides = Some((value, margin, now));
}
```

Every robot is looked up by name before the first step, so a misspelt one is refused at once.

## One run (`run.rs`)

A `Run` joins the simulation, the script, the checks and the log. The app, the headless runner and Python all step this one type, so all three do the same things in the same order and write the same log.

```rust
pub struct Run<T: Float = f64> {
    simulation: Simulation<T>,
    scenario: Scenario<T>,
    script: VecDeque<(Time, RobotId, Order<T>)>, // what is still to come, soonest first
    judge: Judge<T>,                              // the checks and what decides them so far
}

impl<T: Float> Run<T> {
    pub fn new(scenario: Scenario<T>) -> Result<Self> { /* build, then look up every name */ }

    /// Keeps a log. It holds the scenario too, so the log alone is enough to run it all again.
    pub fn record(&mut self, to: impl Write + Send + 'static, keep: Keep) -> Result<()> { /* ... */ }

    pub fn done(&self) -> bool { /* the scenario's duration is over */ }

    /// Gives out the cues that are due, moves one step, and looks at every check.
    pub fn step(&mut self) -> Result<&Report<T>> {
        let now = self.simulation.clock().now();
        while let Some((_, robot, action)) = self.script.pop_front_if(|(time, ..)| *time <= now) {
            match self.simulation.send(robot, action.clone()) {
                // The program's own navigator, or the robot's own loop, finds it in the report.
                Err(Error::NeedsNavigator | Error::NeedsLoop) => self.simulation.ask(robot, action),
                other => other?,
            }
        }
        self.simulation.step()?;
        self.judge.look(&self.simulation);
        Ok(self.simulation.report())
    }

    /// An order from outside the script: from a controller, or a person at the keys.
    pub fn send(&mut self, robot: RobotId, action: Action<T>) -> Result<()> { /* ... */ }
    /// The same for a solid that was not there before, such as a wall that a viewer draws. Chunk 20.
    pub fn put(&mut self, solid: Solid<T>) -> Result<()> { /* ... */ }
    /// A number of the program's own, for the log and for a check that asks for it by name.
    pub fn note(&mut self, name: &str, value: T) -> Result<()> { /* ... */ }

    /// The rest of the run, with nobody but the script at the controls.
    pub fn finish(&mut self) -> Result<Verdict<T>> {
        while !self.done() {
            if !self.step()?.asked.is_empty() {
                return Err(Error::NeedsNavigator); // or `NeedsLoop`, for a speed to walk at
            }
        }
        self.verdict()
    }
}

// simulation.rs. The report of a step now also says what went in.
pub struct Report<T: Float = f64> {
    pub time: Time, // at the end
    /// What the robots were told, as they began the step.
    pub orders: Vec<(RobotId, Action<T>)>,
    /// Orders from a script that only a planner or a robot's own loop can carry out. Hand these to
    /// a `Navigator`. A `Lockstep` hands them to the loop (chunk 15).
    pub asked: Vec<(RobotId, Action<T>)>,
    pub shoves: Vec<(RobotId, Shove<T>)>, // chunk 14
    pub put: Vec<Solid<T>>, // chunk 20: what was put into the world, such as a wall in the way
    pub faults_on: bool,
    pub collisions: Vec<Collision<T>>,
    pub readings: Vec<(u16, Stamped<Reading<T>>)>,
}
```

`sim` knows no planner, because `nav` depends on `sim` and not the other way round. A goal in a script therefore goes to the program that steps the run. A program with a navigator picks it up from `asked`, and a run without one stops with an error that says so.

### The headless runner (`bin/run.rs`)

```text
thunderjaw-run route.toml [--log route.tjlog] [--seed 12] [--no-faults]
thunderjaw-run --again route.tjlog

pass  gets there: 0.0000 at 8.000 s
pass  touches nothing: 0.0000 at 8.000 s
```

It ends with 0 for a pass, 1 for a failure and 2 when it could not run, so CI needs nothing else.

## The log (`record.rs`)

Thunderjaw's own format, as decided on 22 December. A log starts with a header that a person can read, and goes on with blocks of about a second. Each block has a checksum, and the index at the end finds any of them without reading the rest.

```text
TJLOG, format number        9 bytes
header                      length, then TOML: who wrote it, the names, the scenario
a block with the world      length, checksum, first time, then the record
blocks of about a second    the same, with the records one after the other
index                       length 0, then the time and place of every block
```

If a program crashes, the log has no index. Its blocks are then found one by one, and at most the last second is lost.

```rust
/// How much a log keeps. Orders, collisions and fingerprints are always there, so even the
/// smallest log can be run again and checked.
pub struct Keep {
    pub truth_every: Duration, // for drawing, 20 ms unless set
    pub readings: bool,
}

/// Everything that moves, as it truly is.
pub struct Truth<T: Float = f64> {
    pub robots: Vec<BodyState<T>>,
    pub joints: Vec<(RobotId, JointState<T>)>, // of the robots that have some (chunk 13)
    pub movers: Vec<(SolidId, Transform3<T>)>,
    pub targets: Vec<(Point3<T>, Vector3<T>)>,
}

/// One step, as the log has it.
pub struct Entry<T: Float = f64> {
    /// The same report the live run gave, so an algorithm can be fed from either.
    pub report: Report<T>,
    pub state: u64, // a fingerprint of the truth
    pub heard: u64, // and one of the readings
    pub truth: Option<Truth<T>>, // missing on most steps, and always from a real robot
    pub notes: Vec<(String, T)>,
}

/// What the blocks hold, written with postcard. New kinds go at the end.
enum Record<T: Float> {
    /// The world itself and not how it was made, so a later generator cannot change an old log.
    Start { solids: Vec<Solid<f64>>, terrain: Option<Terrain>, friction: Option<f64>, patches: Vec<Patch>, band: (f64, f64), frames: FrameTree<T> },
    Step(Entry<T>),
    Note(String, T),
    Put(Vec<Solid<T>>),    // chunk 20: just before the step that follows
    Stands(Vec<Solid<T>>), // all of it by now, at the start of a block, for `seek`
}

pub struct Header<T: Float = f64> {
    pub thunderjaw: String, // the version that wrote it
    pub built_for: String,  // `x86_64-linux`
    pub number: String,     // `f64` or `f32`
    pub robots: Vec<String>,
    pub sensors: Vec<String>,
    pub scenario: Option<Scenario<T>>, // missing from a real robot
}

/// One number for everything a value would take up in a log. `Simulation::fingerprint` is this
/// digest of the truth.
fn digest(value: &impl Serialize) -> u64 { /* FNV-1a over the bytes, without storing them */ }

// Step 8 of Simulation::step, which chunk 2 left open:
if let Some(mut recorder) = self.recorder.take() {
    let entry = Entry::new(mem::take(&mut self.report), self.truth());
    self.report = recorder.step(entry)?; // writes it, and gives the report back
    self.recorder = Some(recorder);
}
```

The recorder sits in `Simulation`, so a simulation put together by hand can be recorded too. Such a log has no scenario. It can be drawn and read, and not run again.

### Reading a log back

```rust
pub struct Replay<R, T: Float = f64> { /* the source, the header, the index, one block */ }

impl<R: Read + Seek, T: Float> Replay<R, T> {
    pub fn open(from: R) -> Result<Self> { /* the index, or the blocks one by one */ }
    pub fn header(&self) -> &Header<T> { &self.header }

    /// The world and every frame as they stood at the last truth that was read, for drawing.
    pub fn world(&self) -> &World { &self.world }
    pub fn frames(&self) -> &FrameTree<T> { &self.frames }

    pub fn step(&mut self) -> Result<Option<Entry<T>>> { /* the next one, or `None` at the end */ }
    /// Makes the first step at or after `time` the next one. It reads one block and no more.
    pub fn seek(&mut self, time: Time) -> Result<()> { /* ... */ }

    /// Runs the scenario again with the orders that were given, and finds the first step that
    /// comes out differently. `None` means that this build repeats the run exactly.
    pub fn rerun(&mut self) -> Result<Option<Difference>> {
        let mut again = self.header.scenario.as_ref().ok_or(Error::NoScenario)?.build()?;
        self.seek(Time::ZERO)?;
        if !same_world(again.world(), &self.start) {
            return Ok(Some(Difference { time: Time::ZERO, what: What::World }));
        }
        // A sensor written for one program is not in the scenario, and changes nothing else.
        let same_sensors = again.sensor_names().eq(self.header.sensors.iter());
        while let Some(then) = self.step()? {
            again.switch_faults(then.report.faults_on);
            for (robot, action) in &then.report.orders {
                again.send(*robot, action.clone())?;
            }
            let time = again.step()?.time;
            if again.fingerprint() != then.state {
                return Ok(Some(Difference { time, what: What::Truth }));
            }
            if same_sensors && digest(&again.report().readings) != then.heard {
                return Ok(Some(Difference { time, what: What::Readings }));
            }
        }
        Ok(None)
    }

    /// The same question about another log, from the app or from another machine.
    pub fn compare<S: Read + Seek>(&mut self, other: &mut Replay<S, T>) -> Result<Option<Difference>> { /* ... */ }
}

/// The first step where two runs part, and what parted.
pub struct Difference { pub time: Time, pub what: What }
pub enum What { World, Orders, Truth, Readings, Length }
```

The orders in the log are enough to run it again, whoever gave them: the script, a controller or a person at the keys. The readings are not needed for that, because the same seed gives the same ones.

## MCAP export (`mcap.rs`, feature `mcap`)

It reads a log and writes an MCAP file. What a viewer knows how to draw goes out in Foxglove's own message types, from their Rust crate. Everything else is JSON.

```rust
pub fn export<R, W, T>(log: &mut Replay<R, T>, to: W) -> Result<W>
where R: Read + Seek, W: Write + Seek + Send + 'static, T: Float
{
    let context = foxglove::Context::new();
    let file = context.mcap_writer().create(to)?;
    while let Some(entry) = log.step()? {
        if entry.truth.is_some() {
            out.put("/tf", time, &FrameTransforms { /* every robot and sensor */ });
            out.put("/world", time, &SceneUpdate { /* what moved. All of it goes out at the start */ });
        }
        for (from, reading) in &entry.report.readings {
            // At the time it was taken, which is what a viewer lines things up by.
            out.reading(&names[usize::from(*from)], reading.time, &reading.value);
        }
        /* /orders, /collisions and /notes as JSON */
    }
    file.close()
}
```

| In the log | In the file |
| --- | --- |
| 2D scan | `foxglove.LaserScan` |
| Wheel odometry | `foxglove.Odometry` |
| 3D cloud, depth image | `foxglove.PointCloud`, `foxglove.RawImage` |
| Joints | `foxglove.JointStates` |
| IMU, GPS, detections, beacons, feet | JSON |

Robots show as their frames, without a body. A capsule is drawn as a cylinder, because the format has no capsule.

## From Python: using it

This example runs as it stands.

```python
from thunderjaw import sim
from thunderjaw.core import VelocityCommand

# Drive past a wall for six seconds, then stop. Pass if it ends at the mark and touches nothing.
scenario = sim.Scenario(seed=7, duration=8.0)
scenario.add_box(size=(4.0, 0.2, 1.0), at=sim.At(x=2.0, y=1.5, z=0.5))
rover = scenario.add_robot("rover", sim.DiffDrive())
rover.mount("wheels", sim.WheelOdometry(), hz=50)
rover.mount("lidar", sim.Lidar2(beams=181), hz=10, at=sim.At(x=0.1, z=0.3))
scenario.cue(0.0, "rover", VelocityCommand(forward=0.5))
scenario.cue(6.0, "rover", "stop")
scenario.expect("gets there", sim.distance("rover", (3.0, 0.0, 0.0)), at_most=0.05)
scenario.expect("touches nothing", sim.collisions("rover"), at_most=0)
scenario.expect("wheels stay close", sim.note("wheel error"), at_most=0.3, when="always")
scenario.save("route.toml")  # the app and the headless runner open the same file

# The program's own part: here, how far off the wheels are.
run = sim.Run(sim.Scenario.load("route.toml"))
run.record("route.tjlog")
rover, wheels = run.robot("rover"), run.sensor("rover/wheels")
while not run.done:
    for reading in run.advance(seconds=0.02).readings_of(wheels):
        error = reading.value.pose.translation - rover.pose.translation
        run.note("wheel error", (error @ error) ** 0.5)
verdict = run.verdict()
print(verdict)

# Afterwards, from the log alone.
log = sim.Replay("route.tjlog")
assert log.rerun() is None        # this build repeats it exactly
times, positions = log.track("rover")  # N times, N × 3 positions, ready to plot
log.seek(5.0)
entry = next(log)                 # the first step at or after 5 s
log.export_mcap("route.mcap")     # for Foxglove

# Another seed gives other noise and the same drive.
scenario.seed = 8
other = sim.Run(scenario)
other.record("other.tjlog")
other.advance(seconds=8.0)
other.verdict()
parted = log.compare(sim.Replay("other.tjlog"))  # parted.what is "readings"
```

It prints:

```text
pass  gets there: 0.0000 at 8.000 s
pass  touches nothing: 0.0000 at 8.000 s
pass  wheels stay close: 0.0462 at 5.060 s
```

## From Python: how it is bound

All of it follows [chunk 1](01-core-types.md)'s third pattern, something with state behind a lock. Two things are new.

**A scenario is changed through its methods and read as TOML.** Handing out a live view of every list and setting inside it would take one more class for each. `tomllib.loads(scenario.to_toml())` gives a plain dict instead, from the standard library. Pickling uses the same text, so a scenario can be sent to worker processes.

**A run and a plain simulation share one class for robots.** `run.robot("rover")` gives the same `Robot` as [chunk 2](02-simulator-world-and-robots.md), and mounting a sensor written in Python works on it as before.

```rust
/// A simulation by itself, or the one inside a run, which its script and checks go with.
pub enum Held { Alone(Box<sim::Simulation>), Run(Box<sim::Run>) }

impl Held {
    fn advance(&mut self, time: tj::Duration) -> sim::Result<sim::Report> {
        match self {
            Self::Alone(simulation) => simulation.run(time),
            Self::Run(run) => run.advance(time), // so the script is never skipped
        }
    }
}
impl Deref for Held { type Target = sim::Simulation; /* either one */ }

#[pyclass(frozen)]
pub struct Simulation(Mutex<Held>);

#[pyclass(frozen)]
pub struct Run { simulation: Py<Simulation> }
```

## Questions the code raised

All ten were proposals. They were agreed on 22 December 2026 and are in the design.

| \# | Question | In the sketch | The other way |
| --- | --- | --- | --- |
| R1 | How is a place written in a file? | As `x`, `y`, `z`, `yaw`, `pitch` and `roll`, in metres and radians, with zeros left out | With angles in degrees, which are easier to type but differ from the code. Or as a quaternion, which nobody can read |
| R2 | What if a file holds a word Thunderjaw does not know? | An error with the line, so a typo is found at once | Pass over it. An older app could then open newer files, and a typo would do nothing without a word |
| R3 | How does a file name the kind of a sensor? | `sensor = { lidar2 = { beams = 181 } }` | `kind = "lidar2"` beside its settings, which reads better. In a test, the error for a typo then pointed at the whole sensor and not at the line |
| R4 | What does a saved file hold? | Every setting, so a default that changes in a later release cannot change an old scenario. A file written by hand can still leave things out | Only what differs from the defaults, which is much shorter |
| R5 | When can a script act? | At set times only | Also on events, such as "when it is within a metre". That is a small language to design, and a few lines of Rust or Python already do it |
| R6 | Who carries out a goal in a script? | The program that steps the run. The runner in `sim` refuses it, so demos with planners need a second runner that has `nav`, which [chunk 12](12-navigation.md) would sketch | Put the one runner in a crate of its own that knows every algorithm. The scenario would then also say which planner to use, and how it is set |
| R7 | How much does a log keep? | Every order, collision, fingerprint and reading, and true poses every 20 ms. That is 5 MB a minute for a robot with wheels, IMU and lidar | Poses on every step, at 9 MB. Or neither poses nor readings, at 1 MB, which can still be run again but has nothing to draw |
| R8 | How are the records written? | In postcard, a compact format with a written specification. It holds no field names, so a changed type needs a new format number | In CBOR, which holds the names and can take a new field without that. The same log came out 1.7 times as large and took 2.7 times as long to write |
| R9 | Which older logs can be opened? | Before 1.0.0, only those of the same format number, with an error that names the version that wrote the log. From 1.0.0, all of them | All of them from 0.2.0. Every change to a reading or a report would then need its old form kept, while those types still change often |
| R10 | Which message types does the MCAP export use? | Foxglove's, from their crate, and JSON for the rest | ROS 2's, which ROS tools can play back. Thunderjaw would have to write their definitions itself |

## What was checked

The crate compiles, and its 46 tests pass, 16 of them new. Most of the new ones use one scenario that holds everything a file can hold: four robots, nine sensors with every fault, walkers, targets, a script and checks. The Python example runs.

**Built in code or loaded from a file.** Both gave the same log, byte for byte, in both number types.

**The same log from Rust and Python.** The headless runner, a run finished in one call from Python and one stepped by hand from Python wrote identical files. This is the 0.2.0 gate that compares the runner with the app, tried without the app.

**The same log on three platforms.** The recorded steps are identical on x86-64, aarch64 and `wasm32`, in both number types. The header names the platform, so the whole files differ. The aarch64 build ran in an emulator, not on real hardware.

**Running it again.** A recorded run repeats exactly, with orders from outside the script and with faults switched off and on halfway. Changing one number in the scenario inside a log was found each time, as a different world, a different motion or different readings.

**Cut and damaged logs.** A log cut off anywhere after the world still opens, up to its last whole block. One flipped bit is reported with the number of its block.

**Size and speed.** Recording adds about a fifth to the time of a run: a minute with wheels, IMU and lidar takes 0.11 s instead of 0.09 s. Jumping to any moment of that log takes 0.3 ms, and running it again 0.15 s.

**MCAP.** The file reads back with the format's own library, with the right count and times on every topic and the same scan values. It was not opened in Foxglove or PlotJuggler, so whether PlotJuggler reads these types is still open.

**Not checked.** A log from a real robot, and the older-log rule in R9, because only one format exists so far.

**Changed in earlier chunks while writing this.** In `core`: times and durations are written as seconds in text and as whole nanoseconds in a log, and `FrameTree` can list its frames. In `sim`: robots follow the rule from [chunk 3](03-simulator-sensors.md) that settings and running state are separate types, so `Drive` has a `State`, the car's steering angle moved into it, and `Quadrotor` is now the settings of the robot `Flying`. A `Report` also holds the orders and whether faults were on. The fingerprint is a digest of the bytes a log would hold. The pages for chunks 1 and 2 show these.

**Added on 25 December.** A scenario file can name the program that drives its robots, with its settings, under `[program]`. A solid can be put into the world while a run is on, and the log keeps it. The world generator has a new place, `Yard`: bumpy ground, crates, and a house with two rooms at the far end.
