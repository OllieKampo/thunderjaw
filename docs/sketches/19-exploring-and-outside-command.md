# Sketch 19: Exploring and outside command

_One of the [API sketches](README.md): indicative code for the planned API, not the crates themselves._

This chunk is the rest of `thunderjaw-nav`, and `thunderjaw-link` (0.11.0). A robot looks for places on its own until its map has no open end (0.10.0). Several robots share that out between them. And another program can command them all.

Robots that explore a place they have never seen. Each figure is the mean of two or three places of its kind, 30 by 20 m or 20 by 14 m, seen through a lidar of 12 m.

| Robots | Office | Warehouse | Hall with crates |
| --- | --- | --- | --- |
| One | 97 s | 193 s | 93 s |
| Two | 68 s | 117 s | 47 s |
| Three | 46 s | 74 s | 38 s |

In all of these runs the robots saw at least 99.7 % of the floor, found out by themselves that they were done, and touched nothing.

![Two plans of the same office. On the left, after 15 seconds, three robots have each seen a part of it, and purple lines show where the map ends. On the right, after 63 seconds, every room has been seen.](pictures/exploring.png)

Three robots share out an office, after 15 s and after 63 s. A colour shows what one robot alone has seen, white is what several have, and purple is where the map ends.

The gate of 0.10.0 also passes in full. With its wheels, an IMU and a lidar, one robot explored an office on the pose and the map of [chunk 18](18-slam.md)'s SLAM. It closed 17 loops on the way and came home 1.3 cm off.

## In use

```rust
let pilot = Pilot::new(navigator);          // settings, which many robots can use
let mut shift = Shift::default();           // what one robot is doing
pilot.take(&mut shift, &Action::Explore)?;  // or a goal, a place, a speed, a stop

// Fifty times a second, for each robot:
let among = Among { board: &mut board, me, now, shared_to_map };
let around = Around::new(&field).changed(&news.changed);
let scene = Scene { pose, known: Some(survey.map()), around, among: Some(among) };
let order = pilot.step(&mut shift, scene, dt)?;
if shift.activity() == Activity::Explored { /* nothing is left that it can get to */ }
```

## The explorer (nav/explore.rs)

```rust
/// Sends a robot to where its map ends, again and again, until there is nowhere left to look.
pub struct Explorer<T: Float = f64> {
    pub cell: T,   // 0.05 m, as the map has them
    pub least: T,  // 0.3 m: a shorter frontier is left for the end
    pub deep: T,   // 0.5 m: so wide an unknown square lies behind a frontier
    pub gap: T,    // 1 m: an opening between two walls is at least this wide
    pub arm: T,    // 1 m: how far it looks past a place that is too tight for it
    pub spread: T, // 5 m of way more are worth it to look where no other robot is going
    pub refresh: Duration, // 1 s
}

pub struct Frontier<T: Float = f64> {
    pub cells: Vec<Point2<T>>,
    pub long: T,
    pub middle: Point2<T>,
    pub from: Point2<T>, // where to look at it from
    pub away: T,         // how far that is to drive
}

pub struct Outing<T: Float = f64> { trip: Option<Trip<2, T>>, target: Option<Frontier<T>>, /* ... */ }

impl<T: Float> Explorer<T> {
    pub fn start(&self) -> Outing<T>;
    pub fn step(&self, outing: &mut Outing<T>, navigator: &Navigator<2, T>, pose: &Transform3<T>,
        known: &dyn Occupancy<2, T>, around: &Around<2, T>, dt: Duration) -> Result<VelocityCommand<T>>;

    /// `known` is the map, and `room` says where a robot fits, for which a distance field is quick.
    pub fn frontiers(&self, known: &dyn Occupancy<2, T>, room: &dyn Occupancy<2, T>, grid: &Grid<2, T>,
        radius: T, from: &Point2<T>, /* ... */) -> Vec<Frontier<T>>;
}
```

The design takes every free cell beside an unknown one and drops small groups of them. That is not enough on a real map. A lidar leaves unknown slits between its beams, walls have cracks where two beams were far apart, and the inside of a wall stays unknown for ever. So a frontier needs an unknown square behind it, and a wall goes on across a gap that is narrower than any door.

The opposite went wrong too. From across a room, a door shows through a few beams only. In 2 of 13 offices the robot took that for nothing and stopped at once, with 7 % seen. Short frontiers are now looked at in the end, if a good deal of unknown space lies behind them.

The robot goes to the nearest frontier. It chooses again every second, and as soon as the one it is going to has been seen from afar.

## What robots tell each other (nav/share.rs, core/data/sharing.rs)

```rust
/// What a robot tells the others, a few times a second. The newest one counts.
pub struct Post<T: Float = f64> {
    pub robot: RobotId,
    pub time: Time,
    pub pose: Transform3<T>,
    pub velocity: Vector3<T>,
    pub radius: T,
    pub way: Vec<Point2<T>>,     // the next 5 m of it
    pub claim: Option<Claim<T>>, // where it is going to look, and how far it still is
    pub tiles: Vec<Tile>,        // the parts of its map that have changed
}

/// A piece of a map: 64 by 64 squares of 10 cm, each of them free, occupied or unknown.
pub struct Tile { pub at: [i32; 2], known: Vec<u64>, occupied: Vec<u64> }

/// Robots in one program share one board. Otherwise each has its own, and the link carries the posts.
pub struct FrontierBoard<T: Float = f64> { pub keep: Duration, /* ... */ } // 10 s without a post: it is off

impl<T: Float> FrontierBoard<T> {
    pub fn put(&mut self, post: Post<T>);
    pub fn news(&mut self, me: RobotId) -> Option<Post<T>>; // to send on
    pub fn tracks(&self, me: RobotId, now: Time) -> Vec<TrackedObject<T>>; // for the dynamic window
    /// Takes the beams out that hit another robot, or the map would keep it as a wall.
    pub fn without_robots(&self, scan: &mut LaserScan<T>, sensor: &Transform3<T>, me: RobotId, now: Time);
}
```

It was decided that robots claim frontiers on one board. We measured how far claims alone get three robots:

| Three robots tell each other | Done within 200 s | Seconds: office, warehouse, hall |
| --- | --- | --- |
| Where they are, and nothing else | 5 of 8 | 115, 200, 124 |
| That, and what they claim | 6 of 8 | 110, 199, 111 |
| That, and what they have seen | 8 of 8 | 46, 74, 38 |

With claims alone each robot still has to see everything itself, because it cannot know that another one has been behind a door. So they also send a coarse map. A tile is 1 KB, and only the ones that changed are sent.

The maps of two robots may begin in different places, because each says where its own begins (`shared_to_map`). How it knows that is not part of this chunk.

## Orders, and two robots at one door (nav/pilot.rs, nav/aside.rs)

```rust
/// Carries out whatever a robot is told. This is where the orders of a person, a script or the
/// link meet the `Navigator` and the `Explorer`.
pub struct Pilot<T: Float = f64> { pub navigator: Arc<Navigator<2, T>>, pub explorer: Explorer<T> }
pub struct Shift<T: Float = f64> { /* idle, steered, on a trip, or on an outing */ }

impl<T: Float> Pilot<T> {
    pub fn take(&self, shift: &mut Shift<T>, order: &Action<T>) -> Result<()>;
    pub fn step(&self, shift: &mut Shift<T>, scene: Scene<T>, dt: Duration) -> Result<VelocityCommand<T>>;
}

/// In core, so that telemetry can carry it.
pub enum Activity<T: Float = f64> {
    Idle, Steered, Driving { left: T, time: Option<Duration> }, Blocked { left: T }, Arrived,
    Exploring { places: u32 }, Explored, Failed(String),
}
```

Robots now see and hit each other in the simulator, and the dynamic window steers them round each other by what stands on the board. Two that meet head-on pass each other in corridors from 1.6 m on, in 13 to 16 s.

A narrow door has no room for that, and both waited for ever. So one of them goes back to the nearest place out of the other's way, and lets it through. We sent random groups through a door of 1 m, 16 times each, half of them from either side:

| Robots | Arrived | Touches | Seconds until all were done, median |
| --- | --- | --- | --- |
| 2 | 32 of 32 | 0 | 13 |
| 4 | 63 of 64 | 0 | 19 |
| 6 | 92 of 96 | 0 | 30 |

With more than two at a door nobody plans who goes first, and the five that did not arrive gave up as stuck.

## Messages (link/message.rs)

```rust
/// Goes up with any change to a message. A test holds the bytes of every one.
pub const SCHEMA: u16 = 1;

pub enum Ask {
    Hello(Hello),     // a name, and what it wants to be told
    Command(Command), // from core: an order for a robot, or for the clock
    Allow(Time),      // the clock may run up to here
    Post(Post),
}

pub enum Tell {
    Welcome(Welcome), // the robots, the sensors and where those sit
    Refused(String),
    Telemetry(Telemetry),
    Reading(u16, Stamped<Reading>),
    Truth(GroundTruth), // its own message, so nobody takes it for a reading
    Bump(Time, RobotId, SolidId),
    Post(Post),
    Reached(Time),
    LeftOut(u32),     // so many readings, because this session reads too slowly
    Over,
}

pub struct Wants { pub readings: Readings, pub truth: Option<Duration>, pub clock: bool }

/// What a robot says of itself (core).
pub struct Telemetry<T: Float = f64> {
    pub robot: RobotId,
    pub time: Time,
    pub pose: Transform3<T>,
    pub velocity: VelocityCommand<T>,
    pub activity: Activity<T>,
}
```

Each end first says `TJLK` and the number of its schema, and the two talk only if that is the same. After that a message is its length in four bytes, and then the message as `postcard` writes it, which the logs use too. Everything travels as f64.

## Both ends (link/session.rs, link/host.rs, link/server.rs)

```rust
/// Bytes in order and without loss: TCP, a serial line, or the two ends of a pipe.
pub struct Wire {
    pub read: Box<dyn Read + Send>,
    pub write: Box<dyn Write + Send>,
    pub close: Box<dyn Fn() + Send + Sync>,
}

/// One program's connection to the one that has the robots.
impl Session {
    pub fn connect(to: impl ToSocketAddrs, name: &str, wants: Wants) -> Result<Self>;
    pub fn send(&mut self, robot: RobotId, action: Action) -> Result<()>;
    pub fn clock(&mut self, command: ClockCommand) -> Result<()>;
    pub fn post(&mut self, post: Post) -> Result<()>;
    pub fn advance(&mut self, time: Duration) -> Result<Vec<Tell>>; // if it holds the clock
    pub fn next(&mut self, wait: Duration) -> Result<Option<Tell>>;
}

/// Takes sessions in and passes messages on. It does not know what the robots are, so the driver
/// of a real one can use it as well.
pub struct Host { /* ... */ }
pub struct Rules { pub truth: bool, pub clock: bool, pub most: usize, pub waiting: usize }

/// A host for a simulation, behind the feature `sim`.
impl Server {
    pub fn listen(at: impl ToSocketAddrs, rules: Rules, run: &Run) -> Result<Self>;
    pub fn drives(&mut self, robot: RobotId); // this program has a pilot for it
    pub fn step<'r>(&mut self, run: &'r mut Run, wait: Wait) -> Result<Option<&'r Report>>;
    pub fn tell(&mut self, telemetry: Telemetry);
}

// The program that has the robots steps the server, and no longer the run:
while !run.done() {
    let Some(report) = server.step(&mut run, wait)? else { continue };
    for (robot, order) in &report.asked { pilot.take(&mut shifts[robot], order)? }
    // ... step the pilots, and tell what they are doing
}
```

The clock runs in one of two ways. Usually it keeps to real time, or a multiple of it. A session can also hold it, and then the simulation waits for that program at every step.

A second program that drives two robots like this for a minute ends with exactly the same fingerprint as the same loop inside one program. That takes 0.2 s, and the log can be run again without the second program. Two sessions can hold the clock together, and which of them is quicker makes no difference.

An order, one step and its answer take 0.09 ms, of which the step is 0.03. Clouds of 28,800 points go through at 2,800 a second. A program that reads too slowly holds nobody up: it misses readings, and is told how many.

A speed counts for half a second unless the session holds the clock, so a robot stops when its program dies. There is no password. A server listens on its own machine only, unless it is told otherwise.

## The MAVLink bridge (link/mavlink.rs)

```rust
/// An ordinary session on one side, and UDP on the other. Behind the feature `mavlink`.
impl Bridge {
    pub fn new(session: Session, station: impl ToSocketAddrs) -> Result<Self>; // usually port 14550
    pub fn step(&mut self, wait: Duration) -> Result<()>;
}
```

Each robot is a vehicle of its own, numbered from 1. Out go heartbeats, `LOCAL_POSITION_NED`, `ATTITUDE`, and failures as text. In come places and speeds (`SET_POSITION_TARGET_LOCAL_NED`), and pause and disarm, which stop the robot. MAVLink has no words for exploring, joints, shared maps or the clock. The bridge is 180 lines and needs nothing from the server, so we would ship it with 0.11.0.

## From Python, using it

```python
from thunderjaw import link
from thunderjaw.nav import Among, FrontierBoard, Pilot, Shift

pilot, shift, board = Pilot(navigator), Shift(), FrontierBoard()
pilot.take(shift, "explore")  # or (12.0, 2.0), a Transform3, a VelocityCommand, "stop"
order = pilot.step(shift, survey.pose, field, 0.02, known=survey.map, changed=changed,
                   among=Among(board, rover.number, now))
shift.activity  # .state is "exploring", and .places says how many it knows of

# A program that drives a robot somewhere else. The loop is the one for a simulation.
with link.Session("steer", readings=["red"], truth=0.1, clock=True) as session:
    red, lidar = session.robot("red"), session.sensor("red/lidar")
    ahead = np.inf
    while session.time < 8.0:
        red.drive(VelocityCommand(forward=min(1.0, 0.5 * (ahead - 0.6))))
        news = session.advance(0.02)  # without clock=True: session.news(wait=0.1)
        for scan in news.readings_of(lidar):
            ahead = scan.value.ranges[np.abs(scan.value.angles) < 0.1].min()
    news.truth.pose("red")

# Goals go to the pilots of the program that has the robots.
red.explore()
blue.go((12.0, 2.0))
session.advance(0.1).telemetry["red"].activity

# That program:
server = link.Server(run)
server.drives(rover)
while not run.done:
    if report := server.step():
        for number, order in report.asked:
            pilot.take(shifts[number], order)
```

## From Python, the bindings

A session has state, as in [chunk 1](01-core-types.md), but it also waits for another program. Meanwhile another Python thread may want to use it. So it lets go of the interpreter while it waits, for a message or for the lock, and it looks for Ctrl-C ten times a second:

```rust
fn advance(&self, py: Python<'_>, seconds: f64) -> PyResult<News> {
    let mut open = self.inner.lock_py_attached(py)?; // lets go of the interpreter while it waits
    let until = open.allow(Duration::from_secs(seconds))?;
    let mut told = vec![];
    loop {
        match py.detach(|| open.next(Duration::from_millis(100)))? {
            Some(Tell::Reached(at)) if at >= until => return Ok(News::of(told)),
            Some(tell) => told.push(tell),
            None => py.check_signals()?,
        }
    }
}
```

`News` has the methods of the simulator's `Report`, and `link.Robot` those of `sim.Robot`.

## Questions the code raised

| \# | Question | In the sketch | The other way |
| --- | --- | --- | --- |
| X1 | What do robots tell each other? | Where they are, their next metres, what they claim and what they have seen, in squares of 10 cm. | Claims, as decided, and poses. Three robots are then hardly quicker than one, and some never end. |
| X2 | What is a frontier? | An edge with an unknown square of 0.5 m behind it, in an opening of 1 m or more. | Any edge of a certain length, as in the design. The slits between beams count then. |
| X3 | Who carries out goals and exploring? | A `Pilot` in `nav`, for orders from a person, a script or the link alike. | Each program joins the Navigator and the Explorer itself. |
| X4 | What if two robots meet at a narrow door? | One goes back and lets the other through. | Both wait until they give up, and the program sorts it out. |
| X5 | When does an exploring robot stop early? | When the program tells it to. | After a set distance or time, as in the design. That is one line in the program. |
| X6 | What does the link run on? | Threads of the standard library. | `tokio`, as in the design. It would pay off for hundreds of sessions, and brings ten more crates along. |
| X7 | What is a transport? | Anything that reads and writes bytes. | A `Transport` trait of our own, as in the design. |
| X8 | What if the two ends are of different releases? | They say so and part. | They agree on the older schema. That has to be kept and tested for every release. |
| X9 | Can a second program make a run come out the same every time? | Yes. It holds the clock, and the simulation waits for it. | Only in real time, and each run comes out a little different. |
| X10 | How long does a speed count? | Half a second, unless the session holds the clock. | Until the next order. A robot then drives on when its program dies. |
| X11 | When is an order refused that a robot cannot carry out? | When it is given, and the sender hears why. | One step later, as in [chunk 2](02-simulator-world-and-robots.md). That ended the run for everyone. |
| X12 | Does the MAVLink bridge ship in 0.11.0? | Yes, with places, speeds, pause and telemetry. | Later, when somebody needs it. |
| X13 | What does the link depend on? | Core. Posts and tiles live there, and `sim` and `mavlink` are features. | A `nav` feature as well, as in the design. |
| X14 | Who may connect? | Anyone on the same machine, and nobody else unless the server is told to listen further. | A password or a key. We would wait for somebody who needs it. |

All fourteen were agreed on 25 December 2026 and are in the design. X1 widens the decision of 19 December on shared frontiers. With X6 goes that an async client, behind an optional tokio feature, can join later if an outside system needs it. Whether an outside system uses the schema or the bridge is its own choice.

## What was checked

It all compiles, and 38 new tests run on it. With the earlier chunks that makes 398 Rust tests and 38 Python scripts, and all pass.

- **Frontiers:** with the rules above switched off, they are exactly what SciPy finds by the usual definition, a free cell beside an unknown one. That is 39,412 cells in six offices, none missed and none too many. The way to them is right to 1.5 %.
- **A robot that breaks down** on the way leaves no hole. The others look at what it had claimed.
- **Two programs, each with a robot and a map of its own,** know of each other by their posts alone. They explore six rooms in 20 s, and one robot alone takes 40 s.
- **The gate of 0.11.0** passes: an outside process commands two robots through a scenario, without a screen.
- **pymavlink** sees two vehicles, sends one round a box to a place, turns the other, stops it, and hears why a third order fails. None of about 1,000 messages was spoilt.
- **A stranger** who sends rubbish, half a message or a false length is shown out, and the others notice nothing.
- **x86-64, ARM and WebAssembly** give the same numbers, bit for bit, for two robots that explore an office and then swap places.

**Not checked.**

- A link over a real network, with delays and losses, and with a real robot at the other end.
- A ground station such as QGroundControl. Only pymavlink has talked to the bridge.
- Robots whose maps do not lie exactly on each other. In all runs with several robots their poses came from the simulator.
- More than six robots, and exploring among people.
- Exploring in three dimensions, or on hills.
- Whether another explorer would be quicker. We compared this one with the definition, and with itself.

**Changed in earlier chunks while writing this.**

- `Robot` ([chunk 2](02-simulator-world-and-robots.md)) has a new method, `check`. With it `send` refuses an order at once if the robot cannot carry it out.
- Robots of one simulation see and hit each other ([chunk 3](03-simulator-sensors.md)). The numbers of runs with several robots have changed with that.
- The Navigator ([chunk 12](12-navigation.md)) aims no further ahead than it can reach in a straight line. It also steers by the dynamic window when it is off its path, and searches anew when it has stood beside its path for half a second. We measured its crossings among people again, and that page has the new numbers.
- In Python, `Report.asked` ([chunk 4](04-simulator-scenarios.md)) gives orders that a `Pilot` can take, and `sim.Robot` has a `number`.

The source is in [`sketches/crates/thunderjaw-link`](../../sketches/crates/thunderjaw-link) and [`sketches/crates/thunderjaw-nav`](../../sketches/crates/thunderjaw-nav), with [`sketches/python/example_exploring.py`](../../sketches/python/example_exploring.py), [`sketches/python/example_link.py`](../../sketches/python/example_link.py), [`sketches/python/check_exploring.py`](../../sketches/python/check_exploring.py) and [`sketches/python/check_link.py`](../../sketches/python/check_link.py).
