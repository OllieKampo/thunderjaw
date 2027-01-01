# Sketch 12: Navigation

_One of the [API sketches](README.md): indicative code for the planned API, not the crates themselves._

This is the new crate `thunderjaw-nav`: a navigator that takes a robot to a goal, and a pose fusion that says where the robot is. The crate `thunderjaw-planning` gains the dynamic window, which steers round people.

On nothing but its wheels, gyro, GPS and a detector, a rover crossed four halls with six people in each and touched nobody. A quadrotor flew over a wall on its IMU and GPS alone.

| Part | Lands in |
| --- | --- |
| `Navigator`, `Goal`, `Trip`, `Search` | `thunderjaw-nav`, 0.4.0, launch |
| `PoseFusion`, `Whereabouts`, `Estimate` | `thunderjaw-nav`, 0.4.0. It may follow in 0.4.x, see N16 |
| `DynamicWindow` | `thunderjaw-planning`, 0.9.0 |
| The Python side | 0.6.0, and 0.9.0 for the dynamic window |

## In use

```rust
let hall = Bounds::new([0.0, 0.0], [20.0, 10.0]);
let mut navigator = Navigator::new(DStarLite { cell: 0.1 }, PurePursuit::default(), 0.3, hall);
navigator.window = Some(DynamicWindow::default()); // steers round people
let mut trip = navigator.start(Goal::at([19.0, 2.0]).facing(1.57))?;

let fusion = PoseFusion::default(); // wheels, a gyro and GPS
let mut whereabouts = fusion.start(&first_fix, 0.0, 0.05)?; // facing along x, give or take 0.05 rad

let dt = Duration::from_millis(20);
while !trip.state().is_over() {
    for reading in readings() {
        fusion.hear(&mut whereabouts, &reading)?;
    }
    let Some(here) = fusion.at(&whereabouts, now()) else { continue };
    let tracks = people(); // from chunk 7's tracker
    let order = navigator.step(&mut trip, &here.pose, &Around::new(&world).tracks(&tracks), dt)?;
    send(order);
}
```

This is the crate's doc example, so it is compiled with every test run. The navigator takes any planner from chunks 9 and 10 and either tracker from [chunk 11](11-control-and-two-plants.md). The pose can come from anywhere, so SLAM can hand one in later.

## The navigator (goal.rs, trip.rs, navigator.rs, search.rs)

A navigator holds settings only. Everything that changes on the way is in a `Trip`, so one navigator can take a whole fleet.

```rust
/// Where a robot is to go.
pub struct Goal<const D: usize = 2, T: Float = f64> {
    pub place: Point<T, D>,
    pub within: T, // m, how near is near enough
    /// Which way to face in the end. `None` for any way.
    pub heading: Option<T>, // rad
    pub turned: T, // rad, how nearly is nearly enough
}

/// What the robot knows about the places around it, for one step.
pub struct Around<'a, const D: usize = 2, T: Float = f64> {
    /// The bare world or map. The navigator adds the robot's own size.
    pub world: &'a dyn Occupancy<D, T>,
    /// Boxes that hold every place where the world is not what it was at the last step.
    pub changed: &'a [Bounds<D, T>],
    /// What a sensor hits right now that the map may not know, in the world's frame.
    pub points: &'a [Point<T, D>],
    /// What moves. Leave it out of `world`, or the navigator takes it to stand there as well.
    pub tracks: &'a [TrackedObject<T>],
}

pub enum State {
    /// No way has been looked for yet, or the first search still runs.
    Searching,
    Driving,
    /// Something stands in the way, and no other way is known. It drives up to it and waits.
    Blocked,
    /// At the goal, turning to the heading that was asked for.
    Turning,
    Arrived,
    Failed(Failure), // NoWay(Why), with what the planner said, or Stuck
}

pub struct Navigator<const D: usize = 2, T: Float = f64> {
    pub planner: Box<dyn Planner<D, T> + Send + Sync>,
    pub tracker: Box<dyn Tracker<T>>,
    pub window: Option<DynamicWindow<T>>, // without it the robot stops, and looks for another way
    pub smooth: Option<Smooth<T>>,
    pub limits: SpeedLimits<T>,
    pub bounds: Bounds<D, T>, // no way leaves this box
    pub radius: T,            // m, of the robot
    /// Kept free all around it beyond that, since no robot is exactly on its path.
    pub room: T, // m
    pub pivots: bool, // whether it can turn on the spot. A car cannot
    pub off: T, // m, how far off its path it may be before it looks for a new one
    /// How long it stays in one place, blocked or stuck, before it gives up.
    pub patience: Duration,
    /// How often it looks for a better way while the world changes, and for any way while blocked.
    pub refresh: Duration,
    /// How long a search may take when it runs beside the driving.
    pub lead: Duration,
    pub nodes: u64, // how many one search may open
}

impl<const D: usize, T: Float> Navigator<D, T> {
    pub fn start(&self, goal: Goal<D, T>) -> Result<Trip<D, T>>;

    /// One step that does everything: looks around, searches if it has to, and drives.
    pub fn step(&self, trip: &mut Trip<D, T>, pose: &Transform3<T>, around: &Around<D, T>, dt: Duration)
        -> Result<VelocityCommand<T>>;

    /// The same without searching, so it is always quick. Ask `search` after every step.
    pub fn drive(&self, /* as above */) -> Result<VelocityCommand<T>>;
    /// The search that the trip needs now. Run it anywhere, and give what it finds to `take`.
    pub fn search(&self, trip: &mut Trip<D, T>) -> Option<Search<D, T>>;
    pub fn take(&self, trip: &mut Trip<D, T>, found: Found<D, T>);
}
```

A first search took 20 to 45 ms here, and a step without one 0.1 to 0.2 ms. That is why there are two ways to call it. `step` is enough in a simulation. On a robot, `drive` keeps steering while a `Search` runs on another thread. The robot stays on its present way for `lead`, and the new way begins where it will be by then.

The heart of a step is what it does when the way is no longer free:

```rust
if let Some((far, told)) = self.first_block(way, around.world, changed) {
    let free = rest(way, far);
    trip.way = self.onto(trip, free); // it can still stop in front of it
    (trip.state, trip.at_once, trip.forget) = (State::Blocked, true, trip.forget || !told);
} else if way.off() > self.off {
    trip.at_once = true;
}
```

The whole way is looked at where the map says that it changed. The next few metres are looked at in every step, so the robot also stops for what nobody told it about.

In 544 trips through offices, warehouses and halls, with four planners, with poses that were 5 cm wrong, and with searches that took 0.2 s beside the driving, every robot arrived and none touched anything. Then we dropped a crate in the robot's way every 8 seconds. In 136 such trips nothing was touched either, and every robot arrived.

## Where the robot is (localize.rs)

Pose fusion has two forms in one type. On a level floor it follows the wheels, with a gyro if there is one. For anything that flies it follows an IMU, and wheels help if there are any. GPS corrects both.

```rust
/// Works out where a robot is from its wheels, its IMU and GPS. Without a map it is as good as
/// the GPS in the long run and as good as the wheels or the IMU in the short run.
pub struct PoseFusion<T: Float = f64> {
    pub motion: Motion<T>,
    pub antenna: Vector3<T>, // of the GPS, from the middle of the body, in its axes
    pub imu: Transform3<T>,  // from the body to the IMU
    /// How the GPS wanders, for one whose error lasts longer than a reading. Its covariance does
    /// not tell, so a filter that is not told soon grows far too sure.
    pub drift: Option<Drift<T>>, // { size, memory }
    /// The share of honest fixes to take in. The rest are too far off to be believed.
    pub gate: T,
    /// Unless nothing else has come for this long. Then the filter must be the one that is wrong.
    pub give_in: Duration,
    /// How late a reading may come. It is put in its place, and what came after is done again.
    pub late: Duration,
}

pub enum Motion<T: Float = f64> {
    Wheels { wheels: DeadReckoning<T>, gyro: Option<ImuNoise<T>> },
    Imu(Inertial<T>), // from chunk 6
}

pub enum Heard { Used, Refused, TooLate, Again, NoUse }

impl<T: Float> PoseFusion<T> {
    /// From a first fix of the antenna, before the robot moves. The heading must come from
    /// somewhere, because neither wheels nor an IMU nor GPS can tell it from a robot that stands
    /// still.
    pub fn start(&self, first: &Stamped<PositionFix<T>>, heading: T, deviation: T) -> Result<Whereabouts<T>>;

    /// Takes a reading in. They may come late, and in any order: the outcome is the same to the
    /// last bit.
    pub fn hear<M: Measurement<T> + Clone>(&self, robot: &mut Whereabouts<T>, reading: &Stamped<M>) -> Result<Heard>;

    /// Where the robot is at a moment, or was.
    pub fn at(&self, robot: &Whereabouts<T>, time: Time) -> Option<Estimate<T>>; // pose, twist and covariance
}
```

A late reading is worked in like this:

```rust
let place = robot.heard.partition_point(|(_, held, _)| (held.time, held.order) < key);
// Everything that was measured after it is worked out again, and only kept if all goes well.
let mut held = if place == 0 { robot.before } else { robot.heard[place - 1].1 };
let later = robot.heard.range(place..).map(|(kind, held, _)| (held.time, *kind));
let again = std::iter::once((reading.time, kind)).chain(later).map(|(time, kind)| {
    let heard = self.step(&mut held, time, Some(&kind))?;
    Ok((kind, held, heard))
});
```

This is how far off the place usually was, over 12 drives of two minutes each, with 1 m GPS five times a second:

|  | Wheels | Wheels and gyro | IMU and wheels |
| --- | --- | --- | --- |
| Nothing special | 18 cm | 12 cm | 13 cm |
| The wheels slip | 84 cm | 36 cm | 14 cm |
| No GPS for 30 s | 39 cm | 17 cm | 19 cm |
| Everything late, and a fifth of it lost | 19 cm | 13 cm | 16 cm |
| The same, with late readings left out | 116 cm | 72 cm | 148 cm |
| The GPS jumps by 5 m every 20 s | 146 cm | 124 cm | 141 cm |
| The GPS wanders by 2 m, and it is not told | 213 cm | 186 cm | 191 cm |
| The GPS wanders by 2 m, and it is told | 71 cm | 56 cm | 65 cm |

A quadrotor flew over a wall and down again on its IMU and a GPS good to 2 cm, whose fixes came 0.1 s late and sometimes not at all. It was never more than 6 cm off.

The pose is never exact, and the navigator has to leave room for that. On a pose from GPS good to 30 cm, only 9 of 20 robots got through a hall full of crates when they kept 5 cm of room. With 20 cm it was 17. So `room` should be about three times what the pose is usually off by.

## Round people (local/dwa.rs in thunderjaw-planning)

The dynamic window tries about 340 ways to go on, looks 2.5 s ahead along each, and takes the quickest one that is safe.

```rust
pub struct DynamicWindow<T: Float = f64> {
    pub ahead: Duration, // how far it looks
    pub tick: Duration,  // and in which steps
    pub back: T,     // m/s, how fast it may back away. Zero if it cannot see behind it
    pub sideways: T, // m/s, zero for wheels that do not slide
    pub up: T,       // m/s, zero on the ground
    pub circle: T,   // m, the smallest circle it can drive. Zero if it turns on the spot
    pub turn_up: T,  // rad/s², how quickly it starts and stops turning
    pub size: T,     // m, what a tracked thing is taken to measure, from its middle
    /// Nearer than this to anything it would rather not be, and `price` says how much rather.
    pub room: T, // m
    pub price: T,
    pub directions: usize, // to try, all the way round
    pub speeds: usize,     // to try in each
}

/// Everything there is to run into.
pub struct Sight<'a, const D: usize = 2, T: Float = f64> {
    pub world: &'a dyn Occupancy<D, T>,
    pub points: &'a [Point<T, D>],
    pub tracks: &'a [TrackedObject<T>],
}

impl<T: Float> DynamicWindow<T> {
    /// The velocity for the next `dt` of a robot that wants to get to `aim`.
    pub fn choose<const D: usize>(&self, robot: &Moving<T>, aim: &Point<T, D>, limits: &SpeedLimits<T>,
        sight: &Sight<D, T>, dt: Duration) -> Choice<T>; // the order, the room, and when it would touch something
}
```

It differs from Fox, Burgard and Thrun (1997) in two ways. They hold one velocity for as long as they look ahead. With that, a robot and a person who gives way stood in front of each other for ever, because no single curve leads round somebody who is that close. Here every try turns to a direction first and goes straight after.

The second is what counts as safe:

```rust
// The quickest from which it can still come to a stop in time, also when what moves stops in
// its way. With somebody coming straight at it there is none, and then stepping aside has
// to do that is safe if they go on. If that does not exist either it stops.
let safe = [true, false].into_iter().find_map(|wary| {
    scene.wary = wary;
    leads.iter().position(|(_, way, _)| {
        let stop = scene.lead(now, |tick, body| if tick < hold { scene.speeds(way, body, self.tick) } else { still });
        !stop.touches(scene.ticks()) || stop.end.speeds == still
    })
});
// Too late to stop, but maybe not to swerve.
let safe = safe.or_else(clear);
```

We sent a robot across a 20 m hall 32 times for each number below. These people never give way, whoever is in front of them. The number in brackets is how often the robot was driving toward the person that it touched.

| People who never give way | 5 people | 10 people | 20 people |
| --- | --- | --- | --- |
| No window, with a map that shows people exactly | 24 (13) | 62 (21) | 194 (62) |
| Window, with raw points only | 22 (14) | 49 (34) | 142 (70) |
| Window, with tracks | 12 (4) | 36 (17) | 108 (14) |

So the window with tracks takes away 40 to 50% of the touches, and the robot also gets across faster. No robot of this kind can avoid them all: some people simply walk into it.

Among people who do give way the window makes no such difference. In 96 crossings it touched two people, and without it the robot touched nobody. With the window 88 robots arrived, and without it all 96. In the crossing we looked at closely, the robot gave up because people stood all round it, each waiting for it to go first.

One choice takes 0.6 ms, or 0.8 ms with ten people in sight and 1.4 ms with 360 points.

## From Python, using it

```text
navigator = Navigator(
    DStarLite(cell=0.1), PurePursuit(), radius=0.3, bounds=[(0, 0), (20, 10)],
    window=DynamicWindow(),  # steers round people
    room=0.25,  # about three times what the pose is off by
    lead=0.3,  # how long a search may take while the robot drives on
)
fusion = PoseFusion(antenna=(0.0, 0.0, 0.5))

first = simulation.run(0.2).readings_of(gps)[0]
whereabouts = fusion.start(first, heading=0.0, deviation=0.05)
trip = navigator.start(Goal((19, 2), heading=np.pi / 2))
running, due = None, 0.0  # the search beside the driving, and when its answer is wanted

with ThreadPoolExecutor(1) as beside:
    while not trip.is_over:
        report = simulation.run(DT)
        for sensor in (wheels, imu, gps):
            for reading in report.readings_of(sensor):
                fusion.hear(whereabouts, reading)
        for seen in report.readings_of(eyes):  # a detector that sees people
            pose = fusion.at(whereabouts, seen.time).pose
            tracks, _ = tracker.step(tracks, seen.time, [found.to_parent(pose) for found in seen.value])

        # The hall is the map. It knows the walls, and the tracker knows the people.
        here = fusion.at(whereabouts)
        robot.drive(navigator.drive(trip, here.pose, hall, DT, tracks=tracks.objects))
        if running and simulation.time >= due:
            navigator.take(trip, running.result())
            running = None
        if search := navigator.search(trip):
            running, due = beside.submit(search.run, hall), simulation.time + 0.3

print(trip.state, trip.why, trip.searches)
```

The example also flies a quadrotor over a wall that turns up while it is in the air. It prints:

```text
hall 0: arrived after 29.6 s and 3 searches, 0 touches, pose usually 13 cm off
hall 1: arrived after 30.5 s and 3 searches, 0 touches, pose usually 9 cm off
hall 2: arrived after 30.3 s and 3 searches, 0 touches, pose usually 10 cm off
hall 3: arrived after 46.0 s and 3 searches, 0 touches, pose usually 8 cm off
drone: arrived after 21.6 s and 2 searches, up to 3.6 m high
drift told: False, thinks it is 2.00 m along, give or take 0.04 m
drift told: True, thinks it is 0.66 m along, give or take 0.82 m
a pose of another library: Trip(driving, 20.0 m left)
```

The two lines about drift are a robot that stands still while its GPS is 2 m off for two minutes. If the filter is not told that GPS wanders, it ends up sure of the wrong place.

## From Python, the bindings

Three things are new, and they reach further than this chunk.

**A transform of another library.** The sketch lets Python take one wherever it takes its own. Every function goes through one type for that. It asks for a 4×4 matrix and not for a class, so neither library has to know the other. A matrix that does more than turn and shift is refused. The design dropped this on 27 December 2026: a function takes Thunderjaw's own transforms, and one from elsewhere is built from its matrix first.

```rust
/// A transform of ours, or one of any library that can tell its 4×4 matrix.
pub struct Placed(pub Transform3<f64>);

impl<'a, 'py> FromPyObject<'a, 'py> for Placed {
    type Error = PyErr;
    fn extract(given: Borrowed<'a, 'py, PyAny>) -> PyResult<Self> {
        if let Ok(ours) = given.cast::<crate::core::Transform3>() { return Ok(Self(ours.get().0)) }
        // …
        let matrix = given.getattr("matrix").map_err(|_| wrong())?;
        let matrix = if matrix.is_callable() { matrix.call0()? } else { matrix };
        transform(&matrix.extract().map_err(|_| wrong())?).map(Self)
    }
}
```

**A module for each area.** All classes used to share one module inside the extension. This chunk's `Goal` and `Search` then quietly took the place of the lab's, and two of [chunk 8](08-lab.md)'s scripts stopped working. Now each area has a module of its own in there, and the names that you import are the same as before.

**Searches off the main thread.** `search.run` lets other Python threads go on. During a search of 0.15 s the main thread was never held up for more than 1 ms.

## Questions the code raised

All sixteen were agreed on 23 December 2026 and are in the design. Two of them touch the decision of 21 December on tracked obstacles: N12 adds to it, and N15 changes what followed from it.

| \# | Question | In the sketch | The other way |
| --- | --- | --- | --- |
| N1 | Where is what changes on the way? | In a `Trip`, beside the navigator's settings. One navigator can then take many robots. | Inside the navigator, which hands out a Status, as in the design. Every robot then needs its own planner, tracker and settings. |
| N2 | Which states are there? | Searching, Driving, Blocked, Turning, Arrived and Failed, with the reason. A robot that waits at a closed door says so. | Idle, Planning, Following, Replanning, Arrived and Failed, as in the design. But a robot can drive while it replans, and an idle one has no trip. |
| N3 | When does it give up? | After 10 s in one place. | After a number of failed replans, as in the design. How long that is depends on how often it searches. |
| N4 | When does it look for another way? | When its way is blocked, or when it is 30 cm off it. If the map only changes elsewhere it looks once a second at most, and takes the new way if that is a tenth quicker. | At every change of the map, as in the design. A mapping robot changes its map all the time. |
| N5 | Where does a search run? | Wherever the caller likes. `step` does it on the spot, and `drive` leaves it to another thread. | Always inside the step, so the robot gets no order for 20 to 45 ms. Or on a thread that the navigator starts, which a browser does not allow. |
| N6 | Is there one pose fusion or two? | One type, with `Motion::Wheels` or `Motion::Imu`. Everything around the filter is shared. | Two types, one flat and one in space, with the same handling of late readings in both. |
| N7 | Who says that GPS wanders? | The user, with `drift`. It is off unless it is set. | Always on. That is safe with any GPS, but with one that does not wander the place is 50 cm off instead of 12. |
| N8 | What happens to a late reading? | It is put in its place, and what came after is worked out again. The design does not say. | It is dropped, and the place is then five to nine times as far off. |
| N9 | What about a fix that is far off? | It is refused, unless no fix has been taken for 20 s. | Every fix is taken, and a jump of 5 m pulls the robot along. |
| N10 | How does the IMU form begin? | It wants to see the robot stand still for half a second, and says so if it moves. | It starts at once. It then took the first push for gravity, and was kilometres off after two minutes. |
| N11 | What does the dynamic window try? | A turn and then straight on, judged in seconds. | One velocity held over the whole look ahead, judged by three weights, as in the design. The robot then waited in front of people for ever. |
| N12 | Do people keep their speed? | It was decided on 21 December that the window takes them at constant velocity, and it does. In addition the robot must be able to stop if they stop anywhere on that way. | Constant velocity alone. The robot then ran into somebody in front of it who stopped. |
| N13 | When does the window steer? | When somebody or something will be near the path within 2.5 s. Otherwise the tracker does. | At all times, as in the design. That took 46 to 50 s instead of 26 s to cross the hall, and was no safer. |
| N14 | How do tracks and raw points go together? | Points within 0.6 m of a track belong to it. All others stand still. Every track is taken to be 0.4 m in radius, because `TrackedObject` has no size. This is on 0.9.0's list of things to settle. | A size in every `TrackedObject`, which a detector would have to give. |
| N15 | Does the navigator need `thunderjaw-tracking`? | No. A track is a type of the core crate, and only the tests use the tracker. | Yes, as the decision of 21 December says. Everybody who uses the navigator then builds the tracker too. |
| N16 | When does pose fusion land? | In 0.4.0, and it may follow in 0.4.x. The navigator is a launch item and can run on the simulator's true pose. | As a launch item too, or first in 0.10.0 beside SLAM. |

## What was checked

Everything here compiles and runs, and every earlier test and example still passes: 200 tests in Rust and 21 scripts in Python.

- **Navigator:** 544 trips in 34 places, and 136 with crates dropped in the way, as above. Doors that close and open again, goals that cannot be reached, a car, a quadrotor, and a robot that starts too near to a wall.
- **Pose fusion against SciPy:** we solved 20 drives a second way, with least squares over all their readings at once. The filter was never further from that than a tenth of its own uncertainty, and it was as sure of itself to within 3%.
- **Pose fusion on faulty sensors:** 15 set-ups with faults and wrong starts, 12 drives each. Readings in any order, or heard twice, give the same bits.
- **Dynamic window:** more than 1,000 crossings among people, also with [chunk 7](07-tracking.md)'s tracker on noisy detections. In NumPy we worked out again what 300 single orders lead to, and the window's promises held.
- **Transforms from elsewhere:** 1,000 matrices from SciPy come back to within 3 × 10⁻¹⁴. Scaled, mirrored and broken ones are refused.
- **Platforms:** the same numbers on x86-64, on aarch64 in an emulator and on wasm32, in both number types.

**Not checked.**

- Real sensors and real people. The simulated people walk straight from place to place, and never look at where the robot is going.
- Pose fusion on a slope with wheels and a gyro only. It takes the floor to be level.
- The dynamic window on a car, or in the air among people.
- Two robots that both have a window and meet each other. [Chunk 19](19-exploring-and-outside-command.md) does this. The Navigator changed a little for it, and the numbers above were measured again.

**Changed in earlier chunks while writing this.**

- **[Chunk 9](09-grid-planning.md):** D\* Lite could go on searching for ever when parts of the map changed between two moves. A move is now asked about from the same end every time, and what it promises is rounded.
- **[Chunk 11](11-control-and-two-plants.md):** pure pursuit swung to and fro when its path began behind it. It now turns at full speed first, and drives once it faces the path to within 45°.
- **[Chunk 2](02-simulator-world-and-robots.md):** a robot that somebody had walked into could not move any more. It can now back out.
- **[Chunk 3](03-simulator-sensors.md):** the simulated detector saw targets but no people. Now it sees both.
- **[Chunk 10](10-sampling-planning-and-path-shaping.md):** `Smooth` has `path_from`, for a robot that is already moving.
- **[Chunk 7](07-tracking.md):** `gate` moved from the tracking crate to the filters, because pose fusion needs it too. Tracking still exports it.
- **Python:** `Transform3.from_matrix`, `Simulation.add_person` and `people`. `PositionFix`, `Stamped` and `TrackedObject` can now be made by hand. A `CellMap` is no longer copied at every step.

The source is in [`sketches/crates/thunderjaw-nav`](../../sketches/crates/thunderjaw-nav) and [`sketches/crates/thunderjaw-planning/src/local/dwa.rs`](../../sketches/crates/thunderjaw-planning/src/local/dwa.rs), with [`sketches/python/example_nav.py`](../../sketches/python/example_nav.py) and [`sketches/python/check_nav.py`](../../sketches/python/check_nav.py).

**Added on 25 December.** A robot that stands within its goal's tolerance for half a second has arrived. A walking robot does not follow the last slow bit of an order, and could stand just before its goal for ever.
