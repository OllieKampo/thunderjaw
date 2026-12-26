# Sketch 7: Tracking

_One of the [API sketches](README.md): indicative code for the planned API, not the crates themselves._

This is `thunderjaw-tracking`: following many things that move at once, from detections that do not say which is which. Some detections are missing, and some are of nothing at all.

| Part | Lands in |
| --- | --- |
| `Tracker`, `Tracks`, the solvers and the gate | 0.3.0 |
| `ConstantAcceleration` and `CoordinatedTurn`, in `thunderjaw-filters` | 0.3.0 |
| `TrackedObject`, in `thunderjaw-core` | 0.3.0 |
| All of it from Python | 0.6.0 |

## In use

A tracker holds settings only. What it remembers is a `Tracks` beside it, as with the filters of [chunk 5](05-kalman-filters.md).

```rust
let tracker = Tracker::new(ConstantVelocity::<2> { wander: 0.3 });
let mut tracks = Tracks::new();

for (time, detections) in scans {
    tracker.step(&mut tracks, time, &detections)?;
}
for object in tracks.objects() {
    println!("{:?} at {} going {}", object.id, object.position, object.velocity);
}
```

Every number has a default, and `clutter` is the one to set: how many false alarms the detector gives per square metre. The simulated `Detector` tells it. A real one shows it when nothing moves in front of it.

## Who gets what (`assign.rs`)

At every step the tracker has to decide which detection belongs to which track. That is a table of costs with a track in each row and a detection in each column, and a solver that picks the pairs. Both stand on their own, so a team of robots can share out its goals with the same call.

```rust
/// What it costs to give each column to each row. Anything that is not a finite number, such as
/// infinity, forbids the pair.
pub struct Costs<T: Float = f64> {
    rows: usize,
    columns: usize,
    values: Vec<T>, // row by row
    /// What it costs to leave a row with nothing. `None` leaves a row out only if it must be.
    pub skip: Option<T>,
}

impl<T: Float> Costs<T> {
    pub fn new(rows: usize, columns: usize, cost: impl FnMut(usize, usize) -> T) -> Self { /* ... */ }
    /// `None` for a pair that is forbidden.
    pub fn get(&self, row: usize, column: usize) -> Option<T> { /* ... */ }
}

pub trait Assignment<T: Float = f64> {
    /// The column that each row gets, if any. No column is given out twice.
    fn solve(&self, costs: &Costs<T>) -> Vec<Option<usize>>;
}

/// Takes the cheapest pair first, then the cheapest of what is left. As a tracker's solver this
/// is nearest-neighbour association.
pub struct Greedy;

/// Finds the lowest total there is. As a tracker's solver this is global-nearest-neighbour
/// association.
pub struct Hungarian;
```

`Hungarian` adds one row at a time along the shortest path and keeps a price for every row and column. The prices prove that no other choice is cheaper. The Jonker-Volgenant and auction solvers will be two more types behind the same trait.

Taking the cheapest pair first gives a worse total in about one small problem in ten, and in half of the larger ones. In a tracker it matters less, because the gate leaves few choices. It shows when targets stay close together: for pairs walking side by side it mixed them up 0.85 times in 20 seconds, and `Hungarian` 0.35 times.

## How targets move (`thunderjaw-filters`, `models.rs`)

The two new motion models stand beside `ConstantVelocity` in the filter crate, so they work with every filter and without a tracker.

```rust
/// A thing in D dimensions that keeps speeding up or braking as it does now, near enough. The
/// state is its position, its velocity and its acceleration.
pub struct ConstantAcceleration<const D: usize, T: Float = f64> {
    pub wander: T, // m/s², how far each acceleration strays in one second
}

/// A thing in the plane that keeps its speed and its turn rate, near enough. The state is x, y,
/// their two speeds, and the turn rate.
pub struct CoordinatedTurn<T: Float = f64> {
    pub wander: T,      // m/s, how far each speed strays in one second
    pub turn_wander: T, // rad/s, in one second
}
```

`Unicycle` from [chunk 5](05-kalman-filters.md) also moves in arcs, but it has to know which way the thing faces, and one look at a stranger does not tell. So `CoordinatedTurn` keeps two speeds in place of a heading.

The tracker adds one thing to a motion model: what to believe about a target that was seen once.

```rust
/// A motion model that a tracker can use, for a target in D dimensions. Its state begins with
/// the position and then the velocity.
pub trait TargetModel<const N: usize, const D: usize, T: Float = f64>: MotionModel<N, T, Control = ()> {
    /// Its place is known, and it may be going any way at up to about `speed`.
    fn first(&self, place: &Gaussian<D, T>, speed: T) -> Gaussian<N, T>;
}
```

### Which model to take

Each cell gives how often two targets were mixed up in a run of 20 seconds, and how far off the places were. The filter smooths the detector's noise of 0.1 m on each axis.

| Model | Four driving circles at 4 m/s | Four that stop and go | Twenty walking about |
| --- | --- | --- | --- |
| Constant velocity, `wander` 0.3 | 59 times, 0.39 m | 2.7 times, 0.17 m | 0.4 times, 0.09 m |
| Constant velocity, `wander` 1 | 0.4 times, 0.14 m | 0.0 times, 0.11 m | 0.9 times, 0.11 m |
| Constant acceleration, `wander` 3 | 0.1 times, 0.12 m | 0.1 times, 0.12 m | 2.0 times, 0.12 m |
| Coordinated turn, 0.3 and 0.3 | 0.0 times, 0.10 m | 2.7 times, 0.17 m | 0.4 times, 0.09 m |

No model wins everywhere, and one set too tight loses its targets altogether. Constant velocity with a `wander` of 1 is a safe first choice. A tracker that switches between models as it goes is planned for after 1.0.0.

### The gate (`gate.rs`)

A gate is the distance beyond which a detection cannot belong to a track. The caller gives a share of true readings to let through, and this turns it into a squared distance in deviations. It works for any number of dimensions, without a table. Since [chunk 12](12-navigation.md) it lives in the filters crate, because pose fusion needs it too, and tracking passes it on.

```rust
/// 9.21 for 0.99 of the readings of a place in the plane, 11.34 in space.
pub fn gate<T: Float>(share: T, numbers: usize) -> T { /* halves an interval, 53 times for f64 */ }
```

## Tracks (`track.rs`)

Planners and the app need to know what is out there, but not how it was worked out. So that part is a small type in `core`, and the rest stays in the track.

```rust
// in thunderjaw-core

/// Stays the same for as long as a tracker follows one thing, and never comes back.
pub struct TrackId(pub u32);

/// Something that moves, as a tracker gives it and a planner takes it.
pub struct TrackedObject<T: Float = f64> {
    pub id: TrackId,
    pub position: Point3<T>, // at height zero from a tracker that works in the plane
    pub velocity: Vector3<T>,
    pub covariance: Matrix<T, 6, 6>, // of the position, then the velocity
}

// in thunderjaw-tracking

pub enum TrackStatus {
    /// It may still be a false alarm.
    Tentative,
    Confirmed,
    /// Not seen for too long. It is gone with the next step.
    Lost,
}

pub struct Track<B, T: Float = f64> {
    pub status: TrackStatus,
    pub object: TrackedObject<T>,
    /// All that is believed about it, as its filter keeps it.
    pub belief: B,
    pub started: Time,
    pub seen: Time, // last
    /// How much likelier a target is than a row of false alarms, as a natural logarithm. It
    /// starts at zero, a detection that fits adds to it, and a look that finds nothing takes away.
    pub evidence: T,
}

/// What a tracker remembers from one step to the next.
pub struct Tracks<B, T: Float = f64> { /* the list, the next number, the time */ }

impl<B, T: Float> Tracks<B, T> {
    pub fn iter(&self) -> impl Iterator<Item = &Track<B, T>> { /* every track, the oldest first */ }
    /// What is out there: the confirmed tracks.
    pub fn objects(&self) -> impl Iterator<Item = &TrackedObject<T>> { /* ... */ }
    pub fn time(&self) -> Option<Time> { /* when the last detections came */ }
}
```

## The tracker (`tracker.rs`)

```rust
pub struct Tracker<P, F = Ekf, A = Hungarian, T: Float = f64> {
    pub model: P,
    pub filter: F, // any filter of chunks 5 and 6 that takes a plain state
    pub solver: A,
    /// The share of a target's own detections that are let through to its track.
    pub gate: T, // 0.999
    /// The chance that the detector sees a target that is there.
    pub detects: T, // 0.9
    /// How many false alarms there are per square metre, or per cubic metre in space.
    pub clutter: T, // 0.001
    /// About how fast a target may be going when it is first seen, m/s.
    pub speed: T, // 3
    /// A track is confirmed once what was seen of it is this many times likelier to come from a
    /// target than from false alarms.
    pub confirm: T, // 100,000
    /// And a track that is not yet confirmed is given up once it is only this many times as likely.
    pub drop: T, // 0.005, which is three misses in a row
    /// A track that has not been seen for this long is lost.
    pub forget: Duration, // 1 s
}

impl<P, F, A: Assignment<T>, T: Float> Tracker<P, F, A, T> {
    /// Takes in what a detector saw at one time, in the frame the tracks live in. That frame must
    /// not move, and `Detection::to_parent` brings the detections there. Each of them ends up in
    /// a track, old or new, and the answer says in which.
    pub fn step<const N: usize, const D: usize>(
        &self,
        tracks: &mut Tracks<F::Belief, T>,
        time: Time,
        detections: &[Detection<T>],
    ) -> Result<Vec<TrackId>>
    where
        P: TargetModel<N, D, T>,
        F: Filter<N, T>,
    {
        // 1. Move every track on to now, and work out where it should be seen. All on a copy, so
        // that an error leaves the tracks as they were.
        for track in &mut list {
            self.filter.predict(&mut track.belief, &self.model, &(), dt)?;
            expected.push(self.filter.expect(&track.belief, &sharp)?);
        }

        // 2. Pair them up. The confirmed tracks choose first and the others from what is left, so
        // that a false alarm never takes a detection from something known to be there.
        for status in [TrackStatus::Confirmed, TrackStatus::Tentative] {
            let rows: Vec<usize> = (0..list.len()).filter(|i| list[*i].status == status).collect();
            self.pair(&rows, &expected, &places, &mut pairs)?;
        }

        // 3. Take the detections in, and see which tracks to keep.
        for (track, pair) in list.iter_mut().zip(pairs) {
            match pair {
                Some((detection, worth)) => {
                    /* update the belief */
                    track.seen = time;
                    track.evidence += worth;
                }
                None => track.evidence += (T::one() - self.detects).ln(),
            }
            if track.status == TrackStatus::Tentative && track.evidence > self.confirm.ln() {
                track.status = TrackStatus::Confirmed;
            }
            if time - track.seen > self.forget {
                track.status = TrackStatus::Lost;
            }
        }
        list.retain(|t| t.status != TrackStatus::Tentative || t.evidence > self.drop.ln());

        // 4. Whatever is left over may be something new.
    }

    /// A pair is worth what it adds to the evidence. By distance alone, a track that hardly knows
    /// where it is would find everything near.
    fn pair<const D: usize>(/* ... */) -> Result<()> {
        let alarm = (self.detects / self.clutter).ln();
        let costs = Costs::new(rows.len(), places.len(), |row, column| {
            /* far along one axis, or taken already: infinity */
            let told = Innovation::new(&hoped, &seen.mean, Angles::NONE)?;
            if told.distance_squared <= limit { -(told.log_likelihood + alarm) } else { T::INFINITY }
        });
        // Going without costs what a miss costs, so a pair must be better than that.
        costs.skip = Some(-(T::one() - self.detects).ln());
        /* solve, and note the pairs */
    }
}
```

### What the simulator changed

We first wrote the recipe that the design had then: pairs priced by their distance, all tracks choosing together, a gate of 99%, and a track confirmed after 3 detections in 5 looks. It followed the targets, but it mixed them up often and reported many things that were not there. Four changes came out of that, and they are T1 to T4 below.

The detector looked ten times a second for 20 seconds, over a circle of 20 m, and saw a target nine times out of ten. It gave 5 false alarms a look, and 60 in the second row. Each number is an average over 60 runs. "Ghosts" are false objects for every 100 true ones.

| Targets | Mix-ups a run, first recipe | Mix-ups a run, sketch | Ghosts, first recipe | Ghosts, sketch |
| --- | --- | --- | --- | --- |
| Six whose ways cross in one spot | 1.1 | 0.2 | 21 | 0.4 |
| The same, among 60 false alarms a look | 2.2 | 0.1 | 802 | 0.4 |
| Three pairs, side by side 0.6 m apart | 1.4 | 0.4 | 21 | 0.0 |
| Twenty walking about | 10.7 | 0.4 | 22 | 4.4 |

Nearly all the ghosts left in the last row are people who had just walked out of view, whose tracks go on for the second that `forget` allows.

- **Who chooses first** did the most. On its own it took the last row from 10.7 mix-ups to 1.1, and without it the other three stop at 1.6 instead of 0.4. When all tracks choose together, a stray track that began a moment ago can win a detection from a target that has been followed for a minute.
- **The wider gate** alone took it to 3.1, and without it the others stop at 0.8. At 99%, one true detection in a hundred is refused. It then starts a second track beside the first, and the two compete from there on.
- **The price** alone took it to 6.1. With the other changes in place it made no difference to the mix-ups. It is in the sketch because the evidence needs the same number anyway.
- **Confirming by evidence** decides how many ghosts there are. With the other three changes in place, 3 of 5 still gave 13 ghosts for every true target in the heavy clutter, and 5 of 7 gave 9 in a hundred. Evidence gave 0.4 in a hundred, and it adapts: a new target is known after 0.3 s in a quiet scene and 0.5 s in a busy one, where 5 of 7 always takes about 0.5 s.

**What it depends on.** `clutter` has to be about right. In the heavy clutter, with the setting left at a forty-eighth of the truth, there was about one ghost for every true target. In the quiet scenes the default of 0.001 did as well as the true number.

## How well it did (`score.rs`)

The simulator knows where every target is, so a run can be scored. The score follows Bernardin and Stiefelhagen (2008). It pairs targets with objects at every step, keeps a pair together while it still fits, and counts what goes wrong. The numbers above come from it.

```rust
pub struct Score<T: Float = f64> {
    pub within: T, // m, how close an object must be to count as the target
    /// Targets followed and targets missed, one for each target and step.
    pub found: u64,
    pub missed: u64,
    /// Objects that are no target, one for each step.
    pub ghosts: u64,
    /// How often a target went from one number to another.
    pub swaps: u64,
    /* ... */
}

impl<T: Float> Score<T> {
    /// Targets by a number of their own, and what the tracker said at the same time.
    pub fn add<'a>(&mut self, truth: &[(u32, Point3<T>)], objects: impl IntoIterator<Item = &'a TrackedObject<T>>) { /* ... */ }
    /// The usual distance between a target and its object, in metres.
    pub fn error(&self) -> T { /* ... */ }
}
```

## From Python, using it

This runs as it stands. A rover drives a circle and follows six walkers with a detector on its mast.

```python
import numpy as np

from thunderjaw import sim
from thunderjaw.core import Transform3, VelocityCommand
from thunderjaw.filters import ConstantVelocity
from thunderjaw.tracking import Hungarian, Score, Tracker, Tracks

simulation = sim.Simulation(sim.World(), step=0.01, seed=3)
rover = simulation.add_robot("rover", sim.DiffDrive(), start=Transform3.identity())
detector = sim.Detector(range=20.0, detects=0.9, false_alarms=10.0, noise=0.1)
mount = Transform3.from_translation(0.2, 0.0, 1.0)
radar = rover.mount("radar", detector, hz=10, at=mount)
for i in range(6):
    simulation.add_target((2.0 * i - 5.0, 3.0 - i, 0.0), (0.6 - 0.2 * i, 0.4, 0.0), push=0.05)

tracker = Tracker(ConstantVelocity(2, wander=0.3), clutter=detector.clutter)
tracks = Tracks()
score = Score(within=1.0)
trails = {}

rover.drive(VelocityCommand(forward=0.5, turn=0.3))
while simulation.time < 20.0:
    for seen in simulation.run(seconds=0.01).readings_of(radar):
        # The tracks live in the world, so the detections have to get there first.
        world_to_radar = rover.pose * mount
        found = [detection.to_parent(world_to_radar) for detection in seen.value]
        tracks, ids = tracker.step(tracks, seen.time, found)
        for object in tracks.objects:
            trails.setdefault(object.id, []).append(object.position)
        if seen.time > 1.0:
            score.add(dict(enumerate(simulation.targets)), tracks.objects)

print(f"{score.swaps} swaps, {score.missed} missed, {score.ghosts} ghosts, {score.error:.2f} m off")
# 0 swaps, 0 missed, 0 ghosts, 0.08 m off
```

The example takes the rover's true pose from the simulator. A real robot has to use its own estimate, and then the pose's error goes into every track.

The solver also works on its own. It answers the way SciPy's `linear_sum_assignment` does, with the rows and the columns of the pairs:

```text
# Three robots share out four places to go.
robots = np.array([[0.0, 0.0], [5.0, 0.0], [0.0, 5.0]])
places = np.array([[1.0, 1.0], [6.0, 0.0], [4.0, 1.0], [0.0, 9.0]])
costs = np.linalg.norm(robots[:, None] - places, axis=2)
who, where = Hungarian().solve(costs)
costs[who, where].sum()  # as short as it gets, in total
```

## From Python, the bindings

`Tracks` is a frozen value, as a belief is in [chunk 5](05-kalman-filters.md): old tracks go in and new ones come out. `Score` adds up over a run, so it changes in place, as the simulation does.

In Rust the model, the filter and the sizes are all part of the tracker's type. Python does not have such types, so the binding builds one tracker for each pair of a ready-made model and a filter, fifteen in all, and hides them behind one small trait:

```rust
/// A tracker whose model and filter are settled.
trait Follow: Send + Sync {
    fn step(&self, tracks: &Tracks, time: Time, seen: &[tj::Detection]) -> PyResult<(Tracks, Vec<TrackId>)>;
}

struct Fixed<P, F, const N: usize, const D: usize>(tt::Tracker<P, F, Solver>);

impl<P, F, const N: usize, const D: usize> Follow for Fixed<P, F, N, D>
where
    P: TargetModel<N, D> + Send + Sync,
    F: Filter<N> + Send + Sync,
    F::Belief: Send + Sync + 'static,
{
    fn step(&self, tracks: &Tracks, time: Time, seen: &[tj::Detection]) -> PyResult<(Tracks, Vec<TrackId>)> {
        /* a copy of the Rust tracks, or an error if another kind of tracker made them */
        let ids = self.0.step(&mut next, time, seen).map_err(raise)?;
        /* and a plain copy of each track for Python to look at */
    }
}

#[pyclass(frozen, module = "thunderjaw.tracking")]
pub struct Tracker(Box<dyn Follow>);
```

Python's tracker takes `Ekf`, `Ukf` or `ParticleFilter`. `KalmanFilter` is left out, because on straight models `Ekf` gives the same numbers to the last digit.

## Questions the code raised

All twelve were proposals. They were agreed on 23 December 2026 and are in the design. T1 to T5 changed the recipe there, and T6, T7 and T12 changed smaller points.

| \# | Question | In the sketch | The other way |
| --- | --- | --- | --- |
| T1 | What makes a detection fit a track well? | How likely it is, which is the number the evidence of T3 adds up. One price then serves for both, and it also says what going without costs | Its distance in deviations, as the design had it. With T2 and T4 in place it did as well here. Without them it caused about twice as many mix-ups |
| T2 | Who chooses first? | Confirmed tracks, and then the tentative ones from what is left | All together, as the design implied. One solver call in place of two, and four times as many mix-ups in the crowd |
| T3 | When does a track count as real? | When the evidence says so: one threshold, which follows from how often the detector sees a target and how many false alarms it gives | After M detections in N looks, as the design had it. Easy to explain, and it needs no numbers from the detector. M and N then have to be tuned for each detector |
| T4 | How wide is the gate? | 99.9% of true readings | 99%, as the design had it. Fewer pairs to weigh, and twice as many mix-ups in the crowd |
| T5 | When is a confirmed track lost? | After a time without a detection, one second by default, so the rate does not matter | After K misses in a row, as the design had it. It then lasts ten times longer with a detector that is ten times slower |
| T6 | Are nearest and global nearest neighbour two methods? | No. They are one step with another solver, `Greedy` or `Hungarian` | Yes, with a file each, as the design had it. That leaves an obvious place for joint probabilistic association after 1.0.0, which weighs several detections for one track and so needs a step of its own either way |
| T7 | Where do the target models live? | In `filters`, with the other motion models. The tracker adds only how a track starts | In `tracking`, as the design had it. Everything for targets is then in one place, and a single target cannot be followed without that crate |
| T8 | What do planners and the app get? | `TrackedObject` in `core`: a number, a place, a velocity and how sure both are | The tracker's own `Track`. Then `planning` depends on `tracking`, and has to know which filter was used |
| T9 | Who moves the detections into the world? | The caller, with `Detection::to_parent`. The tracker only knows one frame that stands still | The tracker, given the sensor's pose at each step. One line less for the caller, and a tracker for a fixed camera needs a pose too |
| T10 | Where does the score live? | In `tracking`, because it pairs targets with the same solver | In `lab`, with the other scores. The tracker's own tests would then need `lab` |
| T11 | Can a target model be written in Python? | No, the three ready-made ones only. In Rust any model can be used | Yes, with a second tracker for sizes known only at run time. Each track would call Python several times a step. By [chunk 5](05-kalman-filters.md)'s timings, 100 targets would take 6 to 19 ms |
| T12 | What must two exact solvers agree on? | The total cost. When two choices cost the same, each solver may return either | The same pairs, as the design had it. That needs a rule for ties which every solver has to follow |

## What was checked

The 14 new tests pass, and so do the tests and Python examples of the earlier chunks.

**The solvers.** `Hungarian` found the best total on all 80,000 small problems that were also solved by trying every choice, half of them in `f32`, with forbidden pairs, ties and prices for going without. It agrees with SciPy on 4,000 larger ones to 14 digits. The gate agrees with SciPy's table to 11.

**The models.** The written slopes agree with small steps, and the noise with playing the random pushes through a millisecond at a time. One long step gives what many short ones give, exactly for constant acceleration and within 0.3% for a tenth of a second of coordinated turn. A filter that uses the turning model is as sure as it should be: it scores 5.06, and an honest one scores 5.

**The tracker.** With one target and no false alarms it gives the plain Kalman filter's numbers to the last digit. Every filter of chunks 5 and 6 with a plain state works in it, in the plane and in space. From a rover that drives in circles, things that stand still keep one number each. A detection that is not a number, or one from the past, gives an error and leaves the tracks as they were.

**The same result everywhere.** A minute of twelve targets followed from a moving rover, with five different trackers, gave identical numbers on x86-64, on 64-bit ARM and in WebAssembly, in both number types. The ARM run was emulated. The runs of the earlier chunks still give the numbers they gave before.

**A default that sat on an edge.** `f32` and `f64` first gave different track numbers. The limit for dropping a track was exactly five misses, so the last digit decided. The default now lies between two misses and three.

| One step, with a false alarm for every five targets | Time |
| --- | --- |
| 10 targets | 0.02 ms |
| 100 targets | 0.24 ms |
| 1,000 targets | 15 ms |
| From Python, 4 targets and 5 false alarms | 0.03 ms |

On a full table of 1,000 by 1,000 the solver takes 0.11 s, twice as long as SciPy's. That is where Jonker-Volgenant would help. In a tracker the gate leaves most of the table empty.

**Not checked.** Detections from real sensors, targets that hide behind each other or behind walls, and several detectors that see different areas. A detector that cannot see a track's place would count as a miss there.

**Changed in earlier chunks while writing this.** In `core`: `TrackedObject`, `TrackId` and `Detection::to_parent` are new. In `filters`: the two motion models are new. In `sim`: an eye mounted exactly at ground height was blind to everything above it, and now sees it. In Python, `add_target` takes a turn rate and random pushes, and `simulation.targets` gives the true places. The pages for chunks 1, 2, 3 and 5 say so.
