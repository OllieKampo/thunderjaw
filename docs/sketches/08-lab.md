# Sketch 8: Lab

_One of the [API sketches](README.md): indicative code for the planned API, not the crates themselves._

This is `thunderjaw-lab`: it tries settings of an algorithm in many runs, says which is best, and says how sure that is. It works on anything that takes a setting and gives a score, and needs only `thunderjaw-core`.

| Part | Lands in |
| --- | --- |
| Experiments, the runner, records, comparisons, `Grid` and `Random` | 0.3.0 |
| `CmaEs`, `Bayes` and the command line tool | 0.4.0 |
| All of it from Python | 0.6.0 |
| `Halving` | 0.7.0 |
| `Pareto` | 0.9.0 |

## In use

You write one function: a setting and a seed go in, and scores come out. The experiment says what to try, what to make small, and how many runs it may take.

```rust
// One run: a setting and a seed in, scores out.
let course = |setting: &Setting, seed: u64| {
    let (time, crashes) = fly(setting.real("speed")?, setting.real("tilt")?, seed);
    Ok([("time", time), ("crashes", crashes)])
};
let space = Space::new().real("speed", 1.0, 9.0).log("tilt", 0.01, 1.0);
let experiment = Experiment {
    limits: vec![Limit::at_most("crashes", 0.0)],
    start: Some(Setting::new().with("speed", 2.0).with("tilt", 0.5)), // what is used today
    search: Bayes::default().into(),
    seeds: 10,   // for every setting
    budget: 400, // runs, all together
    ..Experiment::new("slalom", space, Goal::least("time"))
};
let results = Runner::default().run(&experiment, &course)?;

println!("{}", results.best()?.unwrap().setting);
println!("time: {}", results.gain()?.unwrap()); // on seeds that the search never saw
```

It prints:

```text
speed 5.889, tilt 0.01722
time: from 5.53 to 1.745, a change of -3.785 (-3.785 to -3.785) over 50 runs
```

The two numbers in brackets are where the true change lies, 95% sure. They are equal here because this made-up course is not random. When zero lies between them, the line ends with "which may be luck".

## What is tried (`setting.rs`, `space.rs`)

A setting is one value for each parameter, by name. A space says which values are allowed.

```rust
pub enum Value { Flag(bool), Whole(i64), Real(f64), Word(String) }

/// One choice for every parameter, by name. It is plain data and can be read, saved and compared.
pub struct Setting(BTreeMap<String, Value>);

impl Setting {
    pub fn with(self, name: impl Into<String>, value: impl Into<Value>) -> Self { /* ... */ }
    pub fn real(&self, name: &str) -> Result<f64> { /* ... */ } // and whole, word, get
    /// Fills a settings type of your own, field by field.
    pub fn to<S: DeserializeOwned>(&self) -> Result<S> { /* ... */ }
}

/// Which values a parameter may take. Both ends are allowed.
pub enum Param {
    Real([f64; 2]),
    /// For a number whose size is unknown: 0.01 to 0.1 gets as much attention as 1 to 10.
    Log([f64; 2]),
    Whole([i64; 2]),
    /// Things with no order between them, or a few values picked by hand.
    OneOf(Vec<Value>),
}

pub struct Space(BTreeMap<String, Param>);

impl Space {
    pub fn real(self, name: &str, from: f64, to: f64) -> Self { /* ... */ } // log, whole, one_of
    /// A search works with numbers from 0 to 1, one for each parameter. This makes them a setting.
    pub fn setting(&self, place: &[f64]) -> Setting { /* ... */ }
    /// The way back. It refuses a setting that is not in the space.
    pub fn place(&self, setting: &Setting) -> Result<Vec<f64>> { /* ... */ }
}
```

The settings types in the other crates can be read from a file already, so `setting.to::<CoordinatedTurn>()` fills one without any glue. The searches never see a name or a unit, only numbers from 0 to 1.

## What comes back (`objective.rs`, `score.rs`)

```rust
/// Something to try settings on: a filter over recorded readings, a scenario, a gait. The same
/// setting and the same seed must give the same scores, and one run knows nothing of another.
pub trait Objective: Sync {
    /// `Err` is for mistakes, and stops the experiment. A run that went badly is a score.
    fn run(&self, setting: &Setting, seed: u64) -> Result<Scores, Problem>;
}

/// What one run came to: numbers by name. A run that did not work out says why, and it counts
/// as worse than any run that did.
pub struct Scores {
    pub scores: BTreeMap<String, f64>,
    pub failed: Option<String>,
}

/// What to make small, or large.
pub struct Goal { pub score: String, pub want: Want, pub over: Over }

/// What has to hold before the goal counts at all. For every run, unless `over` says otherwise.
pub struct Limit { pub score: String, pub at_most: Option<f64>, pub at_least: Option<f64>, pub over: Over }

/// How the scores of many runs become one number.
pub enum Over {
    Mean,
    Worst,
    /// What this share of the runs keeps to: `Share(0.9)` lets one run in ten be worse.
    Share(f64),
}
```

Any closure that gives a number, or numbers by name, is an objective. Settings are ranked without weights:

1. The one with fewer failed runs is better. A score that is not a number counts as a failed run.
2. If those are equal, the limits decide, in the order you gave them.
3. If both keep every limit, the goal decides.

## The experiment (`experiment.rs`)

```rust
/// Everything that decides how a tuning goes, as plain data. The same experiment on the same
/// objective gives the same results, on any machine and with any number of threads.
pub struct Experiment {
    pub name: String,
    /// What is being tuned, such as a commit. A record is only added to by the same version.
    pub version: String,
    /// Another one gives other random settings, and other seeds to the runs.
    pub seed: u64,
    /// How many seeds each setting is tried on. They are the same ones for every setting, so
    /// that no setting gets the easy runs.
    pub seeds: u32,
    /// How many runs the search may use, all together.
    pub budget: u64,
    /// How many new seeds the best setting is checked on at the end, against `start`.
    pub fresh: u32,
    /// One goal, or a few that pull against each other.
    pub goals: Vec<Goal>,
    pub limits: Vec<Limit>,
    pub space: Space,
    /// What is used today. It is tried first, and is what the best one has to beat.
    pub start: Option<Setting>,
    pub search: Method,
}
```

It loads from a file and saves to one, so the app and the command line open the same experiment. This is `route_tuning.toml`:

```toml
# Which speed brings the rover closest to the mark, without touching the wall?
name = "route speed"
seeds = 4
budget = 100
fresh = 4
goals = [{ score = "gets there" }]
limits = [{ score = "touches nothing", at_most = 0.0 }]

[space]
"scenario.script.0.order.velocity.forward" = { real = [0.2, 1.0] }

[start]
"scenario.script.0.order.velocity.forward" = 0.4

[search.bayes]
```

## The runner and the record (`runner.rs`, `record.rs`)

```rust
/// How an experiment is run on this machine. Nothing in here changes what comes out.
pub struct Runner {
    pub threads: usize, // zero for one on each core
    /// Where every run is written down as it finishes. An experiment that was stopped goes on
    /// from its record.
    pub record: Option<PathBuf>,
}

impl Runner {
    pub fn run(&self, experiment: &Experiment, objective: &impl Objective) -> Result<Results> { /* ... */ }
    /// With a search of your own, and a look at every run as it finishes: always in the same
    /// order, and with the chance to stop.
    pub fn run_watched(
        &self, experiment: &Experiment, search: &impl Search, objective: &impl Objective,
        watch: &mut dyn FnMut(Finished) -> ControlFlow<()>,
    ) -> Result<Results> { /* ... */ }
    /// Tries settings of your own on any runs, without a search.
    pub fn try_out(
        &self, experiment: &Experiment, objective: &impl Objective, settings: &[Setting], runs: Range<u32>,
    ) -> Result<Vec<Trial>> { /* ... */ }
}

pub struct Results { pub experiment: Experiment, pub trials: Vec<Trial>, pub stopped: bool }

impl Results {
    /// The ones that a record holds. An experiment that is still running can be looked at too.
    pub fn load(path: impl AsRef<Path>) -> Result<Self> { /* ... */ }
    /// The best setting on the seeds of the search.
    pub fn best(&self) -> Result<Option<&Trial>> { /* ... */ }
    /// The best setting against `start` on the fresh seeds, in the first goal's score.
    pub fn gain(&self) -> Result<Option<Comparison>> { /* ... */ }
    /// The settings that no other beats in every goal at once, best in the first goal first.
    pub fn front(&self) -> Result<Vec<&Trial>> { /* ... */ }
    /// The parameters whose best value lies at an end of their range, so that a better one may
    /// lie outside it.
    pub fn at_the_edge(&self) -> Result<Vec<&str>> { /* ... */ }
}
```

The runner shares the runs out over the threads and hands the results over in the order they were asked for. The number of threads therefore changes nothing but the time. A setting that comes up twice is not run again on the same seeds.

The record is a text file with one line of JSON for each run. The first line holds the whole experiment:

```text
{"lab":1,"experiment":{"name":"slalom","seed":0,"seeds":10,"budget":400, ...}}
{"trial":0,"seed":0,"setting":{"speed":2.0,"tilt":0.5},"scores":{"crashes":0.0,"time":5.5}}
{"trial":0,"seed":1,"setting":{"speed":2.0,"tilt":0.5},"scores":{"crashes":0.0,"time":5.51}}
```

There are no clock times in it, so two records of one experiment are the same file, byte for byte. A program that dies leaves at most one line cut off, and the next start goes on from there.

## Is it really better (`stats.rs`)

```rust
/// What many runs of one setting say about a score.
pub struct Summary {
    pub runs: usize,
    pub mean: f64,
    /// Where the true mean is, 95% sure. Everything if there are fewer than two runs.
    pub low: f64,
    pub high: f64,
    pub deviation: f64, // from one run to the next
    pub least: f64,
    pub most: f64,
}

/// How much a score changes from one setting to another. Every run is compared with the one that
/// had the same seed, so what makes a run hard for both does not count.
pub struct Comparison { pub before: f64, pub after: f64, pub change: Summary }

impl Comparison {
    /// Whether the change is more than luck: zero is outside its 95% range.
    pub fn sure(&self) -> bool { /* ... */ }
}
```

Comparing seed by seed saves a lot of runs. On the tracker of [chunk 7](07-tracking.md), giving every setting its own seeds would have taken 2.5 times as many runs to see what a wider gate does, and 21 times as many for the limit at which a track is confirmed. Over everything measured it was between 1.3 and 27 times as many.

### Accepting a demo

```rust
/// A demo or a release passes with at most so many failures in so many runs.
pub struct Rule { pub at_most: u32, pub of: u32 }

impl Rule {
    /// How often something gets through that fails with this chance in every run.
    pub fn lets_through(&self, chance: f64) -> f64 { /* ... */ }
    /// Runs a setting on seeds from `first` on. It ends early once there are too many failures.
    pub fn check(
        &self, runner: &Runner, objective: &impl Objective, setting: &Setting, limits: &[Limit], first: u64,
    ) -> Result<Acceptance> { /* ... */ }
}

pub struct Acceptance { pub passed: bool, pub failures: Vec<(u64, String)>, pub runs: u32 }

impl Acceptance {
    /// Between which chances of failing the truth lies, 95% sure.
    pub fn chance(&self) -> (f64, f64) { /* ... */ }
}
```

The design's example of a rule, at most 3 failures in 100, is easy on a demo that is not quite good enough. The table gives how often it accepts one, next to the same share of five times as many runs:

| It fails in | At most 3 in 100 | At most 15 in 500 |
| --- | --- | --- |
| 1% of runs | 98% | 100% |
| 3% of runs | 65% | 57% |
| 6% of runs | 14% | 0.2% |
| 10% of runs | 0.8% | 0% |

So 100 runs tell a good demo from a bad one, and 500 are needed to tell 3% from 6%. `lets_through` gives these numbers before a rule is chosen.

## The searches (`search/`)

A search is asked for settings in batches and is told how each batch did. It knows nothing of threads, files or what is being tuned.

```rust
pub trait Search {
    fn start(&self, task: &Task) -> Result<Box<dyn Hunt>>;
}

/// A search on its way through one experiment.
pub trait Hunt {
    /// Takes how the last settings did, in the order they were asked for, and gives the next
    /// ones. An empty answer ends the search.
    fn next(&mut self, told: &[Told]) -> Result<Vec<Ask>>;
}

/// One setting to try, on these runs. Only a setting that gets all of its seeds can become the
/// best one.
pub struct Ask { pub setting: Setting, pub runs: Range<u32> }

pub struct Told { pub setting: Setting, pub mark: Mark }
```

A search that you write yourself goes to `run_watched`. The ones that come with the lab are six:

```rust
/// Every combination. With one parameter it is a sweep, and draws a curve.
pub struct Grid { pub steps: u32 }

/// As many settings as the budget has room for, spread evenly over the space from a random start.
pub struct Random {}

/// Many settings on a few seeds each, then the best third on three times as many, and so on until
/// the last ones have had every seed.
pub struct Halving { pub first: u32, pub cut: u32 }

/// Tries a cloud of settings, moves the cloud toward the better half and stretches it along the
/// way it went. For numbers that depend on each other, with a few hundred settings or more.
pub struct CmaEs { pub width: f64, pub size: Option<u32>, pub new_seeds: bool }

/// Draws a likely map of the score from every setting so far, and tries the place that promises
/// most. For runs that take seconds or more, with up to a few hundred settings.
pub struct Bayes { pub first: Option<u32>, pub batch: u32 }

/// For goals that pull against each other. It draws a map as `Bayes` does, each time of another
/// mix of the goals, so that the settings it tries spread along the front.
pub struct Pareto { pub batch: u32 }
```

`Random` does not draw each setting on its own. Settings drawn like that bunch up in some places and leave holes in others, so it steps through the space evenly from a random start.

### Which one to take

Two test functions with a known best value were searched. The table gives how far above it the found setting still was, as the middle one of many repeats. In the last two rows random noise was added to every run.

| Problem | Settings tried | `Random` | `Halving` | `CmaEs` | `Bayes` |
| --- | --- | --- | --- | --- | --- |
| Branin, 2 parameters | 40 | 1.47 |  | 0.88 | 0.0001 |
| Hartmann, 6 parameters | 60 | 1.71 |  | 0.88 | 0.045 |
| Hartmann, 6 parameters | 120 | 1.28 |  | 0.22 | 0.0000 |
| Branin with noise | 40 | 1.47 | 0.50 | 0.91 | 0.079 |
| Hartmann with noise | 120 | 1.28 | 0.99 | 0.24 | 0.036 |

`Bayes` is far ahead while there are at most a few hundred settings, which is what a simulated robot allows. Its own work grows quickly: finding the next setting takes 0.03 s after 100 settings, 0.13 s after 200 and 0.65 s after 300. Beyond that `CmaEs` takes over.

For several goals the measure is how much of the area behind the true front was found:

| Problem | Settings tried | `Pareto` | NSGA-II (pymoo) |
| --- | --- | --- | --- |
| ZDT1 | 60 | 95% | 0% |
| ZDT1 | 120 | 98% | 8% |
| ZDT1 | 1,000 |  | 95% |
| ZDT2 | 120 | 97% |  |

## Scenarios (`scenario.rs`, with the `sim` feature)

A scenario from [chunk 4](04-simulator-scenarios.md) is an objective as it stands. Each of its checks becomes a score under its own name, and `failures` counts the ones that did not pass.

```rust
impl InScenario {
    /// Nobody but the script at the controls.
    pub fn load(path: impl AsRef<Path>) -> Result<Self> { /* ... */ }
    /// With a program of your own, which steps the run to its end.
    pub fn driven_by<Q>(self, program: Q) -> InScenario<Q>
    where Q: Fn(&Setting, &mut Run) -> Result<(), Problem> + Sync { /* ... */ }
    /// The scenario as one run has it, to look at in the app.
    pub fn scenario(&self, setting: &Setting, seed: u64) -> Result<Scenario> { /* ... */ }
}
```

A parameter called `scenario.robots.rover.sensors.lidar.hz` is that place in the scenario's file. All other names are for your program. The seed of each run also makes the world, if the world is generated. A seed whose world has no way through takes the next one that has, and it is the same one for every setting.

The command line tool does the same without any code, and its exit code says to CI whether the scenario was accepted:

```text
$ thunderjaw-lab tune route_tuning.toml route.toml --record speeds.jsonl
best: scenario.script.0.order.velocity.forward 0.4999
gets there: from 0.6 to 0.0006048, a change of -0.5994 (-0.5994 to -0.5994) over 4 runs

$ thunderjaw-lab accept route.toml --at-most 3 --of 100
accepted: 0 failures in 100 runs, so it fails 0.0% to 3.6% of the time
```

## From Python

A setting is a dict, and an objective is a function that returns a number or a dict of numbers. This tunes the tracker of [chunk 7](07-tracking.md):

```python
from functools import cache
from thunderjaw import lab, sim
from thunderjaw.filters import ConstantVelocity
from thunderjaw.tracking import Score, Tracker, Tracks

@cache  # every setting gets the same seeds, so each of these is made once
def watch(seed):
    ...  # ten seconds of eight targets, seen by a simulated detector

def follow(setting, seed):
    model = ConstantVelocity(2, wander=setting["wander"])
    tracker = Tracker(model, gate=1.0 - setting["refused"], clutter=detector.clutter)
    tracks, score = Tracks(), Score(within=1.0)
    for time, detections, truth in watch(seed):
        tracks, _ = tracker.step(tracks, time, detections)
        if time > 1.0:
            score.add(truth, tracks.objects)
    return {"swaps": score.swaps, "error": score.error}

experiment = lab.Experiment(
    "tracker",
    space={"wander": lab.log(0.03, 10.0), "refused": lab.log(1e-5, 0.1)},
    goals=lab.least("error"),
    limits=[lab.limit("swaps", at_most=0.2, over="mean")],
    start={"wander": 3.0, "refused": 0.01},  # what is used today
    search=lab.Bayes(),
    seeds=10, budget=300, fresh=30,
)
results = experiment.run(follow, record="tracker.jsonl")
results.best           # {'refused': 1e-05, 'wander': 0.209}
print(results.gain)    # from 0.1472 to 0.09435, a change of -0.05287 (-0.06031 to -0.04544) over 30 runs
results.at_the_edge    # ['refused']: a better value may lie outside the range
results.table()        # one row for each run, ready for a data frame

# A scenario can be tuned as it is. Its runs are all Rust, so they get every core.
scenario = sim.Scenario.load("route.toml")
speed = "scenario.script.0.order.velocity.forward"
fastest = lab.Experiment("route", space={speed: lab.real(0.2, 1.0)}, goals=lab.least("gets there"),
                         search=lab.Grid(steps=17), seeds=1, budget=17, fresh=0)
fastest.run(scenario).best

# And it can be accepted: at most 3 failures in 100 on seeds nobody has tuned on.
rule = lab.Rule(at_most=3, of=100)
rule.lets_through(0.06)  # 0.14: one in seven that fail six times in a hundred still gets through
accepted = rule.check(scenario, first=5_000)
```

In a space, a plain list such as `["greedy", "hungarian"]` is a choice. A function raises `lab.Failed("fell over")` for a run that went badly. Any other exception stops the experiment and comes out as it was raised.

### The binding

The function goes behind the same trait as an objective in Rust:

```rust
struct Function(Py<PyAny>);
impl Objective for Function {
    fn run(&self, setting: &Setting, seed: u64) -> Result<Scores, Problem> {
        Python::attach(|py| match self.0.call1(py, (dict(py, setting)?, seed)) {
            Ok(given) => scores(given.bind(py)),
            Err(error) if error.is_instance_of::<Failed>(py) => Ok(Scores::failed(error.value(py).to_string())),
            Err(error) => Err(error),
        })
        .map_err(Into::into)
    }
}
```

A Python function runs on one thread unless you give `threads=`. Python lets only one thread work at a time, so more threads help only while the function is inside Thunderjaw or NumPy. A function that spent its time in the simulator took 0.70 s on one thread and 0.22 s on four. One in plain Python took as long on four as on one. Ctrl-C works between two runs.

## What it says about our own algorithms

### The tracker

The defaults of [chunk 7](07-tracking.md) hold. The search tried 50 settings of six parameters on 100 seeds each, to have fewer mix-ups, misses and ghosts. Its best one scored 0.230 in the search. On 400 fresh seeds it scored 0.318, and the defaults 0.312, so there was nothing to win.

This is why the check on fresh seeds is built in. The best of many settings is always partly the luckiest one. With 16 seeds each it was much worse: every search promised about 0.13 and delivered about 0.3, because a mix-up happens only once in several runs.

### The noise of the pose filter

This is the first job the design gives the lab. A rover drove for a minute on wheels that slip, with GPS five times a second, and two numbers were tuned: how far the wheels and how far the GPS are trusted. Surprise compares the real errors with the ones the filter expects. It is 3 for an honest filter, and higher for one that is too sure of itself.

| Tuned for | Error | Surprise |
| --- | --- | --- |
| Nothing, both numbers at 1 | 0.327 m | 8.0 |
| Least error against the true pose | 0.297 m | 0.5 |
| Readings that the filter finds likely | 0.301 m | 3.1 |

The error is nearly the same in the last two rows, and only the last one is honest about it. It also needs no true pose, so it works on a recording from a real robot.

It fails when a sensor's errors last. With GPS that drifts by 0.7 m over ten seconds, tuning for likely readings made the error worse, from 0.755 m to 0.951 m, and the surprise was still 10.7. No setting of these two numbers gave both a small error and an honest one. Such a drift needs a place in the filter's state, as the gyro's has in [chunk 6](06-other-filters.md).

## Questions the code raised

All of these were agreed on 23 December 2026 and are in the design. L8 and L9 changed something decided before.

| \# | Question | In the sketch | The other way |
| --- | --- | --- | --- |
| L1 | Which seeds does each setting get? | The same ones for every setting, which are then compared seed by seed | Seeds from the experiment's seed and the trial's index, as the design had it. Every run then sees something new, and the same answer took 1.3 to 27 times as many runs |
| L2 | What is reported for the best setting? | How it compares with today's setting, on seeds the search never saw | Its score in the search. It costs no extra runs, and it always looks too good |
| L3 | What if a run goes wrong? | A mistake in the code stops the experiment. A run that went badly, such as a fall, is a result that ranks below every run that finished | Both count as the worst score. A night of tuning then survives a rare crash, and a typing mistake looks like a bad setting |
| L4 | How do several wishes become one ranking? | Limits first, in the order given, and then the goal. There is nothing to weigh | One number with weights and penalties. A little more speed can then pay for a collision, and the weights have to be tuned too |
| L5 | How does a search keep many cores busy? | It asks for a whole batch and waits for all of it, so results never depend on threads or timing | It hands out a new setting whenever a core is free, as asynchronous halving does. No core waits, and two runs of one experiment differ |
| L6 | Which seeds does `CmaEs` use? | New ones for every cloud, and its answer is the middle of the last cloud. In 7 of 8 test cases the result was 10 to 20% better | The same ones for all clouds, and its answer is the best setting it tried. It then fits itself to the lucky seeds and promises too much |
| L7 | How are several goals searched? | With the map of `Bayes`, for another mix of the goals each time | With NSGA-II, the usual choice. It has no limit on the number of settings, and it needs about 1,000 for what the map finds in 60 |
| L8 | When does `Bayes` ship? | With 0.4.0 in place of `Halving`, which moves to 0.7.0. With noise, `Bayes` came 6 and 27 times closer to the best value than `Halving`, at the 40 to 120 settings that a demo can afford | `Halving` with 0.4.0 and `Bayes` with 0.7.0, as decided on 19 December. `Halving` is much shorter, at 70 lines against 360 |
| L9 | Is the lab generic over `f32` and `f64`? | No. Its settings and scores are `f64`, and what it tunes may use either | Yes, like every other crate. Every type then carries a number type, and it changes nothing about the algorithm being tuned |
| L10 | Does it need `rayon` and a sweep module? | Neither. Threads from the standard library are enough, so the lab also builds for WebAssembly, and a sweep is a `Grid` over one parameter | Both, as the design proposed. `rayon` shares out many tiny jobs better, and one run of an algorithm is not tiny |
| L11 | What is a record? | One line of JSON for each run, without clock times. Any tool reads it, and two records of one experiment are the same file | A binary file like the run logs of [chunk 4](04-simulator-scenarios.md). It is smaller and opens faster, and only Thunderjaw can read it |
| L12 | How does a parameter reach a scenario? | By its place in the file, so everything in a scenario can be tuned as it is | By a short name that the scenario declares. Experiments read better and survive a renamed robot, and every scenario has to foresee what will be tuned |
| L13 | What is a filter's noise tuned for? | For readings that the filter finds likely, with error and surprise reported beside it. It needs no true pose | For the least error against the true pose. The error was 1% smaller, and the filter's own idea of its error more than twice too large |

## What was checked

The 17 new tests pass, and so do the Python examples and checks of the earlier chunks.

**The searches.** `CmaEs` needs as many settings as pycma, the author's own version, to get within 1e-8 of the best value. In ten dimensions it took 1,410 against 1,410 on a sphere, 4,036 against 4,190 on a stretched one, and 5,384 against 5,510 on Rosenbrock's curved valley. The map that `Bayes` draws agrees with scikit-learn to 8 digits.

**The statistics.** Ranges of a mean, ranges of a chance and the odds that a rule lets something through all agree with SciPy to 12 digits. On made-up data the 95% ranges held the true value 93 to 97.5% of the time.

**The same result everywhere.** All six searches gave identical numbers on x86-64, on 64-bit ARM and in WebAssembly. The ARM run was emulated. One thread and seven gave the same results and the same record, byte for byte. The runs of the earlier chunks still give the numbers they gave before.

**The record.** An experiment that was cut off in the middle of a line went on from there and ended with the same file as one that ran through. Another experiment's record is refused.

**What it costs.** The lab itself takes 3 to 13 millionths of a second for each run, from Rust or from Python.

**Not checked.** Experiments that run for hours, records with millions of lines, `Halving` against another version of it, and the Lab view of the app, which will open these records.

**Changed in earlier chunks while writing this.** Nothing.

**Added on 25 December.** The verdict of a run turns into scores (`Scores::from(verdict)`), so a program of your own is an objective in a few lines. The command line tool is also a function, which the demos call with their own programs. From Python, a scenario with a `[program]` in it is played by that program.
