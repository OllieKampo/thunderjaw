# Sketch 15: Gym and gait testing

_One of the [API sketches](README.md): indicative code for the planned API, not the crates themselves._

A robot can now learn to walk here, and the code that will run on it can be tried here first. The gym steps thousands of robots at once, each on its own ground and with its own weight and motors. The simulator hands a robot's own control loop its senses, waits for its order, and judges the walk. The learning itself stays with RSL-RL, in Python.

We trained the stand-in quadruped, which weighs 2.8 kg, with it, in 15 million steps and 28 minutes on 4 cores. Asked for 0.5 m/s, it trots at 0.45 m/s in MuJoCo, and here it stays within 0.04 m/s, with noisy sensors. That is what the gate of 0.8.0 asks for, tried on the sketch's quadruped. The gate does not yet say how near to 0.5 m/s is near enough.

| Part | Lands in |
| --- | --- |
| Lockstep loop, robot logs, gait measures, ice and loads | `thunderjaw-sim`, 0.7.0 |
| `Env`, `BatchEnv`, pendulum and cart-pole | `thunderjaw-gym`, begun unpublished in 0.7.0 |
| `Arena`, `Randomizer`, the walking task, `Policy` | `thunderjaw-gym`, 0.8.0 |
| `Training`, which reads a training's record | `thunderjaw-lab`, 0.8.0 |
| The Python side and the adapter for RSL-RL | 0.8.0 |

## In use

```rust
// a scenario as in chunk 4, whose robot has joint encoders and an IMU
let mut dog = Lockstep::new(Run::new(scenario)?, "dog")?;
let policy = Arc::new(Policy::load("quadruped.safetensors")?);
let verdict = dog.drive(&mut policy.control()?)?; // or your own loop
println!("{verdict} {:?}", dog.gait().speed_error);

// many cart-poles, and a step for all of them
let mut batch = BatchEnv::new(64, 7, |_| Ok(CartPoleTask::default().env::<f32>()))?;
let mut rows = batch.rows();
batch.reset(&mut rows.observations)?;
batch.step(&actions, rows.each())?;
```

## The robot's own loop (sim, lockstep.rs)

```rust
/// All that a robot's control loop is given, each time round.
pub struct Senses<T: Float = f64> {
    pub time: Time,
    pub joints: JointState<T>,
    pub imu: ImuSample<T>,
    pub feet: Option<FootContacts<T>>,
    pub command: VelocityCommand<T>, // how it is asked to walk
}

/// The code that runs on the robot. It gets the same here as it gets there, and its answer is
/// carried out before it is asked again.
pub trait ControlLoop<T: Float = f64>: Send {
    fn step(&mut self, senses: &Senses<T>) -> Result<JointCommand<T>>;
}

impl<T: Float> Lockstep<T> {
    pub fn new(run: Run<T>, robot: &str) -> Result<Self>;
    pub fn drive(&mut self, by: &mut dyn ControlLoop<T>) -> Result<Verdict<T>>; // the rest of the run
    pub fn step(&mut self, order: JointCommand<T>) -> Result<&Senses<T>>; // or one period at a time
    pub fn walk(&mut self, command: VelocityCommand<T>); // as a script or a navigator asks
    pub fn gait(&self) -> GaitReport<T>;
    pub fn report(&self) -> &Report<T>; // chunk 20: all that happened in the last period
}
```

Your Rust loop needs one `impl`, and any closure of the right shape is a loop already. The two wait for one another, so a run comes out the same however slow either of them is. The loop runs as often as the joints are read.

A script can now give a robot of links a velocity, and it reaches the loop as `command`. A run without a loop says that it needs one.

## Playing a robot's log again (sim, lockstep.rs)

```rust
/// What a control loop sensed and ordered, time after time, on a real robot or on this one.
pub struct RobotLog<T: Float = f64> { pub moments: Vec<(Senses<T>, JointCommand<T>)> }

impl<T: Float> RobotLog<T> {
    pub fn from_file<R: Read + Seek>(file: &mut Replay<R, T>, robot: &str) -> Result<Self>;
    /// Gives the logged orders again, and measures how far from the log the joints then go.
    pub fn again(&self, robot: &mut Lockstep<T>) -> Result<Apart<T>>; // of each joint, and the worst moment
}

/// Writes the log of a run that happened elsewhere, on a real robot or in another simulator.
pub struct LogWriter<T: Float = f64> { /* the recorder of chunk 4 */ }
```

There is one log format. The simulator, a real robot and a walk in MuJoCo all write it, so one reader, one replay and one view serve them all. `Kept` puts a log around any loop, on the robot too.

| Whose orders, on which robot | Joints furthest from the log, RMS |
| --- | --- |
| Our robot's, on the same robot | 0 |
| Our robot's, with 300 g on its back | 0.013 rad |
| MuJoCo's, on our robot | 0.020 rad |
| MuJoCo's, with half a kilogram on our robot | 0.033 rad |

## What gets in its way, and how it walks (sim, world.rs, gait.rs)

```rust
/// A piece of ground that grips better or worse than the rest: ice, a wet place, a mat.
pub struct Patch { pub center: [f64; 2], pub size: [f64; 2], pub yaw: f64, pub friction: f64 }

/// Something heavy that is strapped on. A field of `Dynamic`.
pub struct Load { pub mass: f64, pub at: [f64; 3], pub size: [f64; 3], pub on: Option<String> }

/// How to judge a walk.
pub struct Gait<T: Float = f64> {
    pub tilt: T,          // it has fallen when it leans this far, 1 rad
    pub drop: T,          // or is this much lower than at the start, one half
    pub stride: Duration, // its speed is averaged over this long, 0.5 s
    pub settle: Duration, // and counts this long after a new order, 1 s
    pub limit: T,         // a motor is at its limit from this share on, 98%
}

pub struct GaitReport<T: Float = f64> {
    pub speed_error: Option<T>, // m/s, RMS over strides. `None` before the first one
    pub turn_error: Option<T>,  // rad/s
    pub fall: Option<(Time, Fall)>, // Tipped or Dropped
    pub at_torque: Vec<T>, // the share of the time that each joint's motor was at this limit
    pub at_speed: Vec<T>,
}
```

Pushes and hills are there since [chunk 14](14-contact-and-actuators.md). A scenario can check all three measures, as `speed_error`, `fallen` and `at_limit`, so the lab can tune and accept a walk like anything else.

This is what the trained policy withstands at 0.5 m/s:

| In its way | It stays up in | Speed error |
| --- | --- | --- |
| Nothing | 1 of 1 | 0.038 m/s |
| A push of 20 N from the side for 0.1 s | 8 of 8 | 0.064 m/s |
| A push of 30 N | 0 of 8 |  |
| A metre of ice, friction 0.05 | 8 of 8 | 0.070 m/s |
| Bumps up to 4 cm high | 8 of 8 | 0.062 m/s |
| 2 kg on its back, and it weighs 2.8 kg | 1 of 1 | 0.072 m/s |
| 3 kg on its back | 1 of 1 | it stands and does not walk |

It never trained on hills, on friction below 0.4 or with more than 300 g on its back.

## Environments, and many at once (gym, env.rs, batch.rs)

```rust
/// Something to learn. Every array belongs to the caller, and a step takes no new memory once it
/// has run for a while.
pub trait Env: Send {
    fn sizes(&self) -> Sizes; // seen, hidden, action
    fn limit(&self) -> u32;   // how many steps an attempt lasts. Whoever runs it counts them
    fn reset(&mut self, seed: u64, observation: &mut [f32]) -> Result<()>;
    fn step(&mut self, action: &[f32], observation: &mut [f32]) -> Result<StepResult>; // reward, failed
    fn terms(&self) -> (&'static [&'static str], &[f32]); // what the reward is made of
}

impl<E: Env> BatchEnv<E> {
    pub fn new(count: usize, seed: u64, make: impl Fn(usize) -> Result<E> + Sync) -> Result<Self>;
    pub fn step(&mut self, actions: &[f32], rows: Each<'_>) -> Result<()>;
    pub fn take_tally(&mut self) -> Tally; // episodes, failed, and averages of length, reward, terms
    pub fn take_troubles(&mut self) -> Vec<Trouble>; // where the physics broke, with the seed
}

/// One row for each environment.
pub struct Each<'a> {
    pub observations: &'a mut [f32], // after an attempt that ended, the first of the next one
    pub rewards: &'a mut [f32],
    pub failed: &'a mut [bool],
    pub timed_out: &'a mut [bool], // the time was up. What would have come after still counts
    pub last: &'a mut [f32],       // what was seen at the very end of the attempts that ended
}
```

What the robot can sense stands first in a row, and what only training can know stands behind it, such as the true speed. Each attempt's seed comes from the batch's seed, the environment's number and the attempt's number. The result has the same bits on 1, 3 or 4 threads.

## Chance (gym, arena.rs, randomize.rs)

```rust
/// A robot of links, where it is let loose, and what is left to chance.
pub struct Arena {
    pub step: Duration,   // of the physics, 4 ms
    pub period: Duration, // of the robot's loop, 20 ms
    pub randomizer: Randomizer,
    pub world: WorldSpec, // chunk 4's, so with hills, boxes and ice if you like
    pub robot: Dynamic,   // chunk 13's
}

/// Each is drawn evenly between two ends when an attempt begins.
pub struct Randomizer {
    pub friction: [f64; 2],
    pub mass: [f64; 2],     // times the usual, for each link by itself
    pub load: [f64; 2],     // kg on its back
    pub strength: [f64; 2], // times the usual, for each motor by itself. Its gains go along
    pub delay: [Duration; 2],
    pub push: Pushing, // how often, how long, and what speed it would give, m/s
}
```

Body, start, pushes, commands and noise each have random numbers of their own. Wider pushes then leave the bodies as they were, and two trainings can be compared.

`arena.open()` gives a `Rollout`, which is the robot, its ground and what each foot is doing. Your own task in Rust starts from there.

## The tasks (gym, task/)

```rust
pub enum Task { Pendulum(PendulumTask), CartPole(CartPoleTask), QuadrupedVelocity(Box<QuadrupedVelocity>) }

/// Walk as fast and turn as fast as asked.
pub struct QuadrupedVelocity {
    pub episode: Duration, // 20 s
    pub reach: f64,        // how far an action of 1 moves a joint from the stance, 0.25 rad
    pub fall: Gait,        // the same rule as in the gait measures
    pub commands: Commands, // how fast at most, how often not zero, and how long one lasts
    pub noise: SenseNoise,
    pub rewards: Rewards,  // sixteen things to pay or to charge for
    pub arena: Arena,
}
```

The rewards follow the Go1 task of MuJoCo Playground: walk and turn as asked, stay level and near the stance, swing the feet to 5 cm, and do not slide, jerk or waste power. The robot sees 45 numbers: its gyro, which way is up, its joints, what it last did, and what is asked. Another 69 are for training only. A task can be kept as a TOML file.

|  | Steps | Time to learn | After it |
| --- | --- | --- | --- |
| Pendulum | 1.2 million | 17 s | swings up and holds |
| Cart-pole | 1.6 million | 22 s | 200 of 200 fresh attempts last all 500 steps |
| Quadruped | 14.7 million | 28 min | no fall among the last 59 attempts of 20 s |

Those 28 minutes include other work on the same machine.

| Steps of 4 ms a second, flat floor | 1 thread | 4 threads |
| --- | --- | --- |
| Ours, f64 | 79,000 | 297,000 |
| MuJoCo 4.2.0 | 98,000 | 345,000 |

MuJoCo is a quarter quicker on one thread and a sixth on four, with the same robot, orders and step. The walking task with all its rewards makes 55,000 steps of the robot's loop a second on 4 threads, and 62,000 with f32.

## A trained policy (gym, policy.rs)

```rust
/// A small trained network. It holds the task it was trained on, robot and all, so that its file
/// is all that anyone needs to run it.
pub struct Policy { pub task: Task, pub mean: Vec<f32>, pub scale: Vec<f32>, pub layers: Vec<Layer> }

impl Policy {
    pub fn act(&self, seen: &[f32]) -> Result<Vec<f32>>;
    pub fn control<T: Float>(self: &Arc<Self>) -> Result<PolicyLoop<T>>; // a `ControlLoop`
    pub fn load(path: impl AsRef<Path>) -> Result<Self>; // safetensors
    pub fn save(&self, path: impl AsRef<Path>) -> Result<()>;
}
```

`PolicyLoop` finds which way is up from the IMU alone, with [chunk 6](06-other-filters.md)'s complementary filter. The network is a page of code without a library. It answers within 1.2 · 10⁻⁶ of PyTorch, with the same bits on every platform. Our quadruped's file is 222 kB.

## From Python, using it

```text
walk = gym.Task.quadruped_velocity(
    sim.Dynamic("quadruped.xml", leave_out=["own contact"], posture="stand", gains=(10.0, 0.3)),
    commands={"most": [0.8, 0.4, 1.0]},
    randomizer={"load": [0.0, 0.3]},
)
batch = gym.Batch(walk, 2048, seed=1)

# RSL-RL does the learning
runner = rsl_rl.OnPolicyRunner(rsl_rl.Envs(batch), rsl_rl.ppo(hidden=(256, 128, 64)), "runs/walk")
rsl_rl.keep_record(runner, "runs/walk/training.jsonl")
runner.learn(300, init_at_random_ep_len=True)
rsl_rl.policy(runner).save("quadruped.safetensors")

# the lab reads how it went, while it goes on too
training = lab.Training.load("runs/walk/training.jsonl")
plot(training.steps, training.scores["reward"])

# and the robot's own loop runs it
robot = sim.Lockstep(scenario, "dog", record="walk.tjlog")
verdict = robot.drive(policy.control())  # or any function of `senses` that gives joint targets
print(robot.gait.speed_error, robot.gait.fall)
```

A task can be written in NumPy too, over all robots at once. This one is told how low to crouch, and another method, `begin`, draws that:

```python
class Crouch(gym.ArrayTask):
    limit = 100

    def seen(self, robots):
        return np.hstack([robots.positions - robots.stance, robots.velocities, self.told])

    def reward(self, robots):
        off = (robots.height - self.told)[:, 0]
        return {"height": 0.02 * np.exp(-((off / 0.01) ** 2))}

    def failed(self, robots):
        return robots.height[:, 0] < 0.08

batch = gym.ArrayBatch(Crouch(), gym.Robots(quadruped, 512))  # goes into `Envs` like any other
```

The example script does all of this but the training, in 3 s. `train_quadruped.py` does the training.

## From Python, the bindings

Two things differ from the earlier patterns. The arrays hold f32, and a step hands its arrays over to NumPy without copying them.

```rust
fn step(&self, py: Python<'_>, actions: PyArrayLike2<'_, f32, AllowTypeChange>) -> PyResult<Step> {
    let mut rows = Rows::new(self.count, self.sizes);
    py.detach(|| self.pool.install(|| self.batch.lock().unwrap().step(&actions, rows.each())))
        .map_err(raise)?;
    // each `Vec` becomes the memory of its array
}
```

Every step gives new arrays, so what a learner keeps never changes under its hands. The lock is taken only after Python has been let go, because two threads could otherwise wait for one another for ever.

Settings of a task are plain dicts with the names of the TOML file. A wrong name is an error that lists the right ones.

## Questions the code raised

| \# | Question | In the sketch | The other way |
| --- | --- | --- | --- |
| E1 | How is a robot of links asked to walk? | A velocity in a script goes to its loop. It stands in the report and in the log as asked and not as an order. A run without a loop is an error. | Scripts call the loop directly. A script and a `Navigator` then steer it in two different ways. |
| E2 | Which format has a walk in MuJoCo, or a real robot's log? | The simulator's own, through `LogWriter`. This settles 0.7.0's question about the MuJoCo recording. | A format for each, and a converter. |
| E3 | What does the replay compare? | The joints, from the start to the end of the log. A real log does not know where the body was. | Short windows that each begin at the logged state. They tell more about long logs, and need the body's state from somewhere. |
| E4 | When can the ground or the weight change? | When a run begins. Only pushes and commands come from the script. The Walking view's controls then begin the run again. | As orders in the script too, so that a slider works while the robot walks. The log has to hold every change. |
| E5 | When has it fallen? | When it leans more than 1 rad or is down to half its height. The gym and the gait measures share the rule. | Only when it is upside down, as in Playground. A robot that lies on its side then goes on earning. |
| E6 | Who counts the time of an attempt? | The batch. A step says whether the attempt failed, and the batch adds whether the time was up. Attempts can then begin at different ages, and nothing that merely ran out of time is learnt as a failure. | The environment, and a step says whether the episode ended, as the design has it. |
| E7 | What comes back when an attempt ends? | The first view of the next attempt, and beside it the last one of the old, in `last`. RSL-RL 6 asks for both. | The next attempt begins one step later, as in Gymnasium 1. Every array then has rows that must not be learnt from. |
| E8 | Does the policy see its own speed? | No, because no sensor on the robot reads it. Training sees it. | Yes, with noise, as in Playground. The robot then needs leg odometry before it can walk. |
| E9 | How closely does the task copy Playground's? | The rewards and their weights, but not the rule for a fall, the speed that is seen, the reach, or how high a foot swings. With Playground's reach of 0.5 rad our small robot fell over at first. | Exactly, as the design proposes. A policy crosses over only if both sides agree, so the real quadruped's training code has the last word, and it was not seen here. |
| E10 | What if the physics breaks in one environment? | That attempt counts as failed, and is kept with its seed so that it can be looked at. | The whole batch stops with an error, perhaps after hours. |
| E11 | What runs the public policy, in the app and here? | A page of our own code, and a safetensors file that holds the task and the robot. The gym then depends on `thunderjaw-filters` and `safetensors`. | ONNX through tract, as on the real robot. It brings about a hundred crates, and its file does not say which robot it is for. The robot's own loop can go on using it. |
| E12 | Who writes the training's record? | The adapter, a line for each round, through RSL-RL's own callback. The lab reads it. | The gym. It knows nothing of rounds and losses. |
| E13 | Can a task be written without Rust? | Yes. `Robots` shows 16 kinds of numbers for every robot, and an `ArrayTask` makes a task of them. | Only in Rust, or as a dict of weights for the walking task. |
| E14 | Which number type does Python's gym compute in? | f64 as everywhere else, with f32 arrays. | f32, which is an eighth quicker. It would be the first place where Python's numbers differ from the rest. |

E6, E9 and E11 change something in the design. E2, E11 and E12 answer questions that it keeps for 0.7.0 and 0.8.0, and so does the adapter as an extra, `thunderjaw[rsl-rl]`, which needs RSL-RL 6.1 or later.

## What was checked

Everything here compiles and runs, and every earlier test and example still passes: 289 tests in Rust and 28 scripts in Python.

- **The gate of 0.8.0, on the sketch's quadruped:** asked for 0.3, 0.5 and 0.7 m/s it walks at 0.26, 0.45 and 0.64 in MuJoCo, for 10 s each and without a fall. Here it is 0.02, 0.04 and 0.06 m/s off.
- **Gymnasium:** our cart-pole's distance from theirs shrinks to a quarter when theirs takes steps a quarter as long.
- **Rewards:** standing still, falling and pushing, against the formulas worked out by hand.
- **Chance:** the same bits on every number of threads, other bits from another seed, and nothing else moves when one range changes.
- **The loop:** the same run in lockstep, step by step, from a log and from Python. An open-loop trot keeps 0.3 m/s to 0.016 m/s.
- **RSL-RL 6.1:** pendulum, cart-pole, quadruped and the NumPy task all learn through the adapter.
- **Errors:** wrong sizes, actions that are not numbers, a robot that is bolted down, unknown settings, files that are no policy. Nothing has moved after any of them.
- **Platforms:** the same bits on x86-64, on aarch64 in an emulator and on wasm32, for all three tasks and for a policy in its loop.

**Not checked.**

- The gate of 0.7.0. It needs the real quadruped's own loop and its policy, and both are private. Nothing was trained in MuJoCo here.
- A log from a real robot.
- The walk was trained once, from one seed. Other seeds may learn slower or not at all.
- More than 4 cores, a GPU for the learner, and training on hills.

**Changed in earlier chunks while writing this.**

- [Chunk 1](01-core-types.md): `Solid::extent` tells how far a solid reaches in a direction, and a `JointCommand` can be copied into another without new memory.
- [Chunk 2](02-simulator-world-and-robots.md): a world has `patches`, and a robot can tell how near its motors are to their limits, through `Robot::strain`.
- [Chunk 4](04-simulator-scenarios.md): a report also holds what was asked of a robot's loop, a log holds the patches, and there are three new checks. Older logs from these sketches cannot be read any more.
- [Chunk 8](08-lab.md): the lab has a second reader, for the record of a training.
- [Chunk 14](14-contact-and-actuators.md): a robot's settings have a `load`, and a `Motion` can begin again. A step took new memory for two matrices each time, and no longer does.

The source is in [`sketches/crates/thunderjaw-gym`](../../sketches/crates/thunderjaw-gym) and [`sketches/crates/thunderjaw-sim`](../../sketches/crates/thunderjaw-sim), with [`sketches/python/example_gym.py`](../../sketches/python/example_gym.py), [`sketches/python/check_gym.py`](../../sketches/python/check_gym.py), [`sketches/python/check_walk.py`](../../sketches/python/check_walk.py), [`sketches/python/train_quadruped.py`](../../sketches/python/train_quadruped.py) and [`sketches/python/race_gym.py`](../../sketches/python/race_gym.py).

**Added on 25 December.** `Lockstep::new` waits until it has heard the joints and the IMU once, because with sensor faults the first reading can be lost. `report()` hands over what the robot's other sensors said, for whatever else runs on it.
