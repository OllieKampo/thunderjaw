# thunderjaw-gym

Release 0.8.0. It starts unpublished in 0.7.0, with the cart-pole and pendulum tasks. The gym turns the simulator into a set of training environments. It supplies the worlds, the rewards and the variation. The learning algorithm itself comes from the quadruped's RSL-RL training code, in Python.

**Decided (24 December 2026):** if the physics breaks in one environment, that attempt counts as failed and is kept with its seed, and the batch goes on. The gym runs a trained policy with a small network runner of its own, from a safetensors file that names its task and its robot. So the gym also depends on `thunderjaw-filters` and `safetensors`, and needs neither ONNX nor `tract`. The adapter writes the record of a training run, a line for each round, and the lab reads it. In Python a task can be written in NumPy, and the gym computes in f64 with f32 arrays.

## Modules

Each environment draws from its own generator, seeded from the batch seed and its index, so a batch gives the same result on any number of threads.

```text
env.rs           Env, Sizes, StepResult
batch.rs         BatchEnv: many environments stepped across a rayon pool; counts the time and resets
randomize.rs     Randomizer: mass, friction, motor strength, delay, pushes
arena.rs         one robot with its floor, motors and pushes, as a task sees it
robots.rs        Robots: the same numbers for a whole batch, for tasks written in NumPy
policy.rs        Policy: runs a small trained network from a safetensors file (0.8.0)
task/
├── cart_pole.rs
├── pendulum.rs
└── quadruped_velocity.rs   observations, actions, rewards, termination
```

The crate has no Python in it. `BatchEnv` is bound by the binding crate under `python/` and appears as `thunderjaw.gym`. The adapter for the quadruped's RSL-RL training code is plain Python in that package.

Decided (24 December 2026): environments, batches, tasks and the policy runner take the shape described on this page, and so do the lockstep loop and the gait measures in `thunderjaw-sim`. The adapter is the extra `thunderjaw[rsl-rl]`, which needs RSL-RL 6.1 or later and NumPy 2. The choices are on the dynamics and gym pages.

## Environment (`Env`, `StepResult`)

- **How it works.** `reset` starts an episode from a seed and writes the first observation. `step` takes an action, advances the simulation, and writes the next observation, a reward and whether the attempt failed. The batch counts the time, so attempts can begin at different ages and running out of time is not learnt as a failure (decided 24 December 2026).
- **Takes and gives.** Observations and actions are flat arrays of `f32`, written into buffers the caller owns, so stepping allocates nothing.

## Batched stepping (`BatchEnv`)

Many environments advanced together across CPU cores.

- **How it works.** Each environment owns its state and its own generator, seeded from the batch seed and its index. A `rayon` pool steps them in parallel, each writing into its own row of one shared array.
- **Why it repeats exactly.** No environment reads another's state or generator, so the result is the same on one thread or sixty-four.
- **Decided (24 December 2026).** An environment that ends resets itself within the same step, which is what batched training code expects. The last observation of the attempt that ended comes beside it.
- **Limits.** Environments run on CPU cores, as GPU physics is a non-goal. A simulator that steps its physics on a GPU, as MuJoCo Playground does, is faster at large batch sizes. Thunderjaw may therefore train more slowly there, and the 0.8.0 gate records the speed without setting a target.

## Randomisation (`Randomizer`)

Varies the physics so a policy cannot rely on any one value being right.

- **How it works.** At each reset, an environment draws its body mass, ground friction, motor strength and command delay from set ranges. During an episode it applies pushes at random times.
- **Why it matters.** A real robot never matches its model. A policy that has seen a spread of models treats the real one as one more sample.
- **Follows.** Tobin and others (2017); Peng and others, "Sim-to-real transfer of robotic control with dynamics randomization" (2018).

## Quadruped velocity task (`task/quadruped_velocity.rs`)

Three tasks are planned: walk at a commanded velocity, and cart-pole and pendulum tasks that need only the 0.4.0 plants and arrive in 0.7.0, before the gym is first published at 0.8.0 (gap G13; decided on 19 and 21 December 2026).

- **How it works.** The observation is what the robot can sense, the action is a set of joint position targets, the reward pays for matching the commanded velocity and charges for effort and jerky actions, and an episode ends on a fall or a time limit.
- **Decided (24 December 2026).** The rewards and their weights are those of MuJoCo Playground's Go1 task. Four things differ: the rule for a fall, how far a joint target may reach (0.25 rad), how high a foot swings, and the robot's own speed, which training sees and the policy does not, because no sensor on the robot reads it. The 0.8.0 gate sends a policy across in each direction, which works only if both simulators define the task the same way, so the quadruped's own training code has the last word where it differs.
- **Follows.** Rudin and others, "Learning to walk in minutes using massively parallel deep reinforcement learning" (2022), for the task's general shape.

## What the gym does not contain

The learning algorithm is PPO as implemented in RSL-RL. Thunderjaw provides the environments and an adapter, and trains nothing itself. Decided (19 December 2026): RSL-RL's PPO serves the 0.8.0 gate, and Thunderjaw writes its own PPO after 1.0.0, on a borrowed neural-network crate.

## Later

More robots and tasks, and Thunderjaw's own PPO, are deferred until after 1.0.0, as the milestones lists.
