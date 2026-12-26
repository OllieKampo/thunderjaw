"""The gym against Gymnasium, against itself on other numbers of threads, and against formulas."""

import numpy as np
from gymnasium.envs.classic_control import CartPoleEnv

from thunderjaw import gym, sim

MODEL = __file__.replace("python/check_gym.py", "crates/thunderjaw-dynamics/tests/models/quadruped.xml")
rng = np.random.default_rng(1)

# --- 1. the cart-pole moves as Gymnasium's does, if that one takes ever smaller steps
def apart(tau):
    batch, sides = gym.Batch(gym.Task.cart_pole(track=100.0, lean=1.5), 8, seed=1), np.random.default_rng(1)
    seen, theirs = batch.reset().astype(float), [CartPoleEnv() for _ in range(8)]
    for env, (place, lean, speed, turn) in zip(theirs, seen):
        env.reset()
        env.state, env.gravity, env.tau = np.array([place, speed, lean, turn]), 9.81, tau
        env.x_threshold, env.theta_threshold_radians = np.inf, np.inf
    for _ in range(20):
        push = sides.integers(0, 2, 8)
        ours = batch.step(2.0 * push[:, None] - 1).observations
        for env, side in zip(theirs, push):
            for _ in range(round(0.02 / tau)):
                env.step(side)
    return np.abs(ours[:, [0, 2, 1, 3]] - [env.state for env in theirs]).max()


wide, fine = apart(4e-4), apart(1e-4)
print(f"cart-pole: {wide:.1e} from Gymnasium after 0.4 s, and {fine:.1e} if that one takes steps a quarter as long")
assert fine < 2e-3 and 3.6 < wide / fine < 4.4

# --- 2. the pendulum pays what the formula says
batch = gym.Batch(gym.Task.pendulum(), 100, seed=2)
seen = batch.reset()
for _ in range(50):
    action = rng.uniform(-1.5, 1.5, (100, 1)).astype(np.float32)
    step = batch.step(action)
    angle, torque = np.arctan2(seen[:, 1], seen[:, 0]), 2 * np.clip(action[:, 0], -1, 1)
    np.testing.assert_allclose(step.rewards, -(angle**2 + 0.1 * seen[:, 2] ** 2 + 0.001 * torque**2), rtol=1e-4, atol=1e-5)
    seen = step.observations

# --- 3. a walking task gives the same numbers on one thread and on three, and other ones from another seed
robot = sim.Dynamic(MODEL, leave_out=["own contact"], posture="stand", gains=(10.0, 0.3))
task = gym.Task.quadruped_velocity(robot, commands={"hold": 0.5}, randomizer={"load": [0.0, 0.5]})
actions = rng.normal(0, 3, (60, 50, 12)).astype(np.float32)


def run(seed, threads):
    batch = gym.Batch(task, 50, seed=seed, threads=threads)
    first, steps = batch.reset(), [batch.step(action) for action in actions]
    return [first] + [part for s in steps for part in (s.observations, s.rewards, s.failed, s.timed_out)], batch.tally()


(one, tally), (three, _), (other, _) = run(1, 1), run(1, 3), run(2, 1)
assert all(np.array_equal(a, b) for a, b in zip(one, three)) and not np.array_equal(one[0], other[0])
print(f"wild actions end {tally.failed} of {tally.episodes} attempts early, after {tally.length:.0f} steps")
assert tally.failed > 0 and np.isclose(tally.reward, tally.reward) and set(tally.terms) >= {"speed", "slip", "air"}

# --- 4. arrays are given over, and not copied or shared
step = gym.Batch(task, 4).step(np.zeros((4, 12)))
again = step.observations
assert again.dtype == np.float32 and again.flags.c_contiguous and again is step.observations

# --- 5. settings: what is named changes, what is not stays, and what is not there says so
other = task.but(rewards={"speed": 2.0}, period=0.01, step=0.005, randomizer={"push": {"speed": [0, 0]}, "friction": [0.5, 0.5]})
text = other.to_toml()
assert gym.Task.from_toml(text) == other != task and "speed = [0.0, 0.0]" in text and "load = [0.0, 0.5]" in text
for wrong, says in [
    ({"rewards": {"sped": 1.0}}, "unknown field `sped`"),
    ({"randomizer": {"friction": [1.0, 0.5]}}, "friction"),
    ({"period": 0.003}, "whole number of steps"),
]:
    try:
        gym.Batch(task.but(**wrong), 1)
        raise AssertionError(f"{wrong} was taken")
    except ValueError as error:
        assert says in str(error), error

# --- 6. the bare robots: gravity, a push that shows, and the numbers a robot has
robots = gym.Robots(robot, 30, seed=4, randomizer={"push": {"every": [0.2, 0.2], "speed": [0.3, 0.3], "time": 0.1}})
stance = np.tile(robots.stance, (30, 1))
pushed = np.zeros(30)
for _ in range(100):
    robots.step(stance)
    pushed += np.linalg.norm(robots.push, axis=1) > 0
# 0.2 s of peace and then 0.1 s of pushing, in steps of 0.02 s
print(f"pushed for {pushed.mean() / 100:.2f} of the time")
assert abs(pushed.mean() / 100 - 1 / 3) < 0.04
up = 1 - 2 * (robots.rotation[:, 1] ** 2 + robots.rotation[:, 2] ** 2)
assert (up > 0.95).all() and robots.feet_down.min(axis=1).mean() > 0.5
before = robots.height.copy()
robots.reset([i % 2 == 0 for i in range(30)])
assert np.array_equal(robots.height[1::2], before[1::2]) and not np.array_equal(robots.height[::2], before[::2])
try:
    robots.wings
    raise AssertionError("a robot has wings")
except AttributeError as error:
    print("asked for wings:", error)
