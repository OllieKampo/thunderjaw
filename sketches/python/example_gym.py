"""Worlds to learn in: a batch, a task written in NumPy, and a trained policy on a robot."""

import tempfile
from pathlib import Path

import numpy as np

from thunderjaw import gym, sim
from thunderjaw.core import VelocityCommand

HERE = Path(__file__).parent
MODEL = HERE.parent / "crates/thunderjaw-dynamics/tests/models/quadruped.xml"

# --- 1. many cart-poles at once, and a controller that anyone could write
task = gym.Task.cart_pole(track=1.5)
batch = gym.Batch(task, 500, seed=1)
seen = batch.reset()  # a row of f32 for each cart-pole
for _ in range(batch.limit):
    push = seen @ np.array([[0.3], [6.0], [0.4], [1.0]], np.float32)
    step = batch.step(push)
    seen = step.observations
tally = batch.tally()
print(f"{tally.episodes} attempts, {tally.failed} failed, {tally.length:.0f} steps each on average")
assert tally.failed == 0 and tally.reward == batch.limit


# --- 2. a task of your own, over whole arrays: crouch as low as you are told, on ground of any grip
class Crouch(gym.ArrayTask):
    limit = 100  # steps of 20 ms

    def begin(self, robots, which):
        if not hasattr(self, "told"):
            self.draws, self.told = np.random.default_rng(3), np.zeros((len(robots), 1), np.float32)
        self.told[which] = self.draws.uniform(0.12, 0.18, (which.sum(), 1))

    def seen(self, robots):
        return np.hstack([robots.positions - robots.stance, robots.velocities, self.told])

    def hidden(self, robots):
        return np.hstack([robots.height, robots.friction])

    def reward(self, robots):
        off = (robots.height - self.told)[:, 0]
        return {"height": 0.02 * np.exp(-((off / 0.01) ** 2)), "effort": -1e-4 * np.abs(robots.torques).sum(axis=1)}

    def failed(self, robots):
        return robots.height[:, 0] < 0.08


quadruped = sim.Dynamic(MODEL, leave_out=["own contact"], posture="stand", gains=(10.0, 0.3))
robots = gym.Robots(quadruped, 200, seed=2, randomizer={"friction": [0.3, 0.9], "push": {"speed": [0, 0]}})
print("a robot shows", ", ".join(f"{name} ({size})" for name, size in robots.names))
crouch = gym.ArrayBatch(Crouch(), robots)


def earned(bend):
    """What an attempt brings if thighs and knees bend by this many radians for every metre to go down."""
    seen = crouch.reset()
    for _ in range(crouch.limit):
        down = 0.19 - seen[:, 24:25]
        seen = crouch.step(np.tile([0.0, bend, -2 * bend], 4) * down / 0.5).observations
    return crouch.tally().reward


print(f"standing brings {earned(0.0):.2f}, and bending the knees {earned(4.2):.2f}, of at most 2")
assert earned(4.2) > 3 * earned(0.0)

# --- 3. the network that `train_quadruped.py` made, in the robot's own loop
policy = gym.Policy.load(HERE / "policies/quadruped.safetensors")


def walk(name, **changes):
    robot = sim.Dynamic(MODEL, leave_out=["own contact"], posture="stand", gains=(10.0, 0.3), **changes)
    scenario = sim.Scenario(duration=8.0, seed=1)
    dog = scenario.add_robot("dog", robot, sim.At(z=-0.013))
    dog.mount("joints", sim.JointEncoders(resolution=0.001, velocity_noise=0.05), hz=50)
    dog.mount("imu", sim.Imu(), hz=50)
    scenario.cue(1.0, "dog", VelocityCommand(0.5))
    scenario.expect("keeps its speed", sim.speed_error("dog"), at_most=0.15)
    scenario.expect("stays up", sim.fallen("dog"), at_most=0, when="always")
    scenario.expect("motors have room", sim.at_limit("dog"), at_most=0.25)
    return scenario


with tempfile.TemporaryDirectory() as folder:
    log = Path(folder) / "walk.tjlog"
    robot = sim.Lockstep(walk("plain"), "dog", record=log)
    verdict = robot.drive(policy.control())
    print(verdict, robot.gait, sep="")
    assert verdict

    # The same orders on a robot that is not quite the same one.
    moments = sim.RobotLog.load(log, "dog")
    for name, changes in {"the same robot": {}, "300 g on its back": {"load": 0.3, "load_at": [0, 0, 0.04]}}.items():
        apart = moments.again(sim.Lockstep(walk(name, **changes), "dog"))
        print(f"{name}: joints {np.abs(apart.positions).max():.4f} rad from the log")

# --- 4. what gets in its way
for name, change in {
    "ice": lambda s: s.add_patch([1.8, 0.0], [1.0, 3.0], friction=0.15),
    "a push": lambda s: s.shove(4.0, "dog", [0, 12.0, 0], 0.1),
    "bumps": lambda s: s.set_terrain(0.008 * np.random.default_rng(1).random((41, 61)), cell=0.1, corner=[0.3, -2.0]),
}.items():
    scenario = walk(name)
    change(scenario)
    robot = sim.Lockstep(scenario, "dog")
    robot.drive(policy.control())
    print(f"{name}: {robot.gait}")
    assert robot.gait.fall is None

# --- 5. a loop of your own, in Python: it only has to turn senses into targets
still = sim.Lockstep(walk("still"), "dog")
hold = still.senses.joints.positions
print("a loop that does nothing:", still.drive(lambda senses: hold))
