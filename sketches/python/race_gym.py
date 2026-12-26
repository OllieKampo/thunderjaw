"""How many steps a second, ours and MuJoCo's: the same robot, the same orders, on 1 and on 4 threads."""

import re
import time
from pathlib import Path

import mujoco
import numpy as np
from mujoco import rollout

from thunderjaw import gym, sim

MODEL = Path(__file__).parents[1] / "crates/thunderjaw-dynamics/tests/models/quadruped.xml"
ROBOTS, SECONDS, SAME = 1024, 4, [1, 1]
actions = 0.25 * np.random.default_rng(0).normal(0, 1, (25, ROBOTS, 12))

quadruped = sim.Dynamic(MODEL, leave_out=["own contact"], posture="stand", gains=(10.0, 0.3))
nothing = {"push": {"speed": [0, 0]}, "friction": [0.8, 0.8], "mass": SAME, "strength": SAME, "delay": [0, 0]}
for threads in (1, 4):
    robots = gym.Robots(quadruped, ROBOTS, seed=1, threads=threads, randomizer=nothing)
    start, count = time.perf_counter(), 0
    while (took := time.perf_counter() - start) < SECONDS:
        for action in actions:
            robots.step(robots.stance + action)
        count += len(actions) * ROBOTS
    print(f"ours, {threads} threads: {5 * count / took:,.0f} steps of 4 ms a second")

# The same gains and limits as position servos, and the integrator that MuJoCo advises for them.
xml = MODEL.read_text()
servos = "".join(f'<position joint="{joint}" kp="10" kv="0.3" forcerange="-3 3"/>' for joint in re.findall(r'<motor joint="([^"]+)"', xml))
xml = re.sub(r"<actuator>.*</actuator>", f"<actuator>{servos}</actuator>", xml, flags=re.S)
floor = '<option timestep="0.004" integrator="implicitfast"/><worldbody><geom type="plane" size="0 0 1" contype="1" conaffinity="1" friction="0.8"/>'
model = mujoco.MjModel.from_xml_string(xml.replace("<worldbody>", floor, 1))
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, 0)
stance = data.qpos[7:].copy()
data.qpos[2] -= 0.0139
whole = mujoco.mjtState.mjSTATE_FULLPHYSICS
first = np.zeros(mujoco.mj_stateSize(model, whole))
mujoco.mj_getState(model, data, first, whole)
control = np.repeat((stance + actions).transpose(1, 0, 2), 5, axis=1)
for threads in (1, 4):
    scratch, state = [mujoco.MjData(model) for _ in range(threads)], np.tile(first, (ROBOTS, 1))
    with rollout.Rollout(nthread=threads) as many:
        start, count = time.perf_counter(), 0
        while (took := time.perf_counter() - start) < SECONDS:
            states, _ = many.rollout(model, scratch, state, control)
            state = states[:, -1]
            count += control.shape[0] * control.shape[1]
    print(f"MuJoCo {mujoco.__version__}, {threads} threads: {count / took:,.0f} steps of 4 ms a second")
