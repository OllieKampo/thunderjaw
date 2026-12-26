"""Holds `thunderjaw.control` and the two plants against SciPy, Gymnasium and MuJoCo."""

import time

import gymnasium
import mujoco
import numpy as np
from scipy.linalg import solve_discrete_are
from scipy.signal import cont2discrete

from thunderjaw import sim
from thunderjaw.control import Following, Lqr, Pid, PurePursuit, Stanley, linear_around, linear_from_rates, price
from thunderjaw.core import Path, Transform3
from thunderjaw.planning import SpeedLimits

rng = np.random.default_rng(0)
G = 9.81  # as in thunderjaw.core

# --- 1. the best gain, against SciPy's Riccati solver
worst, spent = 0.0, [0.0, 0.0]
for _ in range(1000):
    n, m = rng.integers(1, 13), rng.integers(1, 4)
    a, b = rng.normal(size=(n, n)), rng.normal(size=(n, m))
    a *= rng.uniform(0.5, 1.3) / np.abs(np.linalg.eigvals(a)).max()
    q, r = np.diag(rng.uniform(0.1, 10, n)), np.diag(rng.uniform(0.1, 10, m))
    begin = time.perf_counter()
    ours = Lqr(a, b, q, r).gain
    middle = time.perf_counter()
    p = solve_discrete_are(a, b, q, r)
    theirs = np.linalg.solve(r + b.T @ p @ b, b.T @ p @ a)
    spent[0] += middle - begin
    spent[1] += time.perf_counter() - middle
    worst = max(worst, np.abs(ours - theirs).max() / max(1, np.abs(theirs).max()))
print(f"1000 gains agree with SciPy to {worst:.1e}, {spent[0] * 1000:.0f} us each against {spent[1] * 1000:.0f} us")
assert worst < 1e-8

# --- 2. a held push, against SciPy's zero-order hold
worst = 0.0
for _ in range(1000):
    n, m, dt = rng.integers(1, 9), rng.integers(1, 4), round(rng.uniform(0.001, 0.5), 9)  # whole ns, as ours are
    a, b = rng.normal(size=(n, n)) * 3, rng.normal(size=(n, m))
    ours = linear_from_rates(a, b, dt)
    theirs = cont2discrete((a, b, np.eye(n), np.zeros((n, m))), dt)[:2]
    worst = max(worst, *(np.abs(x - y).max() / max(1, np.abs(y).max()) for x, y in zip(ours, theirs)))
print(f"1000 models in steps agree with SciPy to {worst:.1e}")
assert worst < 1e-11

# --- 3. the equations, against Gymnasium's own
pole, rod = gymnasium.make("CartPole-v1").unwrapped, gymnasium.make("Pendulum-v1").unwrapped
pole.gravity, pole.kinematics_integrator = G, "euler"
rod.g = G
worst = [0.0, 0.0]
for _ in range(1000):
    state = rng.uniform([-1, -0.2, -2, -2], [1, 0.2, 2, 2])  # x, angle, and their speeds
    action = int(rng.integers(2))
    pole.reset()
    pole.state = state[[0, 2, 1, 3]]
    pole.steps_beyond_terminated = None
    pole.step(action)
    theirs = (np.array(pole.state)[[1, 3]] - state[2:]) / pole.tau
    ours = (sim.CartPole(max_force=10.0).after(state, 10.0 if action else -10.0, 1e-6) - state)[2:] / 1e-6
    worst[0] = max(worst[0], np.abs(ours - theirs).max())

    state, push = rng.uniform([-3, -4], [3, 4]), rng.uniform(-2, 2)
    rod.reset()
    rod.state = state
    rod.step(np.array([push]))
    theirs = (rod.state[1] - state[1]) / rod.dt
    ours = (sim.Pendulum().after(state, push, 1e-6)[1] - state[1]) / 1e-6
    worst[1] = max(worst[1], abs(ours - theirs))
print(f"accelerations agree with Gymnasium to {worst[0]:.1e} (cart-pole) and {worst[1]:.1e} (pendulum)")
assert max(worst) < 1e-3

# --- 4. five seconds of tumbling, against MuJoCo
XML = """<mujoco><option integrator="RK4" timestep="0.001" gravity="0 0 -9.81"/><worldbody>
<body><joint name="x" type="slide" axis="1 0 0" damping="{0}"/><inertial pos="0 0 0" mass="1.5" diaginertia="1 1 1"/>
<body><joint name="q" type="hinge" axis="0 1 0" damping="{1}"/>
<inertial pos="0 0 0.4" mass="0.3" diaginertia="0.016 0.016 1e-6"/></body></body></worldbody>
<actuator><motor joint="x"/></actuator></mujoco>"""
for friction in [(0.0, 0.0), (0.4, 0.02)]:
    model = mujoco.MjModel.from_xml_string(XML.format(*friction))
    data = mujoco.MjData(model)
    plant = sim.CartPole(cart=1.5, pole=0.3, length=0.8, cart_friction=friction[0], pole_friction=friction[1])
    state, worst = np.array([0.0, 0.3, 0.0, 0.0]), 0.0
    data.qpos[1] = 0.3
    for k in range(5000):
        if k % 200 == 0:
            push = rng.uniform(-10, 10)
        data.ctrl[0] = push
        mujoco.mj_step(model, data)
        state = plant.after(state, push, 0.001)
        worst = max(worst, np.abs(state[:2] - data.qpos).max())
    print(f"friction {friction}: apart from MuJoCo by {worst:.1e} at most, after {state[1] / 2 / np.pi:.1f} turns of the pole")
    assert worst < 1e-6

# --- 5. what goes wrong
def refused(what):
    try:
        what()
    except ValueError as error:
        print("  ValueError:", error)
    else:
        raise AssertionError("should have been refused")

path = Path([(0, 0), (1, 0), (2, 1)])
refused(lambda: Lqr([[1.1]], [[0.0]], [[1]], [[1]]))
refused(lambda: Lqr([[1.1]], [[1.0]], [[1]], [[0]]))
refused(lambda: Lqr(np.eye(2), [[1.0]], np.eye(2), [[1]]))
refused(lambda: Lqr(np.eye(2), [[0.0], [1.0]], np.eye(2), [[1]], angles=[64]))
refused(lambda: linear_around(lambda x, u: x[:1], [0, 0], [0]))
refused(lambda: Pid(1.0, limits=(1, -1)))
refused(lambda: Pid(1.0).step(None, 0.0, np.nan, 0.01))
refused(lambda: Pid(1.0).step(None, 0.0, 0.0, -0.01))
refused(lambda: Following(path))
refused(lambda: sim.Simulation(sim.World()).add_robot("rod", sim.Pendulum(), Transform3.identity(), joints=[0, 0]))

# --- 6. how long a step takes
way, pose = Following(SpeedLimits().along(path)), Transform3.identity()
pid, lqr = Pid(1.0, 1.0, 0.1), Lqr(np.eye(4) + np.eye(4, k=1) * 0.01, [[0], [0], [0], [0.01]], np.eye(4), price([1]))
memory, state = None, np.zeros(4)
for name, step in {
    "Pid.step": lambda: pid.step(memory, 0.0, 0.1, 0.01),
    "Lqr.push": lambda: lqr.push(state),
    "PurePursuit.step": lambda: PurePursuit().step(way, pose, 0.01),
    "Stanley.step": lambda: Stanley().step(way, pose, 0.01),
}.items():
    begin = time.perf_counter()
    for _ in range(100_000):
        step()
    print(f"{name:17} {(time.perf_counter() - begin) * 10:.2f} us")
