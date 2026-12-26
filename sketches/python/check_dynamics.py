"""The same model and the same inputs in MuJoCo and here. `--write` keeps MuJoCo's runs for the Rust test."""

import sys
import time
from pathlib import Path

import mujoco
import numpy as np

from thunderjaw import sim
from thunderjaw.core import Transform3
from thunderjaw.dynamics import ArticulatedBody, Inertia, Machine, Motion, Push, Soft, State, load_mjcf

MODELS = Path(__file__).parent.parent / "crates/thunderjaw-dynamics/tests"
LEAVE_OUT = ["own contact"]
MS = 0.001
assert mujoco.__version__ == "4.2.0", "the runs that are kept are from this version"


def reference(path):
    """Its own Euler with joint damping taken implicitly, which is what it does if nothing else is said."""
    model = mujoco.MjModel.from_xml_path(str(path))
    model.opt.integrator, model.opt.timestep = mujoco.mjtIntegrator.mjINT_EULER, MS
    for off in ("CONTACT", "LIMIT", "ACTUATION"):
        model.opt.disableflags |= getattr(mujoco.mjtDisableBit, f"mjDSBL_{off}").value
    return model, mujoco.MjData(model)


def places(state):
    turn = np.zeros(4)
    mujoco.mju_mat2Quat(turn, state.pose.matrix[:3, :3].ravel())
    return np.array([*state.pose.translation, *turn, *state.positions])


def give(data, state):
    data.qpos[:] = places(state)
    data.qvel[:] = [*(state.pose.matrix[:3, :3] @ state.linear), *state.angular, *state.velocities]


def off(ours, theirs):
    return np.abs(np.asarray(ours) - theirs).max() / max(np.abs(theirs).max(), 1e-9)


walker = load_mjcf(MODELS / "models/quadruped.xml", leave_out=LEAVE_OUT)
body = walker.body
model, data = reference(MODELS / "models/quadruped.xml")
rng = np.random.default_rng(1)

# --- 1. in 100 states: masses, places, Jacobians, energies and accelerations, with a push on a foot
worst = dict.fromkeys(["mass matrix", "acceleration", "energy", "place", "jacobian", "centre of mass"], 0.0)
full = np.zeros((model.nv, model.nv))
for _ in range(100):
    quaternion, turn = rng.normal(size=4), np.zeros(9)
    mujoco.mju_quat2Mat(turn, quaternion / np.linalg.norm(quaternion))
    pose = Transform3.from_matrix(np.block([[turn.reshape(3, 3), rng.normal(size=(3, 1))], [np.zeros((1, 3)), np.ones((1, 1))]]))
    state = State(pose, rng.normal(size=12), rng.normal(size=12) * 5, linear=rng.normal(size=3), angular=rng.normal(size=3) * 3)
    torques, force = rng.normal(size=12), rng.normal(size=3) * 10
    give(data, state)
    data.qfrc_applied[6:] = torques
    foot = model.geom("RR foot").id
    mujoco.mj_kinematics(model, data)
    data.xfrc_applied[:] = 0
    shin = model.geom_bodyid[foot]
    mujoco.mj_comPos(model, data)
    data.xfrc_applied[shin] = [*force, *np.cross(data.geom_xpos[foot] - data.xipos[shin], force)]
    mujoco.mj_forward(model, data)
    mujoco.mj_fullM(model, data, full)
    now, turn = body.look(state), pose.matrix[:3, :3]
    base, joints = now.forward_dynamics(torques, pushes=[Push("RR foot", force)])
    # MuJoCo has the base's straight part along the world's axes, and we along the base's.
    ours_to_theirs = np.eye(18)
    ours_to_theirs[:3, :3] = turn.T
    straight = turn @ (base[:3] + np.cross(state.angular, state.linear))
    jacobian = np.zeros((6, model.nv))
    mujoco.mj_jacGeom(model, data, jacobian[:3], jacobian[3:], foot)
    mujoco.mj_energyVel(model, data)
    mujoco.mj_energyPos(model, data)
    for name, ours, theirs in [
        ("mass matrix", ours_to_theirs.T @ now.mass_matrix() @ ours_to_theirs, full),
        ("acceleration", [*straight, *base[3:], *joints], data.qacc),
        ("energy", [now.kinetic_energy, now.potential_energy], data.energy[::-1]),
        ("place", now.pose("RR foot").translation, data.geom_xpos[foot]),
        ("jacobian", now.jacobian("RR foot") @ ours_to_theirs, jacobian),
        ("centre of mass", now.center_of_mass, data.subtree_com[1]),
    ]:
        worst[name] = max(worst[name], off(ours, theirs))
print("100 states, largest difference relative to MuJoCo:", ", ".join(f"{name} {value:.0e}" for name, value in worst.items()))
assert max(worst.values()) < 1e-11

# --- 2. whole runs of a second: free fall, a joint swing with damping and rotor inertia, and a tumble
stand, tumble = walker.postures["stand"], np.array([*[0.3, -0.5, 0.8] * 4])
runs = {
    "free fall": (State(stand.pose, stand.positions, linear=(0.5, 0, 1), angular=(0.3, 1.0, -0.5)), lambda t: np.zeros(12)),
    "joint swing": (stand, lambda t: 0.4 * np.sin(2 * np.pi * (1 + np.arange(12) / 6) * t)),
    "tumble": (State(stand.pose, tumble, tumble * 10, linear=(1, 2, 3), angular=(4, -5, 6)), lambda t: np.zeros(12)),
}
for name, (state, torques) in runs.items():
    give(data, state)
    data.xfrc_applied[:] = 0
    kept, largest = [], 0.0
    for i in range(1000):
        now = torques(i * MS)
        data.qfrc_applied[6:] = now
        mujoco.mj_step(model, data)
        state = body.step(state, now, dt=MS)
        theirs = data.qpos.copy()
        if theirs[3:7] @ places(state)[3:7] < 0:
            theirs[3:7] *= -1
        largest = max(largest, np.abs(places(state) - theirs).max())
        if i % 50 == 49:
            kept.append(theirs)
    print(f"{name}: at most {largest:.0e} m or rad apart in 1,000 steps")
    assert largest < 1e-9
    if "--write" in sys.argv:
        path = MODELS / "reference" / f"{name.replace(' ', '_')}.txt"
        path.parent.mkdir(exist_ok=True)
        path.write_text(f"# MuJoCo {mujoco.__version__}, Euler, 1 ms, every 50 steps: qpos\n" + "\n".join(" ".join(map(repr, row.tolist())) for row in kept) + "\n")

# --- 3. a pendulum of our own making, against one of theirs
rod = Inertia.capsule(0.7, 0.02, 0.5).at(Transform3.from_translation(0, 0, -0.25))
pendulum = ArticulatedBody("ceiling")
pendulum.add("rod", rod, axis=(1, 0, 0), damping=0.01, rotor_inertia=0.001)
theirs = mujoco.MjModel.from_xml_string("""<mujoco><option timestep="0.001"><flag contact="disable"/></option><worldbody><body>
  <joint axis="1 0 0" damping="0.01" armature="0.001"/><geom type="capsule" size="0.02 0.25" pos="0 0 -0.25" mass="0.7"/></body></worldbody></mujoco>""")
swing, state = mujoco.MjData(theirs), State(Transform3.identity(), [2.5])
swing.qpos[0] = 2.5
largest = 0.0
for _ in range(5000):
    mujoco.mj_step(theirs, swing)
    state = pendulum.step(state, dt=MS)
    largest = max(largest, abs(state.positions[0] - swing.qpos[0]))
print(f"pendulum: at most {largest:.0e} rad apart in 5 s")
assert largest < 1e-9

# --- 4. what a second of this robot costs in each
give(data, stand)
data.qfrc_applied[:] = 0
begin = time.perf_counter()
for _ in range(20_000):
    mujoco.mj_step(model, data)
loop = time.perf_counter() - begin
begin = time.perf_counter()
for _ in range(20_000):
    mujoco.mj_getTotalmass(model)
loop -= time.perf_counter() - begin
begin = time.perf_counter()
body.step(stand, dt=MS, steps=20_000)
print(f"a step takes {loop / 20_000 * 1e6:.1f} µs in MuJoCo with contact off, and {(time.perf_counter() - begin) / 20_000 * 1e6:.1f} µs here")

# --- 4. the same robot on a floor, with soft contact: it lands, slides, falls and lies on its parts
spec = mujoco.MjSpec.from_file(str(MODELS / "models/quadruped.xml"))
spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 1], contype=1, conaffinity=1)
model = spec.compile()
model.geom_conaffinity[1:] = 0  # the floor comes first, and the robot does not meet itself
# MuJoCo works out contact without the joints' damping and adds it later, and we do both at once.
model.geom_friction[:, 0], model.dof_damping[:], model.dof_frictionloss[6:] = 0.6, 0, 0.05
model.opt.timestep, model.opt.cone = MS, mujoco.mjtCone.mjCONE_ELLIPTIC
model.opt.tolerance, model.opt.iterations, model.opt.ls_iterations, model.opt.ls_tolerance = 0, 500, 200, 1e-12
data = mujoco.MjData(model)
for joint in body.joints:
    body.set_joint(joint, damping=0, friction=0.05)
machine = Machine(body, walker.motors, contact=Soft(rounds=100_000, tolerance=1e-14))
world = sim.World()
world.friction = 0.6
low = Transform3.from_translation(0, 0, stand.pose.translation[2] - 0.029)
motion = Motion(State(low, stand.positions, linear=(0.3, 0, 0)))
give(data, motion.state)
kept, largest, most = [], 0.0, 0
for i in range(400):
    torques = 0.6 * np.sin(0.02 * i + np.arange(12))
    data.ctrl[:] = torques
    mujoco.mj_step(model, data)
    motion = machine.step(motion, torques=torques, dt=MS, world=world)
    largest, most = max(largest, np.abs(places(motion.state) - data.qpos).max()), max(most, data.ncon)
    if i % 20 == 19:
        kept.append(data.qpos.copy())
print(f"stumble: at most {largest:.0e} m or rad apart in 400 steps, with up to {most} contacts at once")
assert largest < 1e-7
if "--write" in sys.argv:
    path = MODELS / "reference/stumble.txt"
    path.write_text(f"# MuJoCo {mujoco.__version__}, Euler, 1 ms, elliptic cones, every 20 steps: qpos\n" + "\n".join(" ".join(map(repr, row.tolist())) for row in kept) + "\n")
