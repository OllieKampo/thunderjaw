"""The policy that was trained here walks in MuJoCo too, and that walk becomes a log like any other."""

import tempfile
from pathlib import Path

import mujoco
import numpy as np

from thunderjaw import gym, sim
from thunderjaw.core import ImuSample, Transform3, VelocityCommand
from thunderjaw.dynamics import State

HERE = Path(__file__).parent
MODEL = HERE.parent / "crates/thunderjaw-dynamics/tests/models/quadruped.xml"
GAINS, PERIOD = (10.0, 0.3), 0.02
policy = gym.Policy.load(HERE / "policies/quadruped.safetensors")


def scenario(speed, seconds=10.0, friction=0.8, **changes):
    robot = sim.Dynamic(MODEL, leave_out=["own contact"], posture="stand", gains=GAINS, **changes)
    new = sim.Scenario(duration=seconds, seed=1)
    dog = new.add_robot("dog", robot, sim.At(z=-0.0139))
    dog.mount("joints", sim.JointEncoders(resolution=0.001, velocity_noise=0.05), hz=50)
    dog.mount("imu", sim.Imu(), hz=50)
    new.set_friction(friction)
    new.cue(1.0, "dog", VelocityCommand(speed))
    return new


def here(speed, **changes):
    robot = sim.Lockstep(scenario(speed, **changes), "dog")
    robot.drive(policy.control())
    return robot.gait


def there(speed, seconds=10.0, friction=0.8, log=None):
    """The same in MuJoCo, with the motors' drivers written out by hand."""
    floor = f'<option timestep="0.002"/><worldbody><geom type="plane" size="0 0 1" contype="1" conaffinity="1" friction="{friction}"/>'
    model = mujoco.MjModel.from_xml_string(MODEL.read_text().replace("<worldbody>", floor, 1))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    data.qpos[2] -= 0.0139
    stance, reach = data.qpos[7:].copy(), 0.25
    last, places = np.zeros(12), []
    for i in range(round(seconds / PERIOD)):
        turn = data.xmat[1].reshape(3, 3)
        asked = VelocityCommand(speed if i * PERIOD >= 1.0 else 0.0)
        # What the robot sees: its gyro, which way is up, its joints, what it last did, and what is asked.
        seen = [data.qvel[3:6], turn[2], data.qpos[7:] - stance, data.qvel[6:], last, [asked.forward, 0, 0]]
        last = policy.act(np.concatenate(seen)[None])[0]
        goal = stance + reach * last
        for _ in range(10):
            data.ctrl[:] = GAINS[0] * (goal - data.qpos[7:]) - GAINS[1] * data.qvel[6:]
            mujoco.mj_step(model, data)
        places.append([*data.qpos[:3], turn[2, 2]])
        if log:
            matrix = np.eye(4)
            matrix[:3, :3], matrix[:3, 3] = data.xmat[1].reshape(3, 3), data.qpos[:3]
            state = State(Transform3.from_matrix(matrix), data.qpos[7:], data.qvel[6:], linear=matrix[:3, :3].T @ data.qvel[:3], angular=data.qvel[3:6])
            log.step((i + 1) * PERIOD, state, imu=ImuSample(data.qvel[3:6], [0, 0, 9.81]), command=asked, targets=goal)
    places = np.array(places)
    ahead = np.linalg.norm(np.diff(places[100:, :2], axis=0), axis=1).sum() / (seconds - 2.02)
    return ahead, places[:, 3].min(), places[-1]


# --- 1. the gate of 0.8.0: half a metre a second in MuJoCo, and here
for speed in (0.0, 0.3, 0.5, 0.7):
    gait, (ahead, up, _) = here(speed), there(speed)
    print(f"asked {speed} m/s. here: off by {gait.speed_error:.3f}, busiest motor {gait.at_torque.max():.0%}. MuJoCo: goes {ahead:.3f}, up {up:.2f} at least")
    assert gait.fall is None and gait.speed_error < 0.1 and up > 0.98 and abs(ahead - speed) < 0.08
for friction in (0.4, 1.0):
    gait, (ahead, up, _) = here(0.5, friction=friction), there(0.5, friction=friction)
    print(f"friction {friction}. here: off by {gait.speed_error:.3f}. MuJoCo: goes {ahead:.3f}")
    assert gait.fall is None and gait.speed_error < 0.1 and up > 0.98 and abs(ahead - 0.5) < 0.08

# --- 2. a walk in MuJoCo, kept as a log, played back, and its orders given to our robot
with tempfile.TemporaryDirectory() as folder:
    path = Path(folder) / "mujoco.tjlog"
    with sim.LogWriter(path, scenario(0.5, seconds=4.0), "dog") as log:
        _, _, last = there(0.5, seconds=4.0, log=log)
    times, track = sim.Replay(path).track("dog")
    assert len(times) == 200 and np.allclose(track[-1], last[:3], atol=1e-9)
    moments = sim.RobotLog.load(path, "dog")
    ours = moments.again(sim.Lockstep(scenario(0.5, seconds=4.0), "dog"))
    softer = moments.again(sim.Lockstep(scenario(0.5, seconds=4.0, load=0.5, load_at=[0, 0, 0.04]), "dog"))
    print(f"MuJoCo's orders on our robot: joints {ours.positions.max():.3f} rad off, and with half a kilogram on it {softer.positions.max():.3f}")
    assert ours.positions.max() < 0.03 < softer.positions.max()
