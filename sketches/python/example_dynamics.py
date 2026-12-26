"""A quadruped from a file and an arm built by hand, in empty space: thrown, held still, and shaken."""

from pathlib import Path

import numpy as np

from thunderjaw import sim
from thunderjaw.core import Transform3
from thunderjaw.dynamics import ArticulatedBody, Inertia, Push, State, load_mjcf

MODEL = Path(__file__).parent.parent / "crates/thunderjaw-dynamics/tests/models/quadruped.xml"

# --- 1. what a file asks for and cannot have is said, all of it at once
try:
    load_mjcf(MODEL)
except ValueError as error:
    print(error, end="\n\n")
walker = load_mjcf(MODEL, leave_out=["own contact"])
body, stand = walker.body, walker.postures["stand"]
print(body, "\njoints:", ", ".join(body.joints[:3]), "...")

# --- 2. one state, and all that follows from it
now = body.look(stand)
print("a foot is at", now.pose("FL foot").translation.round(3), "and the centre of mass at", now.center_of_mass.round(3))
weight = body.mass * 9.81
feet = {leg: now.pose(f"{leg} foot").translation[0] for leg in ("FL", "FR", "RL", "RR")}
front = (now.center_of_mass[0] - feet["RL"]) / (feet["FL"] - feet["RL"])  # the share that the front legs carry
floor = [Push(f"{leg} foot", (0, 0, weight / 2 * (front if leg[0] == "F" else 1 - front))) for leg in feet]  # as if it stood
left_over, torques = now.inverse_dynamics(pushes=floor)
print("standing takes", torques[:3].round(3), "N·m at a front leg and", torques[6:9].round(3), "at a rear one")
assert abs(left_over).max() < 1e-12  # and nothing is wanting at the trunk

# --- 3. thrown into the air with a spin
state = State(stand.pose, stand.positions, linear=(1.0, 0.0, 3.0), angular=(0.0, 2.0, 0.0))
before = body.look(state)
state = body.step(state, dt=0.001, steps=600)
after = body.look(state)
print(f"after 0.6 s it is {after.center_of_mass[0]:.3f} m further and its spin is off by", abs(after.momentum - before.momentum)[3:].max().round(5))

# --- 4. an arm of two links, built here, with a pull on its hand
arm = ArticulatedBody("table")
rod = Inertia.capsule(1.0, 0.03, 0.4).at(Transform3.from_translation(0, 0, 0.2))
arm.add("upper", rod, axis=(0, 1, 0), at=Transform3.from_translation(0, 0, 0.1), damping=0.1)
arm.add("lower", rod, axis=(0, 1, 0), onto="upper", at=Transform3.from_translation(0, 0, 0.4), damping=0.1)
arm.weld("hand", Inertia.box(0.2, (0.1, 0.1, 0.05)), onto="lower", at=Transform3.from_translation(0, 0, 0.45))
bent = State(Transform3.identity(), [0.6, 0.9])
pull = Push("hand", (0, 0, -5.0))
_, hold = arm.look(bent).inverse_dynamics(pushes=[pull])
print(arm, "holds 5 N with", hold.round(3), "N·m")
still = arm.step(bent, hold, dt=0.001, steps=500, pushes=[pull])
assert np.allclose(still.positions, bent.positions, atol=1e-9)

# --- 5. every number of a robot can be another in the next one, as training wants
heavy = load_mjcf(MODEL, leave_out=["own contact"]).body
heavy.set_inertia("trunk", heavy.inertia("trunk") * 1.2)
for joint in heavy.joints:
    heavy.set_joint(joint, damping=0.1)
print(f"{body.mass:.2f} kg became {heavy.mass:.2f} kg")

# --- 6. and in a simulation, with sensors on it
simulation = sim.Simulation(sim.World(), step=0.001)
robot = simulation.add_robot("walker", sim.Dynamic(MODEL, leave_out=["own contact"], posture="stand"), Transform3.from_translation(0, 0, 2))
encoders = robot.mount("encoders", sim.JointEncoders(resolution=0.001, velocity_noise=0.01), hz=500)
seen = []
for i in range(300):
    joints = robot.joints
    robot.push(-20.0 * (joints.positions - stand.positions) - 0.5 * joints.velocities)
    seen = [reading.value for reading in simulation.step().readings_of(encoders)] or seen
print(f"after 0.3 s it has fallen to {robot.pose.translation[2]:.3f} m, and its encoder has the first knee at {seen[-1].positions[2]:.3f} rad")
