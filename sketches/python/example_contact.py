"""The quadruped on the ground: it stands, reaches, trots over bumps, is pushed, and tells where it walked."""

from pathlib import Path

import numpy as np

from thunderjaw import sim
from thunderjaw.core import Shape, Transform3
from thunderjaw.dynamics import LegOdometry, Machine, Motion, Motor, Reach, State, load_mjcf
from thunderjaw.nav import PoseFusion

MODEL = Path(__file__).parent.parent / "crates/thunderjaw-dynamics/tests/models/quadruped.xml"
DT = 0.002

# --- 1. a body with motors, dropped on a flat floor
walker = load_mjcf(MODEL, leave_out=["own contact"])
body, stand = walker.body, walker.postures["stand"]
machine = Machine(body, Motor((60.0, 0.5), peak=5.0))  # N·m/rad and N·m per rad/s, and N·m at most
motion = machine.step(Motion(stand), stand.positions, dt=DT, steps=1000)
for touch in motion.contacts:
    print(f"{body.parts[touch.part]} is pushed up with {touch.force[2]:.2f} N")
assert np.isclose(sum(touch.force[2] for touch in motion.contacts), body.mass * 9.81)

# --- 2. where the joints have to be for the feet to be somewhere
legs = body.feet
level = State(Transform3.identity(), stand.positions)
rest = {leg: body.look(level).pose(leg).translation for leg in legs}
crouch = Reach().solve(body, level, {leg: place + [0, 0, 0.04] for leg, place in rest.items()})
print(f"4 cm lower takes {crouch.positions[:3].round(2)} rad in the front left leg, found in {crouch.rounds} rounds")
far = Reach().solve(body, level, {"FL foot": (1.0, 0.0, 0.0)})
print(f"a metre ahead is out of reach by {far.off:.2f} m")
assert crouch.done and not far.done


def trot(seconds, turn, speed=0.3, period=0.36):
    """Two feet across from one another swing while the other two push back."""
    goals = {}
    for leg, place in rest.items():
        phase = (seconds / period + (0.0 if leg in ("FL foot", "RR foot") else 0.5)) % 1 * 2
        along, up = (0.5 - phase, 0.0) if phase < 1 else (phase - 1.5, 0.03 * np.sin((phase - 1) * np.pi))
        step = np.array([speed - turn * place[1], turn * place[0], 0.0]) * min(seconds, 1.0) * period / 2
        goals[leg] = place + step * along + [0.0, 0.0, up]
    return Reach().solve(body, level, goals).positions


# --- 3. a world with bumps and a box, and a robot that trots into the box
world = sim.World()
y, x = np.mgrid[0:4:0.05, 0:6:0.05]
bumps = 0.005 * (2 + np.sin(9 * x + 2 * y) + np.sin(7 * y - 4 * x))  # up to 2 cm
world.set_terrain(bumps, cell=0.05, corner=(0.3, -2.0))
world.add(Shape.box((0.3, 3.0, 0.5)), Transform3.from_translation(1.6, 0, 0.2))
simulation = sim.Simulation(world, step=DT, seed=1)
robot = simulation.add_robot("walker", machine, stand.pose, joints=list(stand.positions))
knees = robot.mount("knees", sim.JointEncoders(resolution=0.001, velocity_noise=0.02), hz=250)
feet = robot.mount("feet", sim.FootSwitches(threshold=3.0), hz=250)
imu = robot.mount("imu", sim.Imu(), hz=250)
gps = robot.mount("gps", sim.Gps(), hz=5)

fusion, odometry = PoseFusion.inertial(), LegOdometry()
walked, known, gyro, hits, off = odometry.start(stand.pose), None, np.zeros(3), [], []
for i in range(4500):
    if i >= 1000:  # it sinks into its knees first, and then the filter wants it to stand still
        ahead = fusion.at(known, simulation.time).pose.matrix[:3, 0]
        heading = np.arctan2(ahead[1], ahead[0])
        robot.hold(list(trot((i - 1000) * DT, turn=-1.5 * heading)))
    report = simulation.step()
    hits += report.collisions
    for reading in report.readings_of(gps):
        if known:
            fusion.hear(known, reading)
        elif i > 500:
            known = fusion.start(reading, heading=0.0, deviation=0.05)
    for reading in report.readings_of(imu):
        gyro = reading.value.angular_velocity
        if known:
            fusion.hear(known, reading)
    for joints, down in zip(report.readings_of(knees), report.readings_of(feet)):
        moved = odometry.step(body, walked, joints.value, down.value, gyro, dt=1 / 250)
        if known:
            fusion.hear(known, type(joints)(joints.time, moved))
    if i > 2000:
        guess = fusion.at(known, simulation.time)
        off.append(guess.twist[:3] - robot.pose.matrix[:3, :3].T @ robot.velocity)
print(f"it walked to {robot.pose.translation.round(2)}, and touched the box after {hits[0].time:.2f} s")
print(f"its legs, IMU and GPS know its speed to {np.sqrt(np.square(off).sum(1).mean()) * 100:.1f} cm/s")
assert robot.pose.translation[0] < 1.45

# --- 4. the same in a scenario: a shove at a set time, and a check that it never falls
for newtons in (12, 30):
    scenario = sim.Scenario(duration=3.0)
    scenario.set_terrain(bumps, cell=0.05, corner=(-3.0, -2.0))
    robot = sim.Dynamic(MODEL, leave_out=["own contact"], posture="stand", gains=(60.0, 0.5))
    scenario.add_robot("walker", robot, sim.At(z=0.02))
    scenario.shove(1.0, "walker", (0, newtons, 0), 0.15, on="trunk")
    scenario.expect("stays on its feet", sim.collisions("walker"), at_most=0, when="always")
    run = sim.Run(sim.Scenario.from_toml(scenario.to_toml()))
    verdict = run.finish()
    print(f"{newtons} N for 0.15 s: {verdict}", end="")
    assert verdict.passed == (newtons == 12)
