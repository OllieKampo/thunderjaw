"""A cart-pole held upright from noisy encoders, and a robot and a quadrotor that keep to their paths."""

import numpy as np

from thunderjaw import sim
from thunderjaw.control import Following, Lqr, Pid, PurePursuit, linear_around, price
from thunderjaw.core import Path, Transform3
from thunderjaw.filters import Ekf, Gaussian, MeasurementModel, MotionModel
from thunderjaw.planning import AStar, Inflated, Smooth, SpeedLimits

DT = 0.01  # s, between two orders

# --- 1. balancing
model = sim.CartPole()  # what we think it is
real = sim.CartPole(cart=1.05, pole=0.11, cart_friction=0.1)  # what it is


class Moves(MotionModel):
    angles = model.ANGLES

    def predict(self, state, push, dt):
        return model.after(state, push, dt)

    def process_noise(self, state, push, dt):
        return np.diag([0.0, 0.0, 0.02, 0.1]) * dt


class Encoders(MeasurementModel):
    angles = model.ANGLES

    def predict(self, state):
        return state

    def noise(self):
        return np.diag([0.0018, 0.0018, 0.2, 0.2]) ** 2


# How the cart-pole moves close to upright, and what being off and pushing cost.
a, b = linear_around(lambda state, push: model.after(state, push[0], DT), [0, 0, 0, 0], [0], angles=model.ANGLES)
lqr = Lqr(a, b, off=price([0.2, 0.1, 0.5, 0.5]), effort=price([3.0]), angles=model.ANGLES)


def balance(controller, seconds=20.0):
    """The furthest that the cart went and that the pole leaned."""
    simulation = sim.Simulation(sim.World(), step=0.001, seed=3)
    robot = simulation.add_robot("pole", real, Transform3.identity(), joints=[0.0, 0.15])
    encoders = robot.mount("encoders", sim.JointEncoders(resolution=2 * np.pi / 1024, velocity_noise=0.2), hz=1 / DT)
    filter, belief, push = Ekf(), Gaussian([0, 0, 0, 0], np.eye(4) * 0.1), 0.0
    cart, lean = 0.0, 0.0
    while simulation.time < seconds:
        for seen in simulation.run(DT).readings_of(encoders):
            belief = filter.predict(belief, Moves(), dt=DT, control=push)
            belief, _ = filter.update(belief, Encoders(), [*seen.value.positions, *seen.value.velocities])
        push = float(np.clip(controller(belief.mean), -10, 10))
        if 10.0 <= simulation.time < 10.12:
            push = 10.0  # somebody shoves the cart
        robot.push([push, 0.0])
        cart, lean = max(cart, abs(robot.joints.positions[0])), max(lean, abs(robot.joints.positions[1]))
    return f"cart up to {cart:.2f} m away, pole up to {np.degrees(lean):.0f}° over"


print("LQR:", balance(lambda state: lqr.push(state)[0]))

pid, memory = Pid(p=40, i=40, d=8, limits=(-10, 10), angle=True), None


def hold_the_pole(state):
    global memory
    push, memory = pid.step(memory, target=0.0, measured=state[1], dt=DT)
    return -push  # the cart has to run after a pole that falls


print("PID:", balance(hold_the_pole))

# --- 2. through an office
office, start, goal = sim.generate_office(rooms=(4, 3), size=(30.0, 20.0), seed=1)
world, limits = Inflated(office, radius=0.3), SpeedLimits(top=0.9)
plan = AStar(cell=0.1).plan(world, start, goal, bounds=[(0, 0), (30, 20)])
path = limits.along(Smooth().path(plan, limits, world))


def follow(robot_model, tracker, path, world):
    simulation = sim.Simulation(world, step=0.002)
    robot = simulation.add_robot("robot", robot_model, Transform3.from_yaw_pitch_roll(path.yaws[0], 0, 0, path.positions[0]))
    way, worst = Following(path), 0.0
    while way.left > 0.01 and simulation.time < 2 * path.duration:
        robot.drive(tracker.step(way, robot.pose, dt=0.02))
        assert not simulation.run(0.02).collisions
        worst = max(worst, way.off)
    return f"{path.length:.1f} m in {simulation.time:.1f} s, planned {path.duration:.1f} s, never more than {worst * 100:.1f} cm off"


print("on wheels:", follow(sim.DiffDrive(), PurePursuit(), path, office))

# --- 3. up a spiral
turn = np.linspace(0, 4 * np.pi, 400)
spiral = np.stack([3 * np.sin(turn), 3 - 3 * np.cos(turn), 1 + turn / 6], axis=1)
path = SpeedLimits(top=1.5, speed_up=1.0, slow_down=1.0, sideways=1.0).along(Path(spiral))
print("in the air:", follow(sim.Quadrotor(), PurePursuit(delay=0.33), path, sim.World()))
