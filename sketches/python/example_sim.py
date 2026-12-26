from math import radians

from thunderjaw import sim
from thunderjaw.core import Transform3, VelocityCommand

# A floor with one wall, and two robots.
world = sim.World()
world.add_box(size=(0.2, 4.0, 1.0), pose=Transform3.from_translation(3.0, 0.0, 0.5))

simulation = sim.Simulation(world, step=0.002, seed=7)
rover = simulation.add_robot("rover", sim.DiffDrive(wheel_base=0.3), start=Transform3.identity())
drone = simulation.add_robot("drone", sim.Quadrotor(), start=Transform3.from_translation(0.0, 1.0, 1.0))

# One command type drives both. An order stays in force until the next one.
rover.drive(VelocityCommand(forward=1.0))
drone.drive(VelocityCommand(forward=0.5, up=0.5))
report = simulation.run(seconds=4.0)

rover.pose.translation             # stopped in front of the wall
drone.velocity                     # still climbing
report.collisions[0].time, report.collisions[0].speed


# A robot of your own: say how an order becomes a velocity, and the rest is done for you.
class Crab(sim.KinematicRobot):
    """Walks sideways only, and slows down as it turns."""

    def twist(self, order, now, dt):
        pace = order.sideways * (1.0 - min(abs(order.turn), 1.0) / 2)
        return (0.0, pace, 0.0, 0.0, 0.0, order.turn)


crab = simulation.add_robot("crab", Crab(), start=Transform3.from_yaw_pitch_roll(radians(90), 0, 0))
crab.drive(VelocityCommand(sideways=0.4))
simulation.run(seconds=1.0)

# A whole office from a seed, for tuning on many worlds.
office, start, goal = sim.generate_office(rooms=(5, 4), size=(25.0, 20.0), seed=4)

# --- checks
collisions = report.collisions
print(rover.pose.translation, drone.velocity, collisions[0].time, collisions[0].speed, len(collisions))
print(crab.pose.translation, len(office), start, goal, hex(simulation.fingerprint()))
assert abs(rover.pose.translation[0] - 2.7) < 0.003
assert abs(crab.pose.translation[0] + 0.4) < 1e-9
class Broken(sim.KinematicRobot):
    def twist(self, order, now, dt):
        raise RuntimeError("wheel fell off")
simulation.add_robot("broken", Broken(), start=Transform3.from_translation(0, 9, 0))
try:
    simulation.run(seconds=1.0)
except RuntimeError as error:
    print("comes back as itself:", repr(error))
import time
for name, model in [("rust", sim.Omni()), ("python", Crab())]:
    s = sim.Simulation(sim.World(), step=0.002)
    r = s.add_robot("r", model, start=Transform3.identity()); r.drive(VelocityCommand(sideways=0.4))
    t = time.perf_counter(); s.run(seconds=200.0); print(name, (time.perf_counter() - t) / 100_000 * 1e6, "us a step")
try:
    sim.generate_office(rooms=(5, 4), size=(25.0, 20.0), seed=next(i for i in range(99) if not _ok(i)))
except NameError:
    pass
