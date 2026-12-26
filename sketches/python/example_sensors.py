import numpy as np

from thunderjaw import sim
from thunderjaw.core import Transform3, VelocityCommand

world = sim.World()
world.add_box(size=(0.2, 6.0, 1.0), pose=Transform3.from_translation(5.0, 0.0, 0.5))
simulation = sim.Simulation(world, step=0.002, seed=7)
rover = simulation.add_robot("rover", sim.DiffDrive(), start=Transform3.identity())

# A sensor is a few settings. Mounting it says where it sits and how often it reads.
wheels = rover.mount("wheels", sim.WheelOdometry(), hz=50)
imu = rover.mount("imu", sim.Imu(), hz=250)
lidar = rover.mount(
    "lidar",
    sim.Lidar2(beams=181, width=np.pi, max_range=8.0),
    hz=10,
    at=Transform3.from_translation(0.1, 0.0, 0.3),
    faults=sim.Faults(delay=0.03, jitter=0.02, loss=0.05),
)

# A control loop at 50 Hz: run a little, read what arrived, decide.
speed = 1.0
while simulation.time < 6.0:
    report = simulation.run(seconds=0.02)
    for scan in report.readings_of(lidar):
        ahead = scan.value.ranges[np.abs(scan.value.angles) < 0.2].min()
        speed = 1.0 if ahead > 1.5 else 0.0
    rover.drive(VelocityCommand(forward=speed))

# Or run for a while and take everything at once.
report = simulation.run(seconds=1.0)
gyro = np.array([sample.value.angular_velocity for sample in report.readings_of(imu)])  # 250 × 3
report.readings_of(wheels)[-1].value.pose.translation  # where the wheels think it is


# A sensor of your own: look at the scene, and give numbers or one of Thunderjaw's readings.
class Sonar(sim.Sensor):
    """Three beams in a narrow cone. It hears whatever is nearest."""

    def sense(self, scene, noise):
        cone = [(1.0, side, 0.0) for side in (-0.2, 0.0, 0.2)]
        nearest = min(scene.cast_ray(beam, max_range=4.0) for beam in cone)
        return nearest + noise.gaussian(0.0, 0.02) if nearest < 4.0 else None


sonar = rover.mount("sonar", Sonar(), hz=20, at=Transform3.from_translation(0.2, 0.0, 0.2))
report = simulation.run(seconds=1.0)
distances = [echo.value[0] for echo in report.readings_of(sonar)]

# --- checks
print("stopped at", rover.pose.translation, "gyro", gyro.shape, gyro.std(axis=0), "wheels", report.readings_of(wheels)[-1].value.pose.translation)
print("sonar", len(distances), np.mean(distances), np.std(distances), "expected", 4.9 - rover.pose.translation[0] - 0.2)
assert 3.0 < rover.pose.translation[0] < 3.8 and gyro.shape == (250, 3) and len(distances) == 20
scan = report.readings_of(lidar)[0].value
assert not scan.ranges.flags.writeable and scan.ranges.base is not None
other = simulation.add_robot("other", sim.Omni(), start=Transform3.from_yaw_pitch_roll(np.pi, 0, 0, (1.0, 0.0, 0.0)))
simulation.add_target((-3.0, 1.0, 0.3), (0, 0, 0)); simulation.add_landmark((-2.0, 0.0, 0.3))
at = Transform3.from_translation(0, 0, 0.3)
ids = [other.mount(n, s, hz=10, at=at) for n, s in [("gps", sim.Gps()), ("l3", sim.Lidar3()), ("cam", sim.DepthCamera(width=40, height=30)), ("det", sim.Detector(false_alarms=0.0, detects=1.0)), ("ears", sim.BeaconReceiver())]]
report = simulation.run(seconds=0.1)
gps, cloud, depth, det, ears = [report.readings_of(i)[0].value for i in ids]
print(gps.position, len(cloud), depth.depths.shape, [d.position for d in det], [(b.landmark, b.range, b.bearing) for b in ears])
class Broken(sim.Sensor):
    def sense(self, scene, noise): raise RuntimeError("lens cap on")
rover.mount("broken", Broken(), hz=10)
try: simulation.run(seconds=1.0)
except RuntimeError as error: print("comes back as itself:", repr(error))
try: rover.mount("imu2", sim.Imu(), hz=200)
except ValueError as error: print("rate:", error)
try: rover.mount("sonar", Sonar(), hz=20)
except ValueError as error: print("same name twice:", error)
import time
s = sim.Simulation(sim.World(), step=0.002); r = s.add_robot("r", sim.Omni(), start=at); m = r.mount("sonar", Sonar(), hz=500)
t = time.perf_counter(); s.run(seconds=40.0); print("sonar in Python", (time.perf_counter() - t) / 20_000 * 1e6, "us a reading")
