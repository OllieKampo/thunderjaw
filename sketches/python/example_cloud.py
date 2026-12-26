"""From what a lidar on a robot sees to things, walls, and how far the robot has gone."""

import numpy as np

from thunderjaw import sim
from thunderjaw.cloud import CloudIndex, Clusters, Icp, Normals, PlaneFit, ToScan, Voxels, steady
from thunderjaw.core import PointCloud, Rng, Transform3, VelocityCommand

world = sim.World()
for x, y, w, h in [(5.0, -0.1, 14.0, 0.2), (5.0, 8.1, 14.0, 0.2), (-2.1, 4.0, 0.2, 8.0), (12.1, 4.0, 0.2, 8.0)]:
    world.add_box(size=(w, h, 2.0), pose=Transform3.from_translation(x, y, 1.0))
crates = np.array([[4.0, 5.5], [6.0, 2.5], [8.0, 6.0], [2.0, 6.5]])
for x, y in crates:
    world.add_box(size=(0.6, 0.6, 1.2), pose=Transform3.from_translation(x, y, 0.6))

simulation = sim.Simulation(world, step=0.005, seed=1)
rover = simulation.add_robot("rover", sim.Omni(), start=Transform3.from_translation(1.0, 3.0, 0.0))
eye = Transform3.from_translation(0.0, 0.0, 0.5)
lidar = rover.mount("lidar", sim.Lidar3(sweep=0.1), hz=10, at=eye)
gyro_and_wheels = np.array([0.8, 0.0, 0.0]), np.array([0.0, 0.0, 0.3])  # m/s and rad/s, as the robot is told

first = simulation.run(seconds=0.2).readings_of(lidar)[-1].value
before = rover.pose
rover.drive(VelocityCommand(forward=0.8, turn=0.3))
second = simulation.run(seconds=1.0).readings_of(lidar)[-1].value
moved = before.inverse() * rover.pose

# What stands around: take the floor away, and group what is left.
ground = PlaneFit.ground().find(first, Rng(7))
above = CloudIndex(first.without(ground.points))
things = Clusters().find(above)
print(f"the floor is {-ground.plane.offset:.2f} m below, and {len(things)} things stand on it")

# How far the robot has gone: straighten the sweep, thin both clouds, and slide one onto the other.
thin = Voxels(0.1)
fixed = Normals().add_to(CloudIndex(thin.thin(first)))
moving = thin.thin(steady(second, *gyro_and_wheels))
found = Icp().align(moving, fixed, guess=Transform3.identity())
print("the robot went", found.fixed_to_moving.translation.round(2), "in", found.steps, "steps")
sure = np.sqrt(np.diag(found.covariance(deviation=0.03)))

# A flat scan for a planner that knows only two dimensions.
scan = ToScan().scan(second, level_to_sensor=eye)

# Everything is a NumPy array, so what is not here is one line away.
high = first.select(np.flatnonzero(first.points[:, 2] > 0.5))
picture = PointCloud(np.random.default_rng(1).normal(size=(100, 3)), intensity=np.ones(100))

# --- checks
sensor_moved = eye.inverse() * moved * eye
off = np.linalg.norm(found.fixed_to_moving.translation - sensor_moved.translation)
print(f"off by {1000 * off:.1f} mm; said {1000 * sure[:3].max():.1f} mm")
assert found.settled and found.loose == 0 and off < 0.01
assert abs(ground.plane.offset + 0.5) < 0.02 and np.abs(ground.plane.height(first.points[ground.points])).max() <= 0.05
seen = np.array([eye.to_parent(t.detection.position) for t in things])[:, :2] + [1.0, 3.0]
for crate in crates:
    near = np.linalg.norm(seen - crate, axis=1).min()
    assert near < 0.3, (crate, near)
assert np.isclose(scan.ranges[180:182], np.nan).sum() == 0 and len(scan.ranges) == 360
assert not first.points.flags.writeable and first.ages is not None and len(high) < len(first)
assert high.points[:, 2].min() > 0.5 and picture.intensity.sum() == 100
