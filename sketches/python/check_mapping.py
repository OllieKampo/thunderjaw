"""Maps against NumPy, SciPy and OctoMap.

pip install scipy pyoctomap
"""

import time

import numpy as np
import pyoctomap
from scipy.ndimage import distance_transform_edt

from thunderjaw import sim
from thunderjaw.core import Transform3
from thunderjaw.mapping import DistanceField, MapSettings, OccupancyGrid, VoxelMap
from thunderjaw.planning import CellMap


def timed(f, times=3):
    best = np.inf
    for _ in range(times):
        start = time.perf_counter()
        out = f()
        best = min(best, time.perf_counter() - start)
    return out, 1000 * best


# --- 1. The distance field. SciPy measures from middle to middle, so it gets a lattice that is twice
# as fine, in which the sides and corners of a cell have points of their own.
rng = np.random.default_rng(1)
for shape, share in [((400, 600), 0.01), ((400, 600), 0.2), ((60, 80, 100), 0.002)]:
    blocked = rng.random(shape) < share
    low = np.zeros(len(shape))
    fine = np.zeros([2 * n + 1 for n in shape], dtype=bool)
    for corner in np.ndindex(*[3] * len(shape)):
        fine[tuple(slice(c, c + 2 * n, 2) for c, n in zip(corner, shape))] |= blocked
    theirs, their_ms = timed(lambda: distance_transform_edt(~fine))
    theirs = theirs[tuple(slice(1, None, 2) for _ in shape)] * 0.05
    world, bounds = CellMap(blocked, cell=0.1), [low, 0.1 * np.array(shape[::-1])]
    field, ms = timed(lambda: DistanceField(world, reach=np.inf, bounds=bounds, cell=0.1))
    plain = timed(lambda: distance_transform_edt(~blocked))[1]
    print(f"field of {shape}: off by {np.abs(field.distances - theirs).max():.1e} m; {ms:.1f} ms, SciPy {their_ms:.1f} ms, and {plain:.1f} ms from middle to middle")
    assert np.abs(field.distances - theirs).max() < 1e-12


# --- 2. One scan, against the same rule written out in NumPy with very small steps.
office, start, _ = sim.generate_office(rooms=(4, 3), size=(30.0, 20.0), seed=1)
simulation = sim.Simulation(office, step=0.05, seed=1)
rover = simulation.add_robot("rover", sim.Omni(), Transform3.from_yaw_pitch_roll(0.3, 0, 0, (*start, 0.0)))
eye = Transform3.from_translation(0, 0, 0.4)
lidar = rover.mount("lidar", sim.Lidar2(), hz=10, at=eye)
rings = rover.mount("rings", sim.Lidar3(), hz=10, at=eye)
report = simulation.run(0.2)
scan = report.readings_of(lidar)[0].value
grid = OccupancyGrid()
grid.add_scan(scan, rover.pose * eye)
states, box = grid.states()

place, turned = np.array(start), 0.3
expected = np.full(states.shape, -1, dtype=np.int8)
at = lambda p: tuple(np.floor((p - box[0]) / 0.05 + 1e-12).astype(int).T[::-1])
ends = set()
for angle, far in zip(scan.angles + turned, scan.ranges):
    way = np.array([np.cos(angle), np.sin(angle)])
    clear = scan.max_range
    if np.isfinite(far):
        end = at(place + far * way)
        if end in ends:
            continue  # one beam is enough for each cell that beams end in
        ends.add(end)
        clear = far - 0.1  # two cells short
    expected[at(place + np.arange(0, clear, 0.00005)[:, None] * way)] = 0
expected[tuple(np.array(list(ends)).T)] = 1
differ = expected != states
print(f"one scan: {differ.sum()} of {(states >= 0).sum()} cells differ")
assert differ.sum() < 30 and (expected[differ] == -1).all()  # even such small steps jump over some corners


# --- 3. The voxel map against OctoMap, which has the same rule but clears up to the last cell.
for cell in (0.05, 0.1):
    simulation = sim.Simulation(office, step=0.05, seed=1)
    rover = simulation.add_robot("rover", sim.Omni(), Transform3.from_translation(*start, 0.0))
    rings = rover.mount("rings", sim.Lidar3(), hz=10, at=eye)
    clouds = [(c.value, eye) for c in simulation.run(1.5).readings_of(rings)]
    clouds = [(cloud, rover.pose * eye) for cloud, eye in clouds]
    tree = pyoctomap.OcTree(cell)
    ours = VoxelMap(MapSettings(cell=cell))
    begin = time.perf_counter()
    for cloud, pose in clouds:
        tree.insertPointCloud(np.asarray(pose.to_parent(cloud.points), dtype=np.float64), np.array(pose.translation, dtype=np.float64))
    middle = time.perf_counter()
    for cloud, pose in clouds:
        ours.add_cloud(cloud, pose)
    end = time.perf_counter()
    states, box = ours.states()
    where = np.argwhere(states >= 0)
    pick = where[rng.choice(len(where), 40_000, replace=False)]
    places = box[0] + (pick[:, ::-1] + 0.5) * cell
    chances = np.array([-1.0 if (node := tree.search(p)) is None else node.getOccupancy() for p in places])
    mine = ours.chance(places)
    known = chances >= 0
    same = np.abs(chances - mine) < 2e-3
    print(f"voxels of {cell} m: {1000 * (end - middle) / len(clouds):.1f} ms a cloud, OctoMap {1000 * (middle - begin) / len(clouds):.1f} ms; "
          f"OctoMap knows {known.mean():.2%} of our cells, and {same.mean():.2%} have the same chance")
    assert known.mean() > 0.99 and same.mean() > 0.95
