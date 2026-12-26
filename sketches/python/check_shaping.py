"""Sampling, smoothing and speeds in Python, against NumPy and SciPy."""

import numpy as np
from scipy.interpolate import interp1d
from scipy.sparse import coo_array
from scipy.sparse.csgraph import dijkstra

from thunderjaw.core import Path
from thunderjaw.planning import AStar, CellMap, Inflated, Plan, Prm, Roadmap, Rrt, RrtStar, Smooth, SpeedLimits, ThetaStar
from thunderjaw.sim import World, generate_office

rng = np.random.default_rng(3)
robot = SpeedLimits()


def room_around(blocked, cell, points):
    """How far each point is from the nearest blocked cell, or the edge."""
    middles = (np.argwhere(blocked)[:, ::-1] + 0.5) * cell
    apart = np.maximum(np.abs(points[:, None] - middles[None]) - cell / 2, 0)
    size = np.array(blocked.shape[::-1]) * cell
    return np.minimum(np.linalg.norm(apart, axis=2).min(axis=1), np.minimum(points, size - points).min(axis=1))


found = 0
for seed in range(12):
    blocked = rng.random((50, 70)) < 0.02
    blocked[5:9, 5:9] = blocked[-9:-5, -9:-5] = False
    room, start, goal = Inflated(CellMap(blocked, cell=0.2), 0.25), (1.4, 1.4), (12.6, 8.6)
    for planner in (AStar(cell=0.1), ThetaStar(cell=0.1), Rrt(seed=seed), RrtStar(samples=1500, seed=seed), Prm(samples=1000, seed=seed)):
        plan = planner.plan(room, start, goal)
        if not plan:
            assert plan.why in ("no_path", "budget")
            continue
        path = robot.along(Smooth(seed=seed).path(plan, robot, room))
        dense = interp1d(np.arange(len(path)), path.positions[:, :2], axis=0)(np.linspace(0, len(path) - 1, 5 * len(path)))
        assert room_around(blocked, 0.2, dense).min() > 0.25
        assert np.allclose(path.positions[[0, -1], :2], [start, goal]) and path.speeds[0] == path.speeds[-1] == 0
        assert path.duration <= robot.along(plan.path()).duration + 1e-3
        legs = np.linalg.norm(np.diff(path.positions, axis=0), axis=1)
        assert np.isclose(path.length, legs.sum()) and legs.max() < 0.0501
        assert np.isclose(path.duration, (2 * legs / (path.speeds[1:] + path.speeds[:-1])).sum(), atol=1e-6)
        changes = np.diff(path.speeds**2) / (2 * legs)
        assert np.abs(changes).max() < 0.5 + 1e-6
        found += 1
print(f"{found} smoothed paths keep their distance")

# Dijkstra on the roads that a roadmap gives out finds the same way.
blocked = rng.random((50, 70)) < 0.03
room = Inflated(CellMap(blocked, cell=0.2), 0.15)
area = [(0, 0), (14, 10)]
roads = Roadmap(Prm(samples=800), room, area)
places, ends = np.unique(roads.roads.reshape(-1, 2), axis=0, return_inverse=True)
ends = ends.reshape(-1, 2)
long = np.linalg.norm(np.diff(roads.roads, axis=1)[:, 0], axis=1)
graph = coo_array((long, ends.T), shape=(len(places),) * 2)
same = none = 0
for a, b in rng.integers(len(places), size=(60, 2)):
    if a == b:
        continue
    far = dijkstra(graph, directed=False, indices=a)[b]
    plan = roads.plan(room, places[a], places[b])
    # The ends are joined to more neighbours than their own roads, so it may only be shorter.
    if np.isfinite(far):
        assert plan.length <= far + 1e-9
        same += np.isclose(plan.length, far)
    else:
        none += 1
print(f"{same} of 60 ways over the roads as SciPy finds them, {none} not connected")
assert same > 20

# The speed profile against the integral of 1 / v along a wave.
x = np.linspace(0, 20, 2001)
wave = Path(np.column_stack([x, np.sin(x)]))
limits = SpeedLimits(top=5.0, speed_up=1.0, slow_down=1.0, sideways=1.0, turn=100.0, spacing=0.01)
driven = limits.along(wave, now=1.0, end=1.0)
bend = np.abs(np.sin(x)) / (1 + np.cos(x) ** 2) ** 1.5
assert (driven.speeds**2 * np.interp(driven.positions[:, 0], x, bend)).max() < 1.005
along = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(driven.positions, axis=0), axis=1))])
speed = interp1d(along, driven.speeds**2)
fine = np.linspace(0, along[-1], 1_000_001)
took = np.trapezoid(1 / np.sqrt(speed(fine)), fine)
print(f"a wave of {driven.length:.2f} m in {driven.duration:.3f} s, by integration {took:.3f} s")
assert abs(took - driven.duration) < 0.02

# A path through the air, and the mistakes.
hall, start, goal = generate_office(rooms=(2, 2), size=(15.0, 10.0), seed=1)
box = [(0, 0, 0.3), (15, 10, 2)]
flown = RrtStar(samples=2000).plan(Inflated(hall, 0.2), (*start, 0.5), (*goal, 1.5), bounds=box)
path = Smooth().path(flown, robot, Inflated(hall, 0.2))
assert isinstance(flown, Plan) and path.positions[-1, 2] == 1.5 and path.positions[:, 2].min() > 0.3
assert RrtStar(samples=2000, seed=5).plan(hall, start, goal, bounds=[(0, 0), (15, 10)]).length == RrtStar(samples=2000, seed=5).plan(hall, start, goal, bounds=[(0, 0), (15, 10)]).length
early = RrtStar(samples=100_000).plan(hall, start, goal, bounds=[(0, 0), (15, 10)], seconds=0.1)
assert early and early.early == "stopped"
assert Path([(0, 0), (1, 0)]).duration is None and len(Path(np.empty((0, 2)))) == 0
for wrong in (
    lambda: Path([1, 2, 3]),
    lambda: Smooth().path(flown, robot, 3),
    lambda: AStar().plan(Inflated(Inflated(hall, 0.1), 0.1), start, goal, bounds=[(0, 0), (15, 10)]),
    lambda: roads.plan(room, (1, 1, 1), (2, 2, 2)),
    lambda: Roadmap(Prm(), World(), [(0, 0)]),
):
    try:
        wrong()
    except ValueError as error:
        print(f"ValueError: {error}")
    else:
        raise AssertionError
