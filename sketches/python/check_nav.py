"""Holds `thunderjaw.nav` against SciPy and plain NumPy, and tries what only Python can get wrong."""

import threading
import time

import numpy as np
from scipy.sparse import coo_matrix, csc_matrix
from scipy.sparse.linalg import splu
from scipy.spatial.transform import Rotation

from thunderjaw import sim
from thunderjaw.control import Following, PurePursuit
from thunderjaw.core import Detection, FrameTree, Path, PositionFix, Stamped, TrackedObject, Transform3, VelocityCommand
from thunderjaw.nav import Goal, Navigator, PoseFusion
from thunderjaw.planning import AStar, CellMap, DynamicWindow, SpeedLimits

rng = np.random.default_rng(0)


# --- 1. transforms from anywhere
class Property:
    def __init__(self, matrix):
        self.matrix = matrix


class Method:
    def __init__(self, matrix):
        self._matrix = matrix

    def matrix(self):
        return self._matrix


worst = 0.0
for rotation in Rotation.random(1000, random_state=1):
    matrix = np.eye(4)
    matrix[:3, :3], matrix[:3, 3] = rotation.as_matrix(), rng.normal(size=3) * 100
    points = rng.normal(size=(5, 3))
    for given in (Transform3.from_matrix(matrix), Transform3.identity() * Property(matrix), Transform3.identity() * Method(matrix)):
        worst = max(worst, np.abs(given.matrix - matrix).max(), np.abs(given.to_parent(points) - (rotation.apply(points) + matrix[:3, 3])).max())
    Transform3.from_matrix(matrix.astype(np.float32))  # its rotation is only good to 1e-7
print(f"1000 matrices there and back, off by {worst:.1e}")
assert worst < 1e-12


def refused(call, *errors):
    try:
        call()
    except errors as error:
        return str(error)
    raise AssertionError("this should have been refused")


wrong = {"scaled": np.diag([2.0, 2, 2, 1]), "mirrored": np.diag([1.0, 1, -1, 1]), "a camera's": np.eye(4) + np.eye(4, k=-1) * 0.1,
         "with NaN": np.eye(4) * np.nan, "3 by 3": np.eye(3)}
for name, matrix in wrong.items():
    print(f"  {name}: {refused(lambda: Transform3.from_matrix(matrix), ValueError)}")
    refused(lambda: FrameTree().add("world", "body", Property(matrix)), ValueError)
print(f"  a list: {refused(lambda: FrameTree().add('world', 'body', [1, 2, 3]), TypeError)}")

# Everything that takes a transform takes theirs, and answers the same.
ours = Transform3.from_yaw_pitch_roll(0.4, 0, 0, (2, 1, 0))
theirs = Property(ours.matrix)
world = sim.World()
world.add_box((1, 1, 1), theirs)
assert world.cast_ray(theirs, 5.0) == world.cast_ray(ours, 5.0)
simulation = sim.Simulation(world)
robot = simulation.add_robot("rover", sim.DiffDrive(), Property(Transform3.from_translation(-3, 0, 0).matrix))
robot.mount("lidar", sim.Lidar2(), hz=10, at=theirs)
path = SpeedLimits().along(Path([(0, 0), (5, 0)]))
assert PurePursuit().step(Following(path), theirs, 0.02) == PurePursuit().step(Following(path), ours, 0.02)
detection = Detection((1, 2, 0), np.eye(3))
assert (detection.to_parent(theirs).position == detection.to_parent(ours).position).all()

# --- 2. pose fusion, against all the readings of a drive solved at once by least squares
HZ, SECONDS = 20, 30


def difference(a, b):
    """What takes one pose of (x, y, heading) to another, as a twist: log(a⁻¹ b)."""
    turn = (b[:, 2] - a[:, 2] + np.pi) % (2 * np.pi) - np.pi
    cos, sin, x, y = np.cos(a[:, 2]), np.sin(a[:, 2]), *(b[:, :2] - a[:, :2]).T
    x, y = cos * x + sin * y, cos * y - sin * x
    half = turn / 2
    along = np.where(np.abs(half) < 1e-6, 1.0, half / np.tan(np.where(np.abs(half) < 1e-6, 1.0, half)))
    return np.stack([along * x + half * y, along * y - half * x, turn], axis=1)


def solve_at_once(first, spread, moves, weights, fixes, deviation):
    """Gauss-Newton over every pose. Gives the last one and its covariance."""
    n = len(moves) + 1
    poses = np.tile(first, (n, 1))
    for i, (x, y, turn) in enumerate(moves):  # a first guess from the wheels
        heading = poses[i, 2] + turn / 2
        poses[i + 1] = poses[i] + (x * np.cos(heading), x * np.sin(heading), turn)
    where = np.array([i for i, _ in fixes])
    seen = np.array([fix for _, fix in fixes])
    for _ in range(8):
        step = lambda a, b: (difference(a, b) - moves) * weights
        rows, columns, values, right = [], [], [], []

        def add(row, column, value):
            rows.append(np.broadcast_to(row, value.shape).ravel()); columns.append(np.broadcast_to(column, value.shape).ravel()); values.append(value.ravel())

        base, index = step(poses[:-1], poses[1:]), np.arange(n - 1)[:, None] * 3
        for axis in range(3):
            nudge = np.zeros(3); nudge[axis] = 1e-6
            add(index + np.arange(3), index + axis, (step(poses[:-1] + nudge, poses[1:]) - step(poses[:-1] - nudge, poses[1:])) / 2e-6)
            add(index + np.arange(3), index + 3 + axis, (step(poses[:-1], poses[1:] + nudge) - step(poses[:-1], poses[1:] - nudge)) / 2e-6)
        right.append(base.ravel())
        row = 3 * (n - 1)
        add(row + np.arange(3), np.arange(3), 1 / spread)
        right.append((poses[0] - first) / spread)
        row += 3
        add(row + np.arange(2 * len(where)).reshape(-1, 2), where[:, None] * 3 + np.arange(2), np.full((len(where), 2), 1 / deviation))
        right.append(((poses[where, :2] - seen) / deviation).ravel())
        slope = coo_matrix((np.concatenate(values), (np.concatenate(rows), np.concatenate(columns)))).tocsc()
        square = splu(csc_matrix(slope.T @ slope))
        change = square.solve(slope.T @ np.concatenate(right))
        poses -= change.reshape(-1, 3)
    last = np.zeros((3 * n, 3)); last[-3:] = np.eye(3)
    return poses[-1], square.solve(last)[-3:]


off, ratio = [], []
for seed in range(20):
    simulation = sim.Simulation(sim.World(), step=0.002, seed=seed)
    robot = simulation.add_robot("rover", sim.DiffDrive(), Transform3.identity())
    wheels = robot.mount("wheels", sim.WheelOdometry(), hz=HZ)
    gps = robot.mount("gps", sim.Gps(level_noise=0.5), hz=5)
    fusion = PoseFusion(gyro=None, gate=1.0)
    first, spread = np.array([0.1, -0.1, 0.05]), np.array([0.2, 0.2, 0.05])
    place = fusion.start(Stamped(0.0, PositionFix((0.1, -0.1, 0), np.diag([0.04, 0.04, 1.0]))), first[2], spread[2])
    moves, weights, fixes, before = [], [], [], None
    for _ in range(SECONDS):
        robot.drive(VelocityCommand(forward=rng.uniform(0.2, 1.0), turn=rng.uniform(-0.6, 0.6)))
        report = simulation.run(1.0)
        # Both at one moment go the same way into both: wheels first.
        readings = sorted([(r.time, 0, r) for r in report.readings_of(wheels)] + [(r.time, 1, r) for r in report.readings_of(gps)], key=lambda r: r[:2])
        for _, kind, reading in readings:
            assert fusion.hear(place, reading) == "used"
            if kind == 0:
                now = reading.value.pose
                here = np.array([[*now.translation[:2], np.arctan2(now.matrix[1, 0], now.matrix[0, 0])]])
                # The first reading has nothing before it, so its speed is all there is.
                moves.append(reading.value.twist[[0, 1, 5]] / HZ if before is None else difference(before, here)[0])
                variance = np.diag(reading.value.twist_covariance)[[0, 1, 5]]
                weights.append(1 / np.sqrt(np.maximum(variance, 1e-12) / HZ**2))
                before = here
            else:
                fixes.append((len(moves), reading.value.position[:2]))
    pose, covariance = solve_at_once(first, spread, np.array(moves), np.array(weights), fixes, 0.5)
    ours = fusion.at(place)
    here = np.array([*ours.pose.translation[:2], np.arctan2(ours.pose.matrix[1, 0], ours.pose.matrix[0, 0])])
    deviations = np.sqrt(np.diag(covariance))
    apart = here - pose
    apart[2] = (apart[2] + np.pi) % (2 * np.pi) - np.pi
    off.append(apart / deviations)
    ratio.append(ours.deviations[[0, 1, 5]] / deviations)
off, ratio = np.abs(off), np.array(ratio)
print(f"20 drives of {SECONDS} s: at most {off.max():.3f} deviations from least squares over all readings, which say {ratio.min():.3f} to {ratio.max():.3f} times as sure")
assert off.max() < 0.3 and 0.95 < ratio.min() and ratio.max() < 1.05

# --- 3. the window's promise, worked out again in NumPy: after its order the robot can still stop
# before it touches anybody who goes on as they do now
window, limits = DynamicWindow(), SpeedLimits()
kept = braked = swerved = 0
for _ in range(300):
    count = rng.integers(1, 12)
    place, velocity = rng.uniform(-4, 4, size=(count, 2)), rng.normal(size=(count, 2)) * 0.7
    place = place[np.linalg.norm(place, axis=1) > 0.9]
    velocity = velocity[: len(place)]
    tracks = [TrackedObject(i, (*p, 0), (*v, 0)) for i, (p, v) in enumerate(zip(place, velocity))]
    before = heading = rng.uniform(-np.pi, np.pi)
    aim, speed, dt = rng.uniform(-6, 6, 2), rng.uniform(0, 1), 0.1
    choice = window.choose(Transform3.from_yaw_pitch_roll(heading, 0, 0), VelocityCommand(forward=speed), aim, sim.World(), radius=0.3, limits=limits, tracks=tracks, dt=dt)
    if choice.touches is not None or not tracks:
        braked += choice.touches is not None
        continue
    at, now, turn, seconds = np.zeros(2), choice.order.forward, choice.order.turn, 0.0
    gap = np.inf
    while abs(now) > 1e-9 or seconds == 0:
        middle = heading + turn * 0.005
        at, heading, seconds = at + now * 0.01 * np.array([np.cos(middle), np.sin(middle)]), heading + turn * 0.01, seconds + 0.01
        gap = min(gap, np.linalg.norm(place + velocity * seconds - at, axis=1).min() - 0.7)
        if seconds >= dt:
            now = np.sign(now) * max(abs(now) - 0.5 * 0.01, 0)  # as SpeedLimits has it
            turn = np.sign(turn) * max(abs(turn) - 4.0 * 0.01, 0)
    if gap > -0.02:
        kept += 1
        continue
    # Too late to stop, but it says that it gets past. So let it try.
    swerved += 1
    pose, order = Transform3.from_yaw_pitch_roll(before, 0, 0), VelocityCommand(forward=speed)
    for tick in range(25):
        tracks = [TrackedObject(i, (*p, 0), (*v, 0)) for i, (p, v) in enumerate(zip(place + velocity * tick * dt, velocity))]
        order = window.choose(pose, order, aim, sim.World(), radius=0.3, limits=limits, tracks=tracks, dt=dt).order
        for part in range(1, 11):
            pose = pose * Transform3.from_yaw_pitch_roll(order.turn * 0.01, 0, 0, (order.forward * 0.01, 0, 0))
            gap = np.linalg.norm(place + velocity * (tick * dt + part * 0.01) - pose.translation[:2], axis=1).min() - 0.7
            assert gap > -0.02, gap
print(f"300 orders among people: {kept} can stop in time, {swerved} cannot but get past, {braked} say themselves that it is too late")

# --- 4. a search beside the driving does not hold up Python
cells = np.zeros((1500, 1500), bool)
for x, y in rng.integers(0, 1490, size=(700, 2)):
    if abs(x - y) > 60:
        cells[y : y + 10, x : x + 10] = True
grid = CellMap(cells, cell=0.05)
navigator = Navigator(AStar(cell=0.05), PurePursuit(), radius=0.2, bounds=[(0, 0), (75, 75)], nodes=10_000_000, smooth=None)
trip = navigator.start(Goal((70, 60)))
navigator.drive(trip, Transform3.from_translation(5, 5, 0), grid, 0.02)
search, found = navigator.search(trip), []
thread = threading.Thread(target=lambda: found.append(search.run(grid)))
begin = time.perf_counter()
thread.start()
turns, longest, last = 0, 0.0, begin
while thread.is_alive():
    turns, now = turns + 1, time.perf_counter()
    longest, last = max(longest, now - last), now
print(f"a search of {(time.perf_counter() - begin) * 1000:.0f} ms, and meanwhile Python went on {turns} times, never held up for more than {longest * 1000:.1f} ms")
navigator.take(trip, found[0])
assert trip.state == "driving" and turns > 100
print(" ", refused(lambda: navigator.take(trip, found[0]), ValueError), "/", refused(lambda: search.run(grid), ValueError))
begin = time.perf_counter()
for _ in range(200):
    navigator.drive(trip, Transform3.from_translation(5, 5, 0), grid, 0.001)
print(f"one step on this map of 2 million cells: {(time.perf_counter() - begin) * 5:.2f} ms")
print(" ", refused(lambda: navigator.start(Goal((1, 2, 3))), ValueError), "/", refused(lambda: Navigator("A*", PurePursuit(), radius=0.2, bounds=[(0, 0), (1, 1)]), TypeError))

# --- 5. no package's class has taken the place of another's
import thunderjaw.control, thunderjaw.core, thunderjaw.filters, thunderjaw.lab, thunderjaw.planning, thunderjaw.tracking  # noqa: E401, E402

count = 0
for package in (thunderjaw.core, thunderjaw.control, thunderjaw.filters, thunderjaw.lab, thunderjaw.nav, thunderjaw.planning, sim, thunderjaw.tracking):
    for name in package.__all__:
        thing, count = getattr(package, name), count + 1
        where = getattr(thing, "__module__", None) or ""
        assert not where.startswith("thunderjaw.") or "_core" in where or where in (package.__name__, "thunderjaw.core"), f"{package.__name__}.{name} is from {where}"
print(f"{count} names, and each is its own package's")
