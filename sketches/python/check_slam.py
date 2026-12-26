"""Pose graphs against GTSAM, and the search for a scan against trying every place with NumPy.

pip install gtsam scipy
"""

import re
import time

import gtsam
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from thunderjaw.slam import Picture, PoseGraph, PoseGraph3, Search, Solve


def timed(f):
    start = time.perf_counter()
    out = f()
    return out, 1000 * (time.perf_counter() - start)


# GTSAM puts the turn first in space, and last in the plane.
SWAP = np.ix_([3, 4, 5, 0, 1, 2], [3, 4, 5, 0, 1, 2])


def theirs(start, pairs, measured, information, doubted):
    space = start.ndim == 3
    pose = (lambda m: gtsam.Pose3(m)) if space else (lambda row: gtsam.Pose2(*row))
    between = gtsam.BetweenFactorPose3 if space else gtsam.BetweenFactorPose2
    graph, first = gtsam.NonlinearFactorGraph(), gtsam.Values()
    for k, row in enumerate(start):
        first.insert(k, pose(row))
    for (a, b), step, info, wild in zip(pairs, measured, information, doubted):
        noise = gtsam.noiseModel.Gaussian.Information(info[SWAP] if space else info)
        if wild:
            noise = gtsam.noiseModel.Robust.Create(gtsam.noiseModel.mEstimator.Cauchy.Create(3.0), noise)
        graph.add(between(int(a), int(b), pose(step), noise))
    graph.add((gtsam.NonlinearEqualityPose3 if space else gtsam.NonlinearEqualityPose2)(0, pose(start[0])))
    settings = gtsam.LevenbergMarquardtParams()
    settings.setMaxIterations(200)
    settings.setRelativeErrorTol(1e-12)
    settings.setAbsoluteErrorTol(1e-12)
    end, ms = timed(lambda: gtsam.LevenbergMarquardtOptimizer(graph, first, settings).optimize())
    if space:
        poses = np.array([end.atPose3(k).matrix() for k in range(len(start))])
    else:
        poses = np.array([[(p := end.atPose2(k)).x(), p.y(), p.theta()] for k in range(len(start))])
    return poses, graph.error(end), ms


def ours(start, pairs, measured, information, doubted):
    graph = (PoseGraph3 if start.ndim == 3 else PoseGraph)(start)
    for wild in (False, True):
        some = doubted == wild
        graph.add(pairs[some].tolist(), measured[some], information[some], doubted=wild)
    told, ms = timed(lambda: Solve(steps=200, tolerance=1e-12).run(graph))
    return graph, told, ms


def matrices(rows):
    out = np.tile(np.eye(4), (len(rows), 1, 1))
    if rows.shape[1] == 3:
        out[:, :3, :3] = Rotation.from_euler("z", rows[:, 2:3]).as_matrix()
        out[:, :2, 3] = rows[:, :2]
    else:
        out[:, :3, :3] = Rotation.from_rotvec(rows[:, 3:]).as_matrix()
        out[:, :3, 3] = rows[:, :3]
    return out


def flat(m):
    return np.column_stack([m[:, 0, 3], m[:, 1, 3], np.arctan2(m[:, 1, 0], m[:, 0, 0])])


def compare(name, start, pairs, measured, information, doubted):
    graph, told, ms = ours(start, pairs, measured, information, doubted)
    poses, error, their_ms = theirs(start, pairs, measured, information, doubted)
    off = np.abs(graph.poses - poses)
    if start.ndim == 2:
        off[:, 2] = np.abs((graph.poses[:, 2] - poses[:, 2] + np.pi) % (2 * np.pi) - np.pi)
    print(f"{name}: strain {told.strain[-1]:.6f}, GTSAM {error:.6f}, poses within {off.max():.1e}, {ms:.0f} ms, GTSAM {their_ms:.0f} ms")
    assert np.isclose(told.strain[-1], error, rtol=1e-6) and off.max() < 1e-3 and told.settled
    return graph


# --- 1. Graphs made up here: a wandering walk with loops, of which one in ten is wrong.
rng = np.random.default_rng(3)
for size, space in [(400, False), (300, True)]:
    turns = (0.02, 0.02, 0.3) if space else (0.3,)
    wide = (0.6, 0.1, 0.1) if space else (0.6, 0.1)
    spread = np.array([0.03] * len(wide) + [0.01] * len(turns))
    steps = rng.normal(size=(size - 1, len(spread))) * np.array([*wide, *turns])
    truth = [np.eye(4)]
    for step in matrices(steps):
        truth.append(truth[-1] @ step)
    truth = np.array(truth)
    loops = np.sort(rng.choice(size, (size // 4, 2)), axis=1)
    loops = loops[loops[:, 1] - loops[:, 0] > 5]
    pairs = np.vstack([np.column_stack([np.arange(size - 1), np.arange(1, size)]), loops])
    doubted = np.arange(len(pairs)) >= size - 1
    wrong = doubted & (rng.random(len(pairs)) < 0.1)
    noise = rng.normal(size=(len(pairs), len(spread))) * spread * np.where(wrong, 60, 1)[:, None]
    measured = np.linalg.inv(truth[pairs[:, 0]]) @ truth[pairs[:, 1]] @ matrices(noise)
    information = np.tile(np.diag(spread**-2), (len(pairs), 1, 1))
    start = [np.eye(4)]
    for step in measured[: size - 1]:
        start.append(start[-1] @ step)
    start = np.array(start)
    given = (start, measured) if space else (flat(start), flat(measured))
    graph = compare("in space" if space else "in the plane", given[0], pairs, given[1], information, doubted)

    # The strain of each edge, worked out again with SciPy.
    now = graph.poses if space else matrices(graph.poses)
    a, b = np.array(graph.pairs).T
    off = np.linalg.inv(measured) @ np.linalg.inv(now[a]) @ now[b]
    vector = Rotation.from_matrix(off[:, :3, :3]).as_rotvec()
    strain = graph.strain()
    if not space:  # a pose's log bends the shift as well, so that is undone
        half = vector[:, 2] / 2
        c, s = half / np.tan(np.where(half == 0, 1, half)) + (half == 0), half
        x, y = off[:, 0, 3], off[:, 1, 3]
        expected = ((c * x + s * y) / 0.03) ** 2 + ((c * y - s * x) / 0.03) ** 2 + (vector[:, 2] / 0.01) ** 2
        assert np.allclose(strain, expected, rtol=1e-6, atol=1e-9)
    # What is strained most is what was made wrong.
    assert strain[wrong].min() > 3 * strain[~wrong].max()

# --- 2. The Manhattan world of 10,000 poses, which comes with GTSAM.
def read(name):
    rows = [line.split()[1:] for line in open(gtsam.findExampleDataFile(name)) if re.match("EDGE", line)]
    rows = np.array(rows, dtype=float)
    pairs, measured, i = rows[:, :2].astype(int), rows[:, 2:5], rows[:, 5:]
    a, b, c, d, e, f = (0, 1, 2, 3, 4, 5) if i[0, 2] == 0 else (0, 1, 4, 2, 5, 3)
    information = i[:, [a, b, c, b, d, e, c, e, f]].reshape(-1, 3, 3)
    step = {(x, y): k for k, (x, y) in enumerate(pairs.tolist())}
    moves, start = matrices(measured), [np.eye(4)]
    for k in range(1, pairs.max() + 1):
        start.append(start[-1] @ (moves[step[k - 1, k]] if (k - 1, k) in step else np.linalg.inv(moves[step[k, k - 1]])))
    return flat(np.array(start)), pairs, measured, information, np.zeros(len(pairs), dtype=bool)


compare("w100", *read("w100.graph"))
compare("w10000", *read("w10000.graph"))

# --- 3. Where a scan lies, against every place in reach.
walls = np.vstack([np.column_stack([np.linspace(a[0], b[0], 200), np.linspace(a[1], b[1], 200)]) for a, b in
                   [((0, 0), (8, 0)), ((8, 0), (8, 6)), ((8, 6), (0, 6)), ((0, 6), (0, 0)), ((3, 0), (3, 2.5)), ((5, 6), (6.5, 4))]])
picture, tree = Picture(walls, cell=0.05, blur=0.1), cKDTree(walls)
took = []
for _ in range(20):
    x, y, turn = rng.uniform((-1, -1, -0.3), (1, 1, 0.3))
    c, s = np.cos(turn), np.sin(turn)
    seen = walls[rng.choice(len(walls), 300, replace=False)] + rng.normal(0, 0.01, (300, 2))
    scan = (seen - (x, y)) @ np.array([[c, -s], [s, c]])
    (poses, fits), ms = timed(lambda: Search(1.2, 0.35).places(scan, picture))
    took.append(ms)
    c, s = np.cos(poses[0, 2]), np.sin(poses[0, 2])
    assert np.linalg.norm(poses[0, :2] - (x, y)) < 0.12 and abs(poses[0, 2] - turn) < 0.03

    # Nothing on a lattice of the same fineness fits better than what it found, but for the picture's cells.
    def fit(angle, shifts):
        c, s = np.cos(angle), np.sin(angle)
        turned = scan @ np.array([[c, s], [-s, c]])
        far, _ = tree.query((turned[None] + shifts[:, None]).reshape(-1, 2), distance_upper_bound=0.5)
        return np.exp(-0.5 * (np.minimum(far, 9) / 0.1) ** 2).reshape(len(shifts), -1).mean(1).max()

    lattice = np.stack(np.meshgrid(*[np.arange(-1.2, 1.21, 0.1)] * 2), -1).reshape(-1, 2)
    best = max(fit(angle, lattice) for angle in np.arange(-0.35, 0.36, 0.05))
    assert fits[0] > best - 0.08
print(f"20 scans of 300 points found, {np.median(took):.1f} ms each")
