"""Checks the Python side of tracking, and the solvers against SciPy."""

import time

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.stats import chi2

from thunderjaw import sim
from thunderjaw.core import Detection, Transform3
from thunderjaw.filters import (
    ConstantAcceleration,
    ConstantVelocity,
    CoordinatedTurn,
    Ekf,
    Gaussian,
    KalmanFilter,
    ParticleFilter,
    Position,
    Ukf,
)
from thunderjaw.tracking import Greedy, Hungarian, Tracker, Tracks, gate


def raises(kind, words, call):
    try:
        call()
    except kind as error:
        assert words in str(error), error
        return
    raise AssertionError(f"nothing was raised for {words}")


rng = np.random.default_rng(1)

# --- the solver against SciPy, on every shape and with forbidden pairs
worst, greedy_worse, tried = 0.0, 0, 0
for _ in range(2000):
    shape = rng.integers(1, 60, 2)
    costs = rng.uniform(-1, 1, shape) if rng.random() < 0.5 else rng.integers(0, 6, shape).astype(float)
    ours, theirs = Hungarian().solve(costs), linear_sum_assignment(costs)
    assert len(ours[0]) == min(shape) == len(set(ours[1]))
    worst = max(worst, abs(costs[ours].sum() - costs[theirs].sum()))
    greedy_worse += costs[Greedy().solve(costs)].sum() > costs[theirs].sum() + 1e-9
    tried += 1
    # SciPy has no price for going without. A spare column for each row says the same.
    skip = 0.3
    with_spares = np.hstack([costs, np.full((shape[0], shape[0]), skip)])
    row, column = linear_sum_assignment(with_spares)
    pairs = Hungarian().solve(costs, skip=skip)
    total = costs[pairs].sum() + skip * (shape[0] - len(pairs[0]))
    worst = max(worst, abs(total - with_spares[row, column].sum()))
print(f"against SciPy on {tried} problems: totals apart by {worst:.1e}; greedy was worse in {greedy_worse / tried:.0%}")
assert worst < 1e-10
big = rng.uniform(0, 1, (1000, 1000))
for name, solve in [("ours", Hungarian().solve), ("SciPy", linear_sum_assignment)]:
    start = time.perf_counter()
    pairs = solve(big)
    print(f"1000 by 1000, {name}: {(time.perf_counter() - start) * 1e3:.0f} ms, total {big[pairs].sum():.6f}")
assert len(Hungarian().solve(np.full((3, 2), np.inf))[0]) == 0
assert len(Hungarian().solve(np.zeros((0, 3)))[0]) == 0

# --- gates against SciPy
off = max(abs(gate(p, n) - chi2.ppf(p, n)) for p in [0.5, 0.9, 0.99, 0.999, 0.9999] for n in range(1, 10))
print(f"gates apart by {off:.1e}")
assert off < 1e-9

# --- one target alone: the tracker is then a plain filter
seen = [Detection([0.1 * i + rng.normal(0, 0.1), rng.normal(0, 0.1), 0.0], np.eye(3) * 0.01) for i in range(50)]
model = ConstantVelocity(2, wander=0.3)
tracker, tracks = Tracker(model), Tracks()
belief = Gaussian([*seen[0].position[:2], 0, 0], np.diag([0.01, 0.01, 9, 9]))
for i, detection in enumerate(seen):
    before = tracks
    tracks, ids = tracker.step(tracks, 0.1 * i, [detection])
    assert ids == [1] and len(before) == (i > 0)
    if i:
        belief = KalmanFilter().predict(belief, model, dt=0.1)
        belief, _ = KalmanFilter().update(belief, Position(np.eye(2) * 0.01), detection.position[:2])
print(f"one target: the track and a plain filter are apart by {np.abs(tracks[0].belief.mean - belief.mean).max():.1e}")
assert np.allclose(tracks[0].belief.mean, belief.mean, atol=1e-12) and np.allclose(tracks[0].belief.covariance, belief.covariance, atol=1e-12)
assert np.allclose(tracks.objects[0].velocity[:2], belief.mean[2:]) and tracks[0].status == "confirmed"

# --- every model with every filter, in 2 and 3 dimensions
simulation = sim.Simulation(sim.World(), step=0.01, seed=4)
post = simulation.add_robot("post", sim.Omni(), start=Transform3.identity())
detector = sim.Detector(false_alarms=5.0)
mount = Transform3.from_translation(0.0, 0.0, 1.0)
radar = post.mount("radar", detector, hz=10, at=mount)
for i in range(4):
    simulation.add_target((3.0 * i - 5.0, 2.0 * i - 3.0, 0.5 * i), (0.4 - 0.2 * i, 0.3, 0.0), turn=0.1, push=0.1)
scans = [(r.time, [d.to_parent(mount) for d in r.value]) for _ in range(2000) for r in simulation.run(seconds=0.01).readings_of(radar)]
for model in [ConstantVelocity(2, wander=0.3), ConstantVelocity(3, wander=0.3), ConstantAcceleration(2, wander=0.5), ConstantAcceleration(3, wander=0.5), CoordinatedTurn(wander=0.2, turn_wander=0.1)]:
    for filter in [Ekf(), Ukf(), ParticleFilter(300)]:
        tracker, tracks, spent = Tracker(model, filter=filter, solver=Hungarian(), clutter=detector.clutter), Tracks(), 0.0
        for at, detections in scans:
            start = time.perf_counter()
            tracks, ids = tracker.step(tracks, at, detections)
            spent += time.perf_counter() - start
        apart = [min(np.linalg.norm(o.position[:2] - truth[:2]) for o in tracks.objects) for truth in simulation.targets]
        print(f"{type(model).__name__:<21} {type(filter).__name__:<15} {len(tracks.objects)} objects, {max(apart):.2f} m off at most, {spent / len(scans) * 1e6:6.0f} us a step")
        assert len(tracks.objects) in (4, 5) and max(apart) < (0.8 if isinstance(filter, ParticleFilter) else 0.3)

# --- mistakes
raises(TypeError, "another model or filter", lambda: Tracker(ConstantAcceleration(3, wander=1)).step(Tracker(ConstantVelocity(2, wander=1)).step(Tracks(), 0.0, [])[0], 1.0, []))
raises(ValueError, "older", lambda: tracker.step(tracks, 1.0, []))
raises(ValueError, "detection 1", lambda: tracker.step(tracks, 99.0, [seen[0], Detection([np.nan, 0, 0], np.eye(3))]))
raises(ValueError, "clutter must be above 0", lambda: Tracker(model, clutter=0.0).step(Tracks(), 0.0, []))
raises(ValueError, "2 or 3 dimensions", lambda: Tracker(ConstantVelocity(1, wander=1)))
raises(TypeError, "a tracker takes Ekf", lambda: Tracker(model, filter=KalmanFilter()))
raises(TypeError, "a tracker takes ConstantVelocity", lambda: Tracker(object()))
raises(TypeError, "Hungarian or Greedy", lambda: Tracker(model, solver=1))
raises(ValueError, "3 rows and 3 columns", lambda: Detection([0, 0, 0], np.eye(2)))
print("all fine")
