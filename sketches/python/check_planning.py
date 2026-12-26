"""The planners against SciPy's Dijkstra on random maps, and how they behave in Python."""

import threading
import time

import numpy as np
from scipy.sparse import coo_array
from scipy.sparse.csgraph import dijkstra

from thunderjaw.planning import AStar, CellMap, DStarLite, NoPlan, Plan, ThetaStar
from thunderjaw.sim import World, generate_office


def graph(blocked):
    """Every move between two free cells whose corner is not cut, with its length."""
    free = ~blocked
    number = np.arange(free.size).reshape(free.shape)
    ends, lengths = [], []
    for by in np.ndindex(*(3,) * free.ndim):
        by = np.array(by) - 1
        if not by.any():
            continue
        part = [by * np.array(keep) for keep in np.ndindex(*(2,) * free.ndim)]
        here = np.argwhere(free)
        there = here + by
        here = here[((there >= 0) & (there < free.shape)).all(axis=1)]
        ok = np.all([free[tuple((here + p).T)] for p in part], axis=0)
        ends.append((number[tuple(here[ok].T)], number[tuple((here[ok] + by).T)]))
        lengths.append(np.full(ok.sum(), np.linalg.norm(by)))
    rows, columns = np.concatenate([e[0] for e in ends]), np.concatenate([e[1] for e in ends])
    return coo_array((np.concatenate(lengths), (rows, columns)), shape=(free.size,) * 2).tocsr()


rng = np.random.default_rng(1)
agreed = none = 0
for shape, rounds in (((90, 120), 25), ((12, 20, 25), 15)):
    for _ in range(rounds):
        blocked = rng.random(shape) < rng.uniform(0.1, 0.42)
        a, b = rng.permutation(np.argwhere(~blocked))[:2]
        far = dijkstra(graph(blocked), indices=np.ravel_multi_index(a, shape))[np.ravel_multi_index(b, shape)]
        room = CellMap(blocked, cell=1.0)
        assert (room.blocked == blocked).all()
        for planner in (AStar(cell=1.0), DStarLite(cell=1.0), ThetaStar(cell=1.0)):
            plan = planner.plan(room, a[::-1] + 0.5, b[::-1] + 0.5)
            if np.isinf(far):
                assert not plan and plan.why == "no_path"
                none += 1
            elif isinstance(planner, ThetaStar):
                assert np.linalg.norm(b - a) - 1e-9 <= plan.length <= far + 1e-9
            else:
                assert abs(plan.length - far) < 1e-9 * far, (plan.length, far)
                agreed += 1
print(f"{agreed} paths as long as SciPy's, {none} times both found none")

# A wrong call says what is wrong.
room = CellMap(np.zeros((10, 10), bool), cell=1.0)
office, start, goal = generate_office(rooms=(4, 3), size=(20.0, 15.0), seed=1)
edge = {"bounds": [(0, 0), (20, 15)]}
for call, words in (
    (lambda: AStar().plan(office, start, goal), "no edge"),
    (lambda: AStar().plan(room, (1, 1, 1), (2, 2, 2)), "axes"),
    (lambda: AStar().plan(room, (1, 1), (2, 2, 2)), "expected 2 numbers"),
    (lambda: AStar().plan("map", (1, 1), (2, 2)), "CellMap"),
    (lambda: AStar().plan(room, (1, 1), (2, 2), node=3), "no option"),
    (lambda: AStar().plan(room, (1, 1), (2, 2), bounds=[(1, 2)]), "two rows"),
    (lambda: CellMap(np.zeros(4, bool)), "2D or 3D"),
):
    try:
        call()
    except (ValueError, TypeError) as error:
        assert words in str(error), error
    else:
        raise AssertionError(words)

# Limits, and a `stop` that fails.
fine = AStar(cell=0.004)
began = time.perf_counter()
late = fine.plan(office, start, goal, **edge, seconds=0.2)
assert late.why == "stopped" and 0.2 <= time.perf_counter() - began < 0.4, (late, time.perf_counter() - began)
assert fine.plan(office, start, goal, **edge, nodes=1000).opened == 1000
event = threading.Event()
threading.Timer(0.1, event.set).start()
assert fine.plan(office, start, goal, **edge, stop=event.is_set).why == "stopped"
try:
    fine.plan(office, start, goal, **edge, stop=lambda: 1 / 0)
except ZeroDivisionError:
    pass
else:
    raise AssertionError("the error is gone")

# While one thread searches, another can change the world, and more searches run side by side.
planner = AStar(cell=0.02)
wanted = planner.plan(office, start, goal, **edge)
assert isinstance(wanted, Plan)
for count in (1, 4):
    lengths = []
    threads = [threading.Thread(target=lambda: lengths.append(planner.plan(office, start, goal, **edge).length)) for _ in range(count)]
    began = time.perf_counter()
    [t.start() for t in threads]
    [t.join() for t in threads]
    print(f"{count} searches in {count} threads: {time.perf_counter() - began:.2f} s")
    assert lengths == [wanted.length] * count

# What asking costs from Python, with a search that is already done.
route = DStarLite(cell=0.1).route()
assert route.replan(office, start, goal, **edge)
began = time.perf_counter()
for _ in range(1000):
    route.replan(office, start, goal, **edge)
print(f"a call that has nothing to do: {(time.perf_counter() - began) * 1000:.0f} us")
assert isinstance(DStarLite().plan(World(), (0, 0), (1, 1), bounds=[(0, 0), (1, 1)]), Plan)
assert isinstance(AStar().plan(room, (1, 1), (11, 1)), NoPlan)
