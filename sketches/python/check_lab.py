"""Compares the lab's statistics with SciPy, and tries what a program in Python can do wrong."""
import json, os, tempfile, threading, time
import numpy as np
from scipy import stats
from thunderjaw import lab, sim
from thunderjaw.core import Transform3

rng = np.random.default_rng(1)

# Ranges of a mean and of a chance, and what a rule lets through.
worst = 0.0
for _ in range(300):
    values = rng.normal(2.0, 3.0, size=int(rng.integers(2, 200)))
    ours = lab.Summary(values)
    theirs = stats.t.interval(0.95, len(values) - 1, loc=values.mean(), scale=stats.sem(values))
    worst = max(worst, np.abs(np.array(ours.range) - theirs).max() / abs(theirs[0]))
print("ranges of a mean agree with SciPy to", worst)
assert worst < 1e-9
worst = 0.0
for _ in range(300):
    of = int(rng.integers(1, 2000)); at_most = int(rng.integers(0, of + 1)); chance = float(rng.uniform(0.0, 1.0)) ** 2
    worst = max(worst, abs(lab.Rule(at_most=at_most, of=of).lets_through(chance) - stats.binom.cdf(at_most, of, chance)))
print("rules agree to", worst)
assert worst < 1e-10
worst = 0.0
for _ in range(60):
    of = int(rng.integers(1, 300)); chance = float(rng.uniform())
    ends = lab.Rule(at_most=of, of=of).check(lambda s, seed: 1.0 if np.random.default_rng(seed).uniform() > chance else (_ for _ in ()).throw(lab.Failed("no")), first=1)
    theirs = stats.binomtest(len(ends.failures), of).proportion_ci(method="exact")
    worst = max(worst, abs(ends.chance[0] - theirs.low), abs(ends.chance[1] - theirs.high))
print("ranges of a chance agree to", worst)
assert worst < 1e-10

space = {"x": lab.real(0.0, 1.0), "way": ["a", "b"], "n": lab.whole(1, 5), "on": [True, False]}
def experiment(**more):
    return lab.Experiment("check", space, lab.least("score"), **{"seeds": 3, "budget": 90, "fresh": 5, **more})
def objective(setting, seed):
    assert isinstance(setting["on"], bool) and isinstance(setting["n"], int) and isinstance(setting["way"], str)
    return (setting["x"] - 0.3) ** 2 + (setting["way"] == "a") + abs(setting["n"] - 2) + (not setting["on"]) + 0.01 * (seed % 3)

best = experiment(search=lab.Bayes(), budget=180).run(objective).best
print(best)
assert best["way"] == "b" and best["n"] == 2 and best["on"] is True and abs(best["x"] - 0.3) < 0.05

# The same results on any number of threads, and from a record.
with tempfile.TemporaryDirectory() as folder:
    path = os.path.join(folder, "a.jsonl")
    one = experiment().run(objective, record=path)
    many = experiment().run(objective, threads=5)
    for name, column in one.table().items():
        assert np.array_equal(column, many.table()[name]), name
        assert np.array_equal(column, lab.Results.load(path).table()[name]), name
    lines = [json.loads(line) for line in open(path)]
    assert lines[1].keys() == {"trial", "seed", "setting", "scores"} and len(lines) == 1 + len(one.table()["seed"])
    # Another search is another experiment, and does not go on with this record.
    try: experiment(search=lab.Grid(steps=2)).run(objective, record=path); assert False
    except ValueError as error: assert "another experiment" in str(error)
    file = os.path.join(folder, "e.toml")
    experiment(start=best).save(file)
    assert lab.Experiment.load(file) == experiment(start=best)

# A mistake in the function stops everything and comes out as itself, from any thread.
class Mine(Exception): pass
def broken(setting, seed):
    if seed == 2: raise Mine("here")
    return 1.0
for threads in (1, 4):
    try: experiment().run(broken, threads=threads); assert False
    except Mine as error: assert str(error) == "here"
# A run that failed is a result.
def falls(setting, seed):
    if setting["way"] == "a": raise lab.Failed("fell over")
    return {"score": setting["x"], "time": 3}
results = experiment().run(falls)
table = results.table()
assert results.best["way"] == "b" and np.array_equal(table["failed"], table["way"] == "a") and np.isnan(table["time"][table["failed"]]).all()
for wrong, text in [(lambda s, k: "good", "an objective gives a number, or a dict"), (lambda s, k: {"score": "good"}, "an objective gives a number, or a dict")]:
    try: experiment().run(wrong); assert False
    except TypeError as error: assert text in str(error), error
try: lab.Experiment("", {"way": "ab"}, lab.least("score")); assert False
except TypeError as error: assert "a list of words" in str(error)

# It can be stopped, and says how far it is.
stopped = experiment().run(objective, watch=lambda done, budget: done < 10)
assert stopped.stopped and len(stopped.table()["seed"]) == 10
def interrupt(setting, seed):
    if seed == 1: raise KeyboardInterrupt
    return 1.0
try: experiment().run(interrupt); assert False
except KeyboardInterrupt: pass

# Several goals.
two = lab.Experiment("two", {"x": lab.real(0.0, 1.0), "y": lab.real(0.0, 1.0)}, [lab.most("room"), lab.least("time")], search=lab.Pareto(), seeds=1, budget=40)
front = two.run(lambda s, seed: {"room": s["x"] - s["y"], "time": s["x"] ** 2 + s["y"]}).front
print(len(front), "settings on the front")
assert len(front) > 8 and all(front[i][1]["room"] >= front[i + 1][1]["room"] for i in range(len(front) - 1))

# What threads are worth: nothing in plain Python, and a lot when the time goes into Thunderjaw.
def plain(setting, seed):
    return sum(i * i for i in range(20_000)) * 0.0 + setting["x"]
def simulated(setting, seed):
    s = sim.Simulation(sim.World(), step=0.002, seed=seed)
    s.add_robot("rover", sim.DiffDrive(), start=Transform3.identity()).mount("lidar", sim.Lidar2(beams=361), hz=50)
    s.run(seconds=2.0)
    return setting["x"]
for name, function in [("plain Python", plain), ("the simulator", simulated)]:
    took = []
    for threads in (1, 4):
        begin = time.perf_counter()
        experiment(budget=240, seeds=4, fresh=0).run(function, threads=threads)
        took.append(time.perf_counter() - begin)
    print(f"{name}: {took[0]:.2f} s on one thread, {took[1]:.2f} s on four")
begin = time.perf_counter()
experiment(budget=6000, seeds=4, fresh=0).run(lambda s, seed: s["x"])
print(f"the lab itself: {(time.perf_counter() - begin) / 6000 * 1e6:.1f} us a run")
