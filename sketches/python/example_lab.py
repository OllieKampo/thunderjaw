from functools import cache

from thunderjaw import lab, sim
from thunderjaw.core import Transform3
from thunderjaw.filters import ConstantVelocity
from thunderjaw.tracking import Score, Tracker, Tracks

detector = sim.Detector(range=20.0, detects=0.9, false_alarms=30.0, noise=0.1)


@cache  # every setting gets the same seeds, so each of these is made once
def watch(seed):
    simulation = sim.Simulation(sim.World(), step=0.02, seed=seed)
    post = simulation.add_robot("post", sim.Omni(), start=Transform3.identity())
    radar = post.mount("radar", detector, hz=10)
    for i in range(8):
        simulation.add_target((2.0 * i - 7.0, 3.0 - i, 0.0), (0.6 - 0.2 * i, 0.4, 0.0), push=0.3)
    seen = []
    while simulation.time < 10.0:
        for reading in simulation.run(seconds=0.1).readings_of(radar):
            seen.append((reading.time, reading.value, dict(enumerate(simulation.targets))))
    return seen


def follow(setting, seed):
    model = ConstantVelocity(2, wander=setting["wander"])
    tracker = Tracker(model, gate=1.0 - setting["refused"], clutter=detector.clutter)
    tracks, score = Tracks(), Score(within=1.0)
    for time, detections, truth in watch(seed):
        tracks, _ = tracker.step(tracks, time, detections)
        if time > 1.0:
            score.add(truth, tracks.objects)
    return {"swaps": score.swaps, "error": score.error}


experiment = lab.Experiment(
    "tracker",
    space={"wander": lab.log(0.03, 10.0), "refused": lab.log(1e-5, 0.1)},
    goals=lab.least("error"),
    limits=[lab.limit("swaps", at_most=0.2, over="mean")],
    start={"wander": 3.0, "refused": 0.01},  # what is used today
    search=lab.Bayes(),
    seeds=10, budget=300, fresh=30,
)
results = experiment.run(follow, record="tracker.jsonl")
results.best           # {'refused': ..., 'wander': ...}
print(results.gain)    # start against the best, on 30 seeds that the search never saw
results.at_the_edge    # ['refused']: a better value may lie outside the range
results.table()        # one row for each run, ready for a data frame

# A scenario can be tuned as it is. Its runs are all Rust, so they get every core.
scenario = sim.Scenario.load("../scenarios/route.toml")
speed = "scenario.script.0.order.velocity.forward"
fastest = lab.Experiment("route", space={speed: lab.real(0.2, 1.0)}, goals=lab.least("gets there"),
                         search=lab.Grid(steps=17), seeds=1, budget=17, fresh=0)
fastest.run(scenario).best

# And it can be accepted: at most 3 failures in 100 on seeds nobody has tuned on.
rule = lab.Rule(at_most=3, of=100)
rule.lets_through(0.06)  # 0.14: one in seven that fail six times in a hundred still gets through
accepted = rule.check(scenario, first=5_000)

# --- checks
print(results.best, len(results), "settings;", fastest.run(scenario).best, accepted.passed, accepted.runs, accepted.chance)
assert accepted.passed and results.at_the_edge == ['refused'] and results.gain.sure and results.gain.after < results.gain.before
assert 0.05 < results.best["wander"] < 1.5
assert abs(rule.lets_through(0.06) - 0.14302) < 1e-5
