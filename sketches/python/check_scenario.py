import os, pickle, sys, tempfile, time, tomllib
os.chdir(tempfile.mkdtemp())
source = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "example_scenario.py")).read()
exec(source)
import numpy as np
assert parted.what == "readings" and verdict.passed and verdict and [r.name for r in verdict.results] == ["gets there", "touches nothing", "wheels stay close"]
scenario.seed = 7
assert log.scenario == scenario and pickle.loads(pickle.dumps(scenario)) == scenario
assert positions.shape == (401, 3) and abs(positions[-1][0] - 3.0) < 1e-9 and times[-1] == 8.0
assert entry.report.time == 5.0 and entry.poses["rover"].translation[0] > 2.3 and entry.notes[0][0] == "wheel error"
print(len(open("route.toml").read()), "bytes of TOML", os.path.getsize("route.tjlog"), "log", os.path.getsize("route.mcap"), "mcap")
data = tomllib.loads(scenario.to_toml())
print(data["robots"][0]["sensors"][1]["sensor"], data["script"])
for bad in [lambda: sim.Scenario.from_toml("format = 1\nseeed = 3"), lambda: run.robot("rovr"), lambda: scenario.cue(1.0, "rover", "jump"),
            lambda: scenario.add_robot("x", sim.KinematicRobot()), lambda: scenario.expect("x", sim.note("y"), when="never")]:
    try: bad(); raise SystemExit("not refused")
    except (ValueError, TypeError) as error: print(type(error).__name__, error)
scenario.expect("no script reaches this", sim.note("never"), at_most=1.0)
assert not sim.Run(scenario).finish()
# A sensor of one's own on a run, and the log still repeats.
class Height(sim.Sensor):
    def sense(self, scene, noise): return 1.5
run = sim.Run(sim.Scenario.load("route.toml"))
height = run.robot("rover").mount("height", Height(), hz=10)
run.record("own.tjlog", truth_every=0.1, readings=False)
report = run.advance(1.0); assert len(report.readings_of(height)) == 10
assert run.simulation.time == 1.0
run.simulation.run(1.0); run.finish()
own = sim.Replay("own.tjlog")
assert own.rerun() is None
assert own.compare(sim.Replay("route.tjlog")) is None and own.compare(own) is None
t = time.perf_counter(); n = sum(1 for _ in sim.Replay("route.tjlog")); print(n, "entries in", round((time.perf_counter() - t) * 1e3, 1), "ms")
t = time.perf_counter(); scenario.seed = 1; [sim.Run(scenario).finish() for _ in range(20)]; print("a run of 8 s takes", round((time.perf_counter() - t) / 20 * 1e3, 2), "ms")
# goals
s = sim.Scenario(duration=1.0); s.add_robot("rover", sim.Omni()); s.cue(0.5, "rover", sim.At(1.0, 2.0, 0.5))
try: sim.Run(s).finish(); raise SystemExit("not refused")
except ValueError as error: print(error)
print(sim.Run(s).advance(1.0).asked)
from concurrent.futures import ProcessPoolExecutor
