import numpy as np

from thunderjaw import sim
from thunderjaw.core import Transform3, VelocityCommand
from thunderjaw.filters import ConstantVelocity
from thunderjaw.tracking import Hungarian, Score, Tracker, Tracks

simulation = sim.Simulation(sim.World(), step=0.01, seed=3)
rover = simulation.add_robot("rover", sim.DiffDrive(), start=Transform3.identity())
detector = sim.Detector(range=20.0, detects=0.9, false_alarms=10.0, noise=0.1)
mount = Transform3.from_translation(0.2, 0.0, 1.0)
radar = rover.mount("radar", detector, hz=10, at=mount)
for i in range(6):
    simulation.add_target((2.0 * i - 5.0, 3.0 - i, 0.0), (0.6 - 0.2 * i, 0.4, 0.0), push=0.05)

tracker = Tracker(ConstantVelocity(2, wander=0.3), clutter=detector.clutter)
tracks = Tracks()
score = Score(within=1.0)
trails = {}

rover.drive(VelocityCommand(forward=0.5, turn=0.3))
while simulation.time < 20.0:
    for seen in simulation.run(seconds=0.01).readings_of(radar):
        # The tracks live in the world, so the detections have to get there first.
        world_to_radar = rover.pose * mount
        found = [detection.to_parent(world_to_radar) for detection in seen.value]
        tracks, ids = tracker.step(tracks, seen.time, found)
        for object in tracks.objects:
            trails.setdefault(object.id, []).append(object.position)
        if seen.time > 1.0:
            score.add(dict(enumerate(simulation.targets)), tracks.objects)

print(f"{score.swaps} swaps, {score.missed} missed, {score.ghosts} ghosts, {score.error:.2f} m off")

# The solver on its own: three robots share out four places to go.
robots = np.array([[0.0, 0.0], [5.0, 0.0], [0.0, 5.0]])
places = np.array([[1.0, 1.0], [6.0, 0.0], [4.0, 1.0], [0.0, 9.0]])
costs = np.linalg.norm(robots[:, None] - places, axis=2)
who, where = Hungarian().solve(costs)
costs[who, where].sum()  # as short as it gets, in total

# --- checks
print(len(trails), "numbers were confirmed;", [len(t) for t in trails.values()], "steps each")
print("who", who, "where", where, "total", costs[who, where].sum())
assert score.missed == 0 and score.swaps == 0 and score.error < 0.12
assert len(tracks.objects) == 6 and set(who) == {0, 1, 2}
