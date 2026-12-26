"""A robot that maps an office it has never seen, comes back, and later finds itself on that map."""

import numpy as np

from thunderjaw import sim
from thunderjaw.control import PurePursuit
from thunderjaw.core import Transform3, VelocityCommand
from thunderjaw.mapping import DistanceField
from thunderjaw.nav import Goal, Navigator
from thunderjaw.planning import DStarLite
from thunderjaw.slam import Localizer, Place, PoseGraph, Rig, Slam2d, Solve

office, start, goal = sim.generate_office(rooms=(4, 3), size=(30.0, 20.0), seed=1)
eye = Transform3.from_translation(0.1, 0.0, 0.4)


def robot(at, seed):
    simulation = sim.Simulation(office, step=0.005, seed=seed)
    rover = simulation.add_robot("rover", sim.DiffDrive(), at)
    lidar = rover.mount("lidar", sim.Lidar2(), hz=10, at=eye)
    wheels = rover.mount("wheels", sim.WheelOdometry(), hz=50)
    return simulation, rover, (lidar, wheels, rover.mount("imu", sim.Imu(), hz=100))


# --- 1. a map of an unknown place, and the way there and back on it
slam = Slam2d(Rig(lidar=eye))
survey = slam.start()
simulation, rover, senses = robot(Transform3.from_translation(*start, 0.0), seed=1)

# The map begins where the robot stands at its first scan, so it waits for that one.
while len(survey.graph) == 0:
    for reading in simulation.run(0.005).readings_of(*senses):
        slam.hear(survey, reading)
home = rover.pose

# Nobody knows how far the place goes, so the bounds are wide.
area = [(-36, -36), (36, 36)]
field = DistanceField(survey.map.hopeful(), reach=1.0, bounds=area)
navigator = Navigator(DStarLite(cell=0.1), PurePursuit(), radius=0.3, bounds=area)
loops, off = 0, []
for target in home.inverse().to_parent([*goal, 0.0])[:2], (0.0, 0.0):
    trip, changed = navigator.start(Goal(target)), []
    while not trip.is_over and simulation.time < 200:
        rover.drive(navigator.step(trip, survey.pose, field, 0.02, changed=changed))
        changed = []
        for reading in simulation.run(0.02).readings_of(*senses):
            news = slam.hear(survey, reading)
            if len(news.changed):
                field.update(survey.map.hopeful(), news.changed)
                changed.extend(news.changed)
            loops += news.closed is not None
        truth = home.inverse() * rover.pose
        off.append(np.linalg.norm(survey.pose.translation - truth.translation))
    print(f"{trip.state} after {simulation.time:.0f} s, {off[-1] * 100:.1f} cm off")
graph = survey.graph
print(f"{len(graph)} poses, {len(graph.pairs)} edges, {loops} closed loops, at most {max(off) * 100:.1f} cm off")

# Everything is an array, so a picture is two lines.
states, box = survey.map.states()
# plt.imshow(states, origin="lower", extent=box.T.ravel()); plt.plot(*graph.poses[:, :2].T)

# --- 2. the next morning: switched on somewhere on the way, with yesterday's map
place = Place(survey.map, radius=0.3)
localizer = Localizer(Rig(lidar=eye))
somewhere = home * Transform3.from_translation(*graph.poses[len(graph) // 4, :2], 0.0)
simulation, rover, senses = robot(somewhere, seed=2)
tracked = localizer.start(place)  # with neither a pose nor a hint
rover.drive(VelocityCommand(forward=0.2, turn=0.3))
for reading in simulation.run(8.0).readings_of(*senses):
    fits = localizer.hear(place, tracked, reading)
found = localizer.located(tracked)
truth = home.inverse() * rover.pose
missed = np.linalg.norm(found.pose.translation - truth.translation)
print(f"found itself to within {missed * 100:.1f} cm, with {found.sure:.0%} of its guesses there")
guesses, weights = tracked.guesses  # to draw them

# --- 3. a pose graph of your own: a square of four sides, with a turn measured wrong
side = [2.0, 0.0, np.pi / 2]
square = PoseGraph([(0, 0, 0), (2, 0, 1.7), (1.7, 2, 3.4), (-0.4, 1.7, 5.1)])
square.add([(0, 1), (1, 2), (2, 3)], [(2.0, 0.0, 1.7)] * 3, np.diag([400, 400, 100]))
square.add([(3, 0)], [side], np.diag([400, 400, 100]), doubted=True)
told = Solve().run(square)
print(f"strain {told.strain[0]:.1f} -> {told.strain[-1]:.2f}, corners {square.poses[:, :2].round(2).tolist()}")

# --- checks
assert trip.state == "arrived" and off[-1] < 0.1 and max(off) < 0.5
assert missed < 0.08 and guesses.shape[1] == 3 and np.isclose(weights.sum(), 1)
assert told.settled and told.strain[-1] < told.strain[0]
