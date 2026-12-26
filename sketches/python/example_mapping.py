"""A robot that finds its way through an office it has never seen, and a map in three dimensions."""

import numpy as np

from thunderjaw import sim
from thunderjaw.cloud import ToScan
from thunderjaw.control import PurePursuit
from thunderjaw.core import Transform3
from thunderjaw.mapping import DistanceField, MapSettings, OccupancyGrid, VoxelMap
from thunderjaw.nav import Goal, Navigator
from thunderjaw.planning import AStar, DStarLite, Inflated, ThetaStar

# --- 1. into the unknown
office, start, goal = sim.generate_office(rooms=(4, 3), size=(30.0, 20.0), seed=1)
area = [(0, 0), (30, 20)]

simulation = sim.Simulation(office, step=0.005, seed=1)
rover = simulation.add_robot("rover", sim.DiffDrive(), Transform3.from_translation(*start, 0.0))
eye = Transform3.from_translation(0.1, 0.0, 0.4)
lidar = rover.mount("lidar", sim.Lidar2(), hz=10, at=eye)

grid = OccupancyGrid(MapSettings(cell=0.05))
hoped = grid.hopeful()  # what nobody has seen is free, or there would be no way
field = DistanceField(hoped, reach=1.0, bounds=area)
navigator = Navigator(DStarLite(cell=0.1), PurePursuit(), radius=0.3, bounds=area)
trip = navigator.start(Goal(goal))

changed, driven = [], 0.0
while not trip.is_over and simulation.time < 200:
    before = rover.pose
    rover.drive(navigator.step(trip, before, field, 0.02, changed=changed))
    changed = []
    for scan in simulation.run(0.02).readings_of(lidar):
        # Here the simulator says where the lidar is. In chunk 18 the robot finds out by itself.
        new = grid.add_scan(scan.value, rover.pose * eye)
        field.update(hoped, new)
        changed.extend(new)
    driven += np.linalg.norm(rover.pose.translation - before.translation)
print(f"{trip.state} after {simulation.time:.0f} s and {driven:.1f} m, with {trip.searches} searches")

# The map is an array: -1 where nobody looked, 0 free, 1 occupied. Row 0 is the lowest y.
states, box = grid.states()
seen = (states >= 0).mean()
print(f"{seen:.0%} of {states.shape} cells seen")
# plt.imshow(states, origin="lower", extent=box.T.ravel())

# What it would have done, had it known the place.
best = ThetaStar(cell=0.1).plan(Inflated(office, 0.3), start, goal, bounds=area)
print(f"the shortest way is {best.length:.1f} m")
now = AStar(cell=0.1).plan(Inflated(grid, 0.3), start, goal, bounds=area)  # on what it knows for sure

# Which way leads off a wall, and how far it is.
far, away = field.slope([rover.pose.translation[:2]])

# --- 2. in three dimensions
hall = sim.World()
hall.add_box((8, 0.2, 2.4), Transform3.from_translation(4, 5, 1.2))
hall.add_box((1.0, 2.0, 0.06), Transform3.from_translation(5, 2, 0.95))  # a table top
flyer = sim.Simulation(hall, step=0.01, seed=2)
drone = flyer.add_robot("drone", sim.Quadrotor(), Transform3.from_translation(1, 1, 0.5))
rings = drone.mount("rings", sim.Lidar3(), hz=10)

space, flat = VoxelMap(MapSettings(cell=0.1)), OccupancyGrid(MapSettings(cell=0.1))
for cloud in flyer.run(1.0).readings_of(rings):
    space.add_cloud(cloud.value, drone.pose)
    level = Transform3.from_translation(0, 0, drone.pose.translation[2])
    flat.add_scan(ToScan().scan(cloud.value, level), Transform3.from_translation(*drone.pose.translation[:2], 0))
under = space.flatten(0.15, 0.8)  # a robot 0.8 m high fits under the table
over = AStar(cell=0.2).plan(Inflated(space.hopeful(), 0.25), (1, 1, 0.5), (7, 2, 1.6), bounds=[(0, 0, 0.3), (8, 4.5, 2.2)])

# --- 3. a floor plan that somebody drew
plan = np.zeros((40, 60), dtype=np.int8)
plan[20, :45] = 1
drawn = OccupancyGrid(MapSettings(cell=0.1))
drawn.draw(plan)
way = AStar(cell=0.1).plan(Inflated(drawn, 0.2), (1, 1), (1, 3))

# --- checks
assert trip.state == "arrived" and driven < 1.35 * best.length and best and now
assert np.linalg.norm(rover.pose.translation[:2] - goal) < 0.15
fresh = DistanceField(hoped, reach=1.0, bounds=area)
assert np.array_equal(fresh.distances, field.distances)
walls = np.argwhere(states == 1)[:, ::-1] * 0.05 + box[0] + 0.025
here = rover.pose.translation[:2]
nearest = np.linalg.norm((np.abs(walls - here) - 0.025).clip(0), axis=1).min()
assert np.isclose(field.clearance([here])[0], min(nearest, 1.0), atol=0.036) and grid.clearance([here])[0] <= nearest + 1e-9
assert abs(far[0] - min(nearest, 1.0)) < 0.03
edge = np.array([(4.55, y, 0.95) for y in np.arange(1.05, 2.5, 0.1)])
assert (space.chance(edge) > 0.65).all() and space.chance([(1.05, 3, 0.55)]) < 0.45
assert (under.chance(edge[:, :2]) < 0.45).all() and (space.flatten(0.15, 1.2).chance(edge[:, :2]) > 0.65).all()
assert flat.states()[0].max() == 1
assert over and over.points[:, 2].max() > 1.0
assert way and way.points[:, 0].max() > 4.6 and np.array_equal(drawn.states([(0, 0), (6, 4)])[0], plan)
for wrong in (lambda: OccupancyGrid(MapSettings(hit=0.4)), lambda: DistanceField(office), lambda: drawn.draw(plan, low=(0.03, 0)), lambda: AStar().plan(grid, (0, 0, 0), (1, 1, 1))):
    try:
        wrong()
    except ValueError as error:
        print("refused:", error)
    else:
        raise AssertionError("this should have been refused")
