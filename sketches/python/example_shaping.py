"""Six planners race through one office, and every path is made ready to drive."""

import numpy as np

from thunderjaw.planning import (
    AStar,
    CellMap,
    DStarLite,
    Inflated,
    Prm,
    Roadmap,
    Rrt,
    RrtStar,
    Smooth,
    SpeedLimits,
    ThetaStar,
)
from thunderjaw.sim import generate_office

office, start, goal = generate_office(rooms=(4, 3), size=(30.0, 20.0), seed=1)
everywhere = [(0, 0), (30, 20)]
world = Inflated(office, radius=0.3, margin=0.1)  # a round robot that likes 10 cm of room
robot = SpeedLimits(top=1.0, speed_up=0.5, slow_down=0.5)

planners = [AStar(cell=0.1), ThetaStar(cell=0.1), DStarLite(cell=0.1), Rrt(seed=1), RrtStar(seed=1), Prm(seed=1)]
for planner in planners:
    plan = planner.plan(world, start, goal, bounds=everywhere)
    before = robot.along(plan.path())
    after = robot.along(Smooth().path(plan, robot, world))
    print(f"{type(planner).__name__:10} {before.length:5.1f} m in {before.duration:5.1f} s, smoothed {after.length:.1f} m in {after.duration:.1f} s")

# What a tracker gets: a place, a heading and a speed every 5 cm at most.
print(after.positions.shape, after.yaws.shape, f"{after.speeds.max():.2f} m/s at most")

# RRT* can be stopped whenever somebody needs an answer, and goes on from there.
route = RrtStar(samples=4000, seed=2).route()
while True:
    plan = route.replan(world, start, goal, bounds=everywhere, nodes=1000)
    print(f"RRT*: {plan.length:.2f} m so far" if plan else "RRT*: nothing yet")
    if plan and plan.early is None:
        break

# One roadmap for many robots.
roads = Roadmap(Prm(samples=3000), world, everywhere)
ways = [roads.plan(world, start, place, bounds=everywhere) for place in [(3.0, 3.0), (14.0, 17.0), (27.0, 3.0)]]
print(f"{len(roads)} places, {len(roads.roads)} roads:", ", ".join(f"{way.length:.1f} m" if way else way.why for way in ways))

# A drawn map, with a door that is too narrow for a wide robot.
room = np.zeros((60, 80), bool)
room[:, 40] = True
room[8:14, 40] = room[45:57, 40] = False  # 0.6 m and 1.2 m
for radius in (0.25, 0.35):
    plan = AStar(cell=0.05).plan(Inflated(CellMap(room), radius), (2, 1), (6, 1))
    print(f"radius {radius} m: {plan.length:.1f} m")
