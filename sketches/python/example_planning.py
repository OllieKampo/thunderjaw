"""Three planners on a drawn map, a wall that appears on the way, and an office."""

import numpy as np

from thunderjaw.planning import AStar, CellMap, DStarLite, NoPlan, Plan, ThetaStar
from thunderjaw.sim import generate_office

DRAWN = """
....................
.......####.........
..........#.........
..........#....#####
...####...#.........
......#.............
......#.........#...
......#####.....#...
................#...
"""

blocked = np.array([[cell == "#" for cell in row] for row in DRAWN.split()])[::-1]
room = CellMap(blocked, cell=0.5)
start, goal = (0.25, 0.25), (9.6, 4.3)

for planner in (AStar(cell=0.25), ThetaStar(cell=0.25), DStarLite(cell=0.25)):
    plan = planner.plan(room, start, goal, steps=True)
    print(f"{type(planner).__name__:10} {plan.length:5.2f} m, {plan.opened} nodes opened, {len(plan.points) - 2} turns")
    assert len(plan.steps) == plan.opened

# A robot drives, and a wall appears across its way.
route = DStarLite(cell=0.25).route()
first = route.replan(room, start, goal)
wall = room.fill((6.0, 0.0), (6.4, 3.4))
again = route.replan(room, first.points[1], goal, changed=[wall])
fresh = AStar(cell=0.25).plan(room, first.points[1], goal)
print(f"repaired: {again.length:.2f} m with {again.opened} nodes, from the beginning {fresh.length:.2f} m with {fresh.opened}")
assert np.isclose(again.length, fresh.length)

# In a simulator world, with every way it can end.
office, start, goal = generate_office(rooms=(4, 3), size=(20.0, 15.0), seed=1)
everywhere = [(0, 0), (20, 15)]
for name, limits in {"free": {}, "short": {"nodes": 500}, "outside": {"goal": (25, 3)}}.items():
    match AStar(cell=0.1).plan(office, start, **{"goal": goal, "bounds": everywhere} | limits):
        case Plan(length=length, opened=opened):
            print(f"{name}: {length:.1f} m, {opened} nodes")
        case NoPlan(why="budget", toward=toward):
            print(f"{name}: the budget ran out {toward.length:.1f} m along")
        case NoPlan(why=why):
            print(f"{name}: {why}")

# The same planners fly: three numbers instead of two.
flown = ThetaStar(cell=0.25).plan(office, (*start, 0.5), (*goal, 1.5), bounds=[(0, 0, 0.2), (20, 15, 3)])
over = "over" if flown.points[:, 2].max() > 2.0 else "between"
print(f"flying: {flown.length:.1f} m, {over} the walls")
