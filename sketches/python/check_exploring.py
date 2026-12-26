"""Our frontiers against Yamauchi's own definition, worked out with SciPy."""

import numpy as np
from scipy import ndimage
from scipy.sparse import coo_array
from scipy.sparse.csgraph import dijkstra

from thunderjaw import sim
from thunderjaw.core import Transform3
from thunderjaw.mapping import DistanceField, OccupancyGrid
from thunderjaw.nav import Explorer

CELL, RADIUS = 0.05, 0.3
eye = Transform3.from_translation(0.0, 0.0, 0.45)
ours_all, missed, extra, close, off = 0, 0, 0, np.inf, []
for seed in (0, 1, 3, 5, 7, 8):
    office, start, goal = sim.generate_office(rooms=(4, 3), size=(30.0, 20.0), seed=seed)
    s = sim.Simulation(office, seed=seed)
    rover = s.add_robot("rover", sim.DiffDrive(), Transform3.from_translation(*start, 0.0))
    lidar = rover.mount("lidar", sim.Lidar2(), hz=10, at=eye)
    grid = OccupancyGrid()
    for scan in s.run(0.5).readings_of(lidar):
        grid.add_scan(scan.value, rover.pose * eye)
    area = [(-1.0, -1.0), (31.0, 21.0)]
    states, low = grid.states(area)[0], np.array(grid.states(area)[1][0])

    # The textbook: free cells beside unknown ones, in one piece where they touch at a side or a corner.
    free, unknown = states == 0, states == -1
    everywhere = np.ones((3, 3))
    edge = free & ndimage.binary_dilation(unknown, ndimage.generate_binary_structure(2, 1))
    # Where a disc of the robot's size surely fits, and how far that is to drive over cells and their
    # corners. Between middles of cells a wall is up to a cell further away than its side is.
    walls = ndimage.distance_transform_edt(states != 1) * CELL
    room = free & (walls > RADIUS + CELL)
    index = np.full(states.shape, -1)
    index[room] = np.arange(room.sum())
    links = []
    for dy, dx, long in [(0, 1, 1.0), (1, 0, 1.0), (1, 1, 2**0.5), (1, -1, 2**0.5)]:
        a = index[: index.shape[0] - dy, max(0, -dx) : index.shape[1] - max(0, dx)]
        b = index[dy:, max(0, dx) : index.shape[1] + min(0, dx)]
        both = (a >= 0) & (b >= 0)
        links.append((a[both], b[both], np.full(both.sum(), long * CELL)))
    a, b, long = map(np.concatenate, zip(*links))
    here = tuple(((np.array(start) - low) // CELL).astype(int)[::-1])
    away = dijkstra(coo_array((long, (a, b)), shape=(room.sum(),) * 2).tocsr(), directed=False, indices=index[here])

    # With every rule of our own off, all of ours are edges, and none that a robot can stand on is missing.
    field = DistanceField(grid.hopeful(), reach=1.0, bounds=area)
    plain = Explorer(least=0.0, deep=CELL, gap=0.0, arm=0.0).frontiers(grid, field, area, RADIUS, start)
    cells = lambda points: tuple(((np.asarray(points) - low) // CELL).astype(int).T[::-1])
    ours = np.zeros_like(edge)
    for frontier in plain:
        ours[cells(frontier.cells)] = True
    reached = np.zeros_like(edge)
    reached[room] = np.isfinite(away)
    extra += (ours & ~edge).sum()
    missed += (edge & reached & ~ours).sum()
    ours_all += (edge & reached).sum()

    # The usual ones, which leave out slits and cracks: how far to drive there.
    usual = Explorer().frontiers(grid, field, area, RADIUS, start)
    for frontier in usual:
        at = index[cells([frontier.place])][0]
        close = min(close, walls[cells([frontier.place])][0])
        if at >= 0 and np.isfinite(away[at]) and frontier.away > 1.0:
            off.append(frontier.away / away[at] - 1)
    pieces = ndimage.label(edge & reached, everywhere)[1]
    print(f"office {seed}: {pieces} pieces of edge by the book, {len(plain)} of ours with no rules, {len(usual)} worth going to")
print(f"{ours_all} edge cells: {missed} missed, {extra} that are none; the way there off by {np.mean(off) * 100:.1f} % on average and {np.abs(off).max() * 100:.1f} % at most")
assert close > RADIUS and extra == 0 and missed == 0 and np.abs(off).max() < 0.04
