"""One robot that maps a place on its own, and three that share it out between them."""

import copy

import numpy as np

from thunderjaw import sim
from thunderjaw.control import PurePursuit
from thunderjaw.core import Transform3
from thunderjaw.mapping import DistanceField, OccupancyGrid
from thunderjaw.nav import Among, FrontierBoard, Navigator, Pilot, Shift
from thunderjaw.planning import DStarLite, DynamicWindow
from thunderjaw.slam import Rig, Slam2d

office, start, _ = sim.generate_office(rooms=(4, 3), size=(30.0, 20.0), seed=1)
eye = Transform3.from_translation(0.0, 0.0, 0.45)
AREA = [(-32, -32), (32, 32)]  # the robots do not know how the place lies around them
DT = 0.02


def pilot():
    # The room that the window keeps is a little more than the robot's own.
    return Pilot(Navigator(DStarLite(cell=0.1), PurePursuit(), radius=0.3, bounds=AREA, window=DynamicWindow(size=0.35)))


# --- 1. alone, with nothing but its wheels, an IMU and a lidar: the pose and the map are SLAM's
simulation = sim.Simulation(office, step=0.005, seed=1)
rover = simulation.add_robot("rover", sim.DiffDrive(), Transform3.from_translation(*start, 0.0))
lidar = rover.mount("lidar", sim.Lidar2(), hz=10, at=eye)
wheels = rover.mount("wheels", sim.WheelOdometry(), hz=50)
imu = rover.mount("imu", sim.Imu(), hz=100)
slam = Slam2d(Rig(lidar=eye))
survey = slam.start()
while len(survey.graph) == 0:
    for reading in simulation.run(0.005).readings_of(lidar, wheels, imu):
        slam.hear(survey, reading)
home = rover.pose

field = DistanceField(survey.map.hopeful(), reach=1.0, bounds=AREA)
pilot_, shift = pilot(), Shift()
pilot_.take(shift, "explore")
changed, loops, went_home = [], 0, False
while simulation.time < 400:
    order = pilot_.step(shift, survey.pose, field, DT, known=survey.map, changed=changed)
    if shift.activity.state == "explored" and not went_home:
        print(f"seen all of it after {simulation.time:.0f} s")
        pilot_.take(shift, (0.0, 0.0))  # and back to where its map begins
        went_home = True
    elif shift.activity.state in ("arrived", "failed"):
        break
    rover.drive(order)
    changed = []
    for reading in simulation.run(DT).readings_of(lidar, wheels, imu):
        news = slam.hear(survey, reading)
        if len(news.changed):
            field.update(survey.map.hopeful(), news.changed)
            changed.extend(news.changed)
        loops += news.closed is not None
off = np.linalg.norm((home.inverse() * rover.pose).translation[:2])
print(f"{shift.activity.state} at home after {simulation.time:.0f} s, {off * 100:.1f} cm off, {loops} loops closed")
assert shift.activity.state == "arrived" and off < 0.15
states, corners = survey.map.states()

# --- 2. three together. Each has a map of its own, and they share a board.
simulation = sim.Simulation(office, step=0.01, seed=2)
board, pilot_ = FrontierBoard(), pilot()


class Rover:
    def __init__(self, i):
        at = Transform3.from_translation(start[0] + 1.2 * i, start[1], 0.0)
        self.robot = simulation.add_robot(f"rover{i}", sim.DiffDrive(), at)
        self.lidar = self.robot.mount("lidar", sim.Lidar2(), hz=10, at=eye)
        self.map = OccupancyGrid()
        self.field = DistanceField(self.map.hopeful(), reach=1.0, bounds=[(-1, -1), (31, 21)])
        self.changed, self.shift = [], Shift()
        pilot_.take(self.shift, "explore")

    def step(self, report):
        me, now, pose = self.robot.number, report.time, self.robot.pose
        for scan in report.readings_of(self.lidar):
            clean = board.without_robots(scan.value, pose * eye, me, now)
            new = self.map.add_scan(clean, pose * eye)
            self.field.update(self.map.hopeful(), new)
            self.changed.extend(new)
        order = pilot_.step(self.shift, pose, self.field, DT, known=self.map, changed=self.changed, among=Among(board, me, now))
        self.changed = []
        self.robot.drive(order)


rovers = [Rover(i) for i in range(3)]
report = simulation.run(0.2)
touches = 0
while any(rover.shift.activity.state != "explored" for rover in rovers) and simulation.time < 200:
    for rover in rovers:
        rover.step(report)
    report = simulation.run(DT)
    touches += len(report.collisions)
seen = [np.count_nonzero(rover.map.states()[0] >= 0) * 0.05**2 for rover in rovers]
whole, corners = board.states()
print(f"three together: {simulation.time:.0f} s, {touches} touches, {[round(a) for a in seen]} m² each, {np.count_nonzero(whole >= 0) * 0.01:.0f} m² in all")
assert simulation.time < 200 and touches == 0
