"""Two programs: one that has the robots, and one that drives them.

Run it, and it starts itself a second time as the program that drives.
"""

import subprocess
import sys

import numpy as np

from thunderjaw import link, sim
from thunderjaw.control import PurePursuit
from thunderjaw.core import Transform3, VelocityCommand
from thunderjaw.mapping import DistanceField, OccupancyGrid
from thunderjaw.nav import Among, FrontierBoard, Navigator, Pilot, Shift
from thunderjaw.planning import DStarLite, DynamicWindow
from thunderjaw.sim import At

eye = Transform3.from_translation(0.0, 0.0, 0.45)
AREA = [(-1, -1), (15, 10)]


def scenario():
    """Three rooms in a row, with a door from each to the next, and a robot at both ends."""
    s = sim.Scenario(duration=120.0, step=0.01)
    walls = [(7, 0, 14.4, 0.2), (7, 9, 14.4, 0.2), (0, 4.5, 0.2, 9), (14, 4.5, 0.2, 9)]
    walls += [(4.6, 1, 0.2, 2), (4.6, 6.1, 0.2, 5.8), (9.2, 3, 0.2, 6), (9.2, 8.1, 0.2, 1.8)]
    for x, y, wide, long in walls:
        s.add_box((wide, long, 1.0), At(x, y, z=0.5))
    for name, x, y in [("red", 1.5, 1.5), ("blue", 12.0, 7.0)]:
        s.add_robot(name, sim.DiffDrive(), At(x, y)).mount("lidar", sim.Lidar2(), hz=10, at=At(z=0.45))
    return s


# --- the program that drives ---------------------------------------------------------------------


def steer(address):
    """Drives one robot by what its lidar sees. The clock waits for this program at every step."""
    with link.Session("steer", address, readings=["red"], truth=0.1, clock=True) as session:
        red, lidar = session.robot("red"), session.sensor("red/lidar")
        ahead = np.inf
        while session.time < 8.0:
            red.drive(VelocityCommand(forward=min(1.0, 0.5 * (ahead - 0.6))))
            news = session.advance(0.02)
            for scan in news.readings_of(lidar):
                ahead = scan.value.ranges[np.abs(scan.value.angles) < 0.1].min()
        x, y, _ = news.truth.pose("red").translation
        print(f"  steer: {ahead:.2f} m before the wall, at {x:.2f}, {y:.2f}, fingerprint {news.truth.fingerprint:016x}")


def fleet(address):
    """Tells robots what to do, and leaves the driving to the pilots at the other end."""
    with link.Session("fleet", address, truth=1.0, clock=True) as session:
        red, blue = session.robot("red"), session.robot("blue")

        def until(state):
            doing = {}
            while any(doing.get(name) != state for name in ("red", "blue")):
                news = session.advance(0.1)
                doing.update({name: robot.activity.state for name, robot in news.telemetry.items()})
                assert not news.refused and not news.collisions and session.time < 110
            print(f"  fleet: both {state} after {session.time:.1f} s")
            return news

        red.explore()
        blue.explore()
        until("explored")
        red.go((12.0, 2.0))  # each into the other's room, through the same doors
        blue.go(Transform3.from_yaw_pitch_roll(np.pi / 2, 0, 0, (1.5, 4.0, 0)))
        until("arrived")


# --- the program that has the robots -------------------------------------------------------------


def second_program(server, what):
    return subprocess.Popen([sys.executable, __file__, what, server.address])


def host_speeds():
    """Nothing to do here but step: speeds go straight to the robots."""
    run = sim.Run(scenario())
    server = link.Server(run, "127.0.0.1:0")
    child = second_program(server, "steer")
    assert server.wait_for(1)
    while server.sessions:
        server.step()
    assert child.wait() == 0
    return run


class Rover:
    """One robot with its map and its pilot."""

    def __init__(self, robot, lidar):
        self.robot, self.lidar, self.shift = robot, lidar, Shift()
        self.map = OccupancyGrid()
        self.field = DistanceField(self.map.hopeful(), reach=1.0, bounds=AREA)
        self.changed = []


def host_pilots():
    """Goals and exploring come out of the report's `asked`, for the pilots of this program."""
    run = sim.Run(scenario())
    server = link.Server(run, "127.0.0.1:0")
    pilot = Pilot(Navigator(DStarLite(cell=0.1), PurePursuit(), radius=0.3, bounds=AREA, window=DynamicWindow(size=0.35)))
    rovers = [Rover(run.robot(name), run.sensor(f"{name}/lidar")) for name in ("red", "blue")]
    board = FrontierBoard()
    for rover in rovers:
        server.drives(rover.robot)
    child, step = second_program(server, "fleet"), 0
    assert server.wait_for(1)
    while server.sessions and not run.done:
        report = server.step()
        if report is None:
            continue
        step, now = step + 1, report.time
        for number, order in report.asked:
            pilot.take(rovers[number].shift, order)
        for rover in rovers:
            pose, me = rover.robot.pose, rover.robot.number
            for scan in report.readings_of(rover.lidar):
                new = rover.map.add_scan(board.without_robots(scan.value, pose * eye, me, now), pose * eye)
                rover.field.update(rover.map.hopeful(), new)
                rover.changed.extend(new)
            if step < 15 or step % 2:
                continue
            order = pilot.step(rover.shift, pose, rover.field, 0.02, known=rover.map, changed=rover.changed, among=Among(board, me, now))
            rover.changed = []
            rover.robot.drive(order)
            if step % 10 == 0:
                server.tell(rover.robot, pose, order, rover.shift.activity)
    assert child.wait() == 0
    return [rover.robot.pose.translation for rover in rovers]


if __name__ == "__main__":
    if len(sys.argv) > 1:
        {"steer": steer, "fleet": fleet}[sys.argv[1]](sys.argv[2])
        sys.exit()
    print("a program that steers")
    once, again = host_speeds(), host_speeds()
    assert once.simulation.fingerprint() == again.simulation.fingerprint()
    print("a program that gives goals")
    red, blue = host_pilots()
    assert np.hypot(red[0] - 12.0, red[1] - 2.0) < 0.25 and np.hypot(blue[0] - 1.5, blue[1] - 4.0) < 0.25
