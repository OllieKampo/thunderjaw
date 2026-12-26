"""A robot that crosses a busy hall on what its own sensors tell, and a quadrotor over a wall."""

from concurrent.futures import ThreadPoolExecutor

import numpy as np

from thunderjaw import sim
from thunderjaw.control import PurePursuit
from thunderjaw.core import PositionFix, Stamped, Transform3
from thunderjaw.filters import ConstantVelocity
from thunderjaw.nav import Drift, Goal, Navigator, PoseFusion
from thunderjaw.planning import AStar, DStarLite, DynamicWindow, SpeedLimits
from thunderjaw.tracking import Tracker, Tracks

DT = 0.02  # s, between two orders
BOUNDS = [(0, 0), (20, 10)]

# --- 1. a hall with people in it
hall = sim.World()
for size, x, y in [((20, 0.2, 2), 10, -0.1), ((20, 0.2, 2), 10, 10.1), ((0.2, 10, 2), -0.1, 5), ((0.2, 10, 2), 20.1, 5), ((0.4, 6, 2), 10, 3)]:
    hall.add_box(size, Transform3.from_translation(x, y, 1))

navigator = Navigator(
    DStarLite(cell=0.1), PurePursuit(), radius=0.3, bounds=BOUNDS,
    window=DynamicWindow(),  # steers round people
    room=0.25,  # about three times what the pose is off by
    limits=SpeedLimits(top=0.9),
    lead=0.3,  # how long a search may take while the robot drives on
)
fusion = PoseFusion(antenna=(0.0, 0.0, 0.5))


def cross(seed):
    simulation = sim.Simulation(hall, step=0.005, seed=seed)
    start = (1.0, 2.0, 0.0)
    robot = simulation.add_robot("rover", sim.DiffDrive(), Transform3.from_translation(*start))
    wheels = robot.mount("wheels", sim.WheelOdometry(), hz=50)
    imu = robot.mount("imu", sim.Imu(), hz=100)
    gps = robot.mount("gps", sim.Gps(level_noise=0.3), hz=5, at=Transform3.from_translation(0, 0, 0.5))
    eyes = robot.mount("eyes", sim.Detector(range=8.0, false_alarms=0.2, noise=0.1), hz=10)
    rng = np.random.default_rng(seed)
    for _ in range(6):
        places = rng.uniform((3, 1), (19, 9), size=(3, 2))
        simulation.add_person(places, speed=rng.uniform(0.6, 1.4), reactivity=1.0)

    first = simulation.run(0.2).readings_of(gps)[0]
    whereabouts = fusion.start(first, heading=0.0, deviation=0.05)
    tracker, tracks = Tracker(ConstantVelocity(2, wander=1.0), clutter=0.2 / (np.pi * 8**2)), Tracks()
    trip = navigator.start(Goal((19, 2), heading=np.pi / 2))
    touches, off, running, due = 0, [], None, 0.0

    with ThreadPoolExecutor(1) as beside:
        while not trip.is_over and simulation.time < 120:
            report = simulation.run(DT)
            touches += len(report.collisions)
            for sensor in (wheels, imu, gps):
                for reading in report.readings_of(sensor):
                    fusion.hear(whereabouts, reading)
            here = fusion.at(whereabouts)
            for seen in report.readings_of(eyes):
                pose = fusion.at(whereabouts, seen.time).pose
                tracks, _ = tracker.step(tracks, seen.time, [found.to_parent(pose) for found in seen.value])

            # The hall is the map. It knows the walls, and the tracker knows the people.
            robot.drive(navigator.drive(trip, here.pose, hall, DT, tracks=tracks.objects))
            if running and simulation.time >= due:
                navigator.take(trip, running.result())
                running = None
            if search := navigator.search(trip):
                running, due = beside.submit(search.run, hall), simulation.time + 0.3
            off.append(here.pose.translation[:2] - robot.pose.translation[:2])
    return trip, simulation.time, touches, np.sqrt(np.mean(np.square(off)) * 2)


if __name__ == "__main__":
    for seed in range(4):
        trip, seconds, touches, off = cross(seed)
        print(f"hall {seed}: {trip.state} after {seconds:.1f} s and {trip.searches} searches, {touches} touches, pose usually {off * 100:.0f} cm off")

    # --- 2. over a wall that only turns up on the way
    simulation = sim.Simulation(sim.World(), step=0.002, seed=1)
    world = sim.World()  # what the quadrotor knows
    drone = simulation.add_robot("drone", sim.Quadrotor(), Transform3.from_translation(1, 5, 1))
    pilot = Navigator(AStar(cell=0.25), PurePursuit(delay=0.33), radius=0.35, bounds=[(0, 0, 0.5), (20, 10, 6)], room=0.1)
    trip, wall, highest = pilot.start(Goal((19, 5, 1))), None, 0.0
    while not trip.is_over and simulation.time < 90:
        changed = []
        if wall is None and simulation.time > 5:
            wall = ((9, -1, 0), (9.4, 11, 3))  # right across, and 3 m high
            world.add_box((0.4, 12, 3), Transform3.from_translation(9.2, 5, 1.5))
            changed = [wall]
        drone.drive(pilot.step(trip, drone.pose, world, DT, changed=changed))
        simulation.run(DT)
        highest = max(highest, drone.pose.translation[2])
    print(f"drone: {trip.state} after {simulation.time:.1f} s and {trip.searches} searches, up to {highest:.1f} m high")

    # --- 3. what a GPS that wanders does to the estimate
    for drift in (None, Drift(size=2.0, memory=60.0)):
        told = PoseFusion(drift=drift)
        where = told.start(Stamped(0.0, PositionFix((0, 0, 0), np.eye(3))), heading=0.0, deviation=0.1)
        for i in range(1, 600):
            told.hear(where, Stamped(i * 0.2, PositionFix((2.0, 0, 0), np.eye(3))))  # 2 m off all the time
        here = told.at(where)
        print(f"drift told: {drift is not None}, thinks it is {here.pose.translation[0]:.2f} m along, give or take {here.deviations[0]:.2f} m")

    # --- 4. a transform from another library
    class Theirs:
        """As aloy or anything else may write one."""

        def __init__(self, matrix):
            self.matrix = matrix

    ours = Transform3.from_yaw_pitch_roll(0.3, 0, 0, (2, 1, 0))
    trip = navigator.start(Goal((19, 2)))
    navigator.step(trip, Theirs(ours.matrix), hall, DT)
    print("a pose of another library:", trip)
