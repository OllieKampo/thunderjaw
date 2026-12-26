"""The link against pymavlink: a ground station's own library sees and commands our robots."""

import os
import threading
import time

os.environ["MAVLINK20"] = "1"
import numpy as np
from pymavlink import mavutil
from pymavlink.dialects.v20 import common as mav

from thunderjaw import link, sim
from thunderjaw.control import PurePursuit
from thunderjaw.core import Transform3
from thunderjaw.nav import Among, FrontierBoard, Navigator, Pilot, Shift
from thunderjaw.planning import DStarLite, DynamicWindow
from thunderjaw.sim import At

s = sim.Scenario(duration=600.0, step=0.01)
s.add_box((1.0, 1.0, 1.0), At(3.0, 0.0, z=0.5))
s.add_robot("red", sim.DiffDrive(), At(0.0, 0.0, 0.5))
s.add_robot("blue", sim.DiffDrive(), At(0.0, -3.0))
run = sim.Run(s)
server = link.Server(run, "127.0.0.1:0")
robots = [run.robot("red"), run.robot("blue")]
box = sim.World()
box.add_box((1.0, 1.0, 1.0), Transform3.from_translation(3.0, 0.0, 0.5))
stop = threading.Event()


def host():
    """Ten times as fast as real, with a pilot for each robot."""
    pilot = Pilot(Navigator(DStarLite(cell=0.1), PurePursuit(), radius=0.3, bounds=[(-5, -5), (8, 5)], window=DynamicWindow(size=0.35)))
    shifts, board, step = [Shift(), Shift()], FrontierBoard(), 0
    for robot in robots:
        server.drives(robot)
    while not stop.is_set():
        report = server.step()
        if report is None:
            continue
        step += 1
        for number, order in report.asked:
            pilot.take(shifts[number], order)
        for robot, shift in zip(robots, shifts):
            if step % 2 == 0:
                order = pilot.step(shift, robot.pose, box, 0.02, among=Among(board, robot.number, report.time))
                robot.drive(order)
                if step % 10 == 0:
                    server.tell(robot, robot.pose, order, shift.activity)


def bridge(session, port):
    carry = link.MavlinkBridge(session, f"127.0.0.1:{port}")
    while not stop.is_set():
        carry.step(0.01)


station = mavutil.mavlink_connection("udpin:127.0.0.1:0", source_system=255)
port = station.port.getsockname()[1]
threads = [threading.Thread(target=host)]
threads[0].start()  # nobody is welcomed before the server steps
session = link.Session("mavlink", server.address)
session.set_speed(10.0)
threads.append(threading.Thread(target=bridge, args=(session, port)))
threads[1].start()

last = {}  # by system and kind


def hear(until, seconds=20.0):
    """Reads what the robots say until something holds."""
    begin = time.monotonic()
    while time.monotonic() - begin < seconds:
        message = station.recv_match(blocking=True, timeout=1.0)
        if message is None:
            continue
        assert message.get_type() != "BAD_DATA"
        last[message.get_srcSystem(), message.get_type()] = message
        if until():
            return time.monotonic() - begin
    raise TimeoutError(f"never came: {last}")


try:
    hear(lambda: all((robot, kind) in last for robot in (1, 2) for kind in ("HEARTBEAT", "LOCAL_POSITION_NED", "ATTITUDE")))
    assert last[1, "HEARTBEAT"].type == mav.MAV_TYPE_GENERIC and {1, 2} <= set(station.sysid_state)
    assert abs(last[1, "ATTITUDE"].yaw + 0.5) < 1e-6 and abs(last[2, "LOCAL_POSITION_NED"].y - 3.0) < 1e-6
    print("pymavlink sees two vehicles, where they are and which way they face")

    # A place behind the box, given the way a script for a drone does it.
    place = 0b110111111100
    station.mav.set_position_target_local_ned_send(0, 1, 1, mav.MAV_FRAME_LOCAL_NED, place, 6.0, 0.0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
    at = lambda robot: np.array([last[robot, "LOCAL_POSITION_NED"].x, last[robot, "LOCAL_POSITION_NED"].y])
    hear(lambda: np.hypot(*(at(1) - (6.0, 0.0))) < 0.15)
    print(f"red went round the box, to {at(1).round(2).tolist()} (north, east)")

    # A speed, for one robot that is told again and again. It stops half a second after the last word.
    speed = 0b010111000111
    for _ in range(30):
        station.mav.set_position_target_local_ned_send(0, 2, 1, mav.MAV_FRAME_BODY_FRD, speed, 0, 0, 0, 0.5, 0, 0, 0, 0, 0, 0, 0.5)
        hear(lambda: True)
        time.sleep(0.02)
    assert last[2, "ATTITUDE"].yawspeed == 0.5
    station.mav.command_long_send(2, 1, mav.MAV_CMD_DO_PAUSE_CONTINUE, 0, 0, 0, 0, 0, 0, 0, 0)
    hear(lambda: (2, "COMMAND_ACK") in last)
    assert last[2, "COMMAND_ACK"].result == mav.MAV_RESULT_ACCEPTED
    hear(lambda: last[2, "ATTITUDE"].yawspeed == 0.0)
    print("blue turned to its right as it was told, and stopped when it was told")

    station.mav.set_position_target_local_ned_send(0, 1, 1, mav.MAV_FRAME_LOCAL_NED, place, 3.0, 0.0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
    hear(lambda: (1, "STATUSTEXT") in last)
    print("and into the box:", last[1, "STATUSTEXT"].text)
    lost = sum(vehicle.mav.total_receive_errors for vehicle in [station])
    print(f"{station.mav.total_packets_received} messages, {lost} of them spoilt, {station.packet_loss():.0f} % missing")
    assert lost == 0
finally:
    stop.set()
    for thread in threads:
        thread.join()
