"""The three whole programs, each in one call. Then a program of our own that sends the fleet out."""

import socket
import threading
import time
from pathlib import Path

from thunderjaw import demos, lab, link, sim

FILES = Path(__file__).parent.parent / "scenarios"

# In one call: the scenario file names its program, and says when it has gone well.
for name in ["planner_race", "errand"]:
    began = time.perf_counter()
    verdict = demos.play(FILES / f"{name}.toml")
    print(f"{name}: {'passed' if verdict else 'failed'} in {time.perf_counter() - began:.1f} s")
    print("  " + str(verdict).strip().replace("\n", "\n  "))
    assert verdict

# On other seeds, by the lab. It plays the scenario by its program too.
race = sim.Scenario.load(FILES / "planner_race.toml")
accepted = lab.Rule(at_most=1, of=8).check(race, first=500)
print(f"another eight offices: {len(accepted.failures)} failed")
assert accepted.passed

# The same with another 5 cm kept free around the robot.
race.program = {"planner_race": race.program["planner_race"] | {"room": 0.1}}
assert demos.play(race)


# --- the fleet, sent out by a program that knows nothing of how it is done


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def join(address):
    """The robots' program may not be listening yet."""
    for _ in range(100):
        try:
            return link.Session("away team", address, clock=True)
        except ConnectionError:
            time.sleep(0.05)
    raise TimeoutError(address)


office = sim.Scenario.load(FILES / "fleet.toml")
address = f"127.0.0.1:{free_port()}"
office.program = {"fleet": {"link": {"address": address, "programs": 1}}}
verdicts = []
host = threading.Thread(target=lambda: verdicts.append(demos.play(office)))
host.start()
with join(address) as session:
    robots = {name: session.robot(name) for name in ("red", "green", "blue")}
    for robot in robots.values():
        robot.explore()
    doing, told = {}, 0.0
    while set(doing.values()) != {"explored"}:
        news = session.advance(0.2)
        doing |= {name: robot.activity.state for name, robot in news.telemetry.items()}
        if session.time >= told:
            told += 10.0
            print(f"{session.time:6.1f} s  " + "  ".join(f"{name} {state}" for name, state in doing.items()))
host.join()
print(verdicts[0])
assert verdicts[0]
