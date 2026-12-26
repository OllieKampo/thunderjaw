from thunderjaw import sim
from thunderjaw.core import VelocityCommand

# Drive past a wall for six seconds, then stop. Pass if it ends at the mark and touches nothing.
scenario = sim.Scenario(seed=7, duration=8.0)
scenario.add_box(size=(4.0, 0.2, 1.0), at=sim.At(x=2.0, y=1.5, z=0.5))
rover = scenario.add_robot("rover", sim.DiffDrive())
rover.mount("wheels", sim.WheelOdometry(), hz=50)
rover.mount("lidar", sim.Lidar2(beams=181), hz=10, at=sim.At(x=0.1, z=0.3))
scenario.cue(0.0, "rover", VelocityCommand(forward=0.5))
scenario.cue(6.0, "rover", "stop")
scenario.expect("gets there", sim.distance("rover", (3.0, 0.0, 0.0)), at_most=0.05)
scenario.expect("touches nothing", sim.collisions("rover"), at_most=0)
scenario.expect("wheels stay close", sim.note("wheel error"), at_most=0.3, when="always")
scenario.save("route.toml")  # the app and the headless runner open the same file

# The program's own part: here, how far off the wheels are.
run = sim.Run(sim.Scenario.load("route.toml"))
run.record("route.tjlog")
rover, wheels = run.robot("rover"), run.sensor("rover/wheels")
while not run.done:
    for reading in run.advance(seconds=0.02).readings_of(wheels):
        error = reading.value.pose.translation - rover.pose.translation
        run.note("wheel error", (error @ error) ** 0.5)
verdict = run.verdict()
print(verdict)

# Afterwards, from the log alone.
log = sim.Replay("route.tjlog")
assert log.rerun() is None        # this build repeats it exactly
times, positions = log.track("rover")  # N times, N × 3 positions, ready to plot
log.seek(5.0)
entry = next(log)                 # the first step at or after 5 s
log.export_mcap("route.mcap")     # for Foxglove

# Another seed gives other noise and the same drive.
scenario.seed = 8
other = sim.Run(scenario)
other.record("other.tjlog")
other.advance(seconds=8.0)
other.verdict()
parted = log.compare(sim.Replay("other.tjlog"))  # parted.what is "readings"
