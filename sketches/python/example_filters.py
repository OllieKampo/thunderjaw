import numpy as np

from thunderjaw import sim
from thunderjaw.core import Transform3, VelocityCommand
from thunderjaw.filters import DeadReckoning, Ekf, Gaussian, Innovation, Landmark, MeasurementModel, Position

simulation = sim.Simulation(sim.World(), step=0.002, seed=7)
rover = simulation.add_robot("rover", sim.DiffDrive(), start=Transform3.identity())
places = [(6.0, 0.0), (0.0, 6.0), (-6.0, 0.0), (0.0, -6.0)]
for x, y in places:
    simulation.add_landmark((x, y, 0.0))
wheels = rover.mount("wheels", sim.WheelOdometry(), hz=50)
gps = rover.mount("gps", sim.Gps(), hz=5)
ears = rover.mount("ears", sim.BeaconReceiver(), hz=5)

# The belief: x, y, heading. Every call gives a new one, so an old one can be kept.
filter = Ekf()
belief = Gaussian([0.0, 0.0, 0.0], np.diag([1.0, 1.0, 0.3]) ** 2)
history = []

rover.drive(VelocityCommand(forward=0.8, turn=0.4))
while simulation.time < 20.0:
    report = simulation.run(seconds=0.02)
    for turned in report.readings_of(wheels):
        belief = filter.predict(belief, DeadReckoning(), dt=0.02, control=turned.value)
    for fix in report.readings_of(gps):
        belief, _ = filter.update(belief, *Position.of(fix.value))
    for heard in report.readings_of(ears):
        for beacon in heard.value:
            sensor, reading = Landmark.of(beacon, places[beacon.landmark])
            belief, innovation = filter.update(belief, sensor, reading)
    history.append((simulation.time, belief))

belief.mean  # x, y, heading
belief.deviations  # and how unsure each one is


# A model of your own: what the sensor should read, and its noise. The slope is found by small
# steps unless the class has a `jacobian`.
class Compass(MeasurementModel):
    angles = (0,)  # its only number is an angle

    def predict(self, state):
        return state[2:3]

    def noise(self):
        return [[0.05**2]]


# Look at a reading before taking it in: 6.6 is where one in a hundred honest readings lies.
compass = Compass()
expected = filter.expect(belief, compass)
if Innovation(expected, [1.0], compass.angles).distance_squared < 6.6:
    belief, _ = filter.update(belief, compass, [1.0])

# --- checks
yaw = lambda m: np.arctan2(m[1, 0], m[0, 0])
truth = np.array([*rover.pose.translation[:2], yaw(rover.pose.matrix)])
print("truth", truth, "belief", belief.mean, "deviations", belief.deviations)
off = belief.mean - truth
off[2] = (off[2] + np.pi) % (2 * np.pi) - np.pi
assert np.hypot(*off[:2]) < 0.2 and abs(off[2]) < 0.1, off
assert len(history) == 1000 and history[0][1].mean is not belief.mean
