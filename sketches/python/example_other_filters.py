import numpy as np

from thunderjaw import sim
from thunderjaw.core import ImuSample, Transform3, VelocityCommand
from thunderjaw.filters import (
    Antenna, DeadReckoning, ErrorStateEkf, Heading, Inertial, LowPass, ParticleFilter, Particles,
)

# --- a quadrotor, from its IMU, a GPS antenna on a mast and a compass
simulation = sim.Simulation(sim.World(), step=0.002, seed=7)
quad = simulation.add_robot("quad", sim.Quadrotor(), start=Transform3.from_translation(0, 0, 20))
imu = quad.mount("imu", sim.Imu(), hz=100)
mast = (0.0, 0.0, 0.2)
gps = quad.mount("gps", sim.Gps(), hz=5, at=Transform3.from_translation(*mast))

# Two seconds of hovering show which way is up.
report = simulation.run(seconds=2.0)
still = np.mean([sample.value.acceleration for sample in report.readings_of(imu)], axis=0)
first = [fix.value for fix in report.readings_of(gps)][-1]
model, filter = Inertial(), ErrorStateEkf()
belief = model.at_rest(ImuSample((0, 0, 0), still), first, heading=0.1, deviation=0.1)

quad.drive(VelocityCommand(forward=3.0, turn=0.5))
calm, smooth = LowPass(cutoff=2.0), None
rng = np.random.default_rng(1)
yaw = lambda pose: np.arctan2(pose.matrix[1, 0], pose.matrix[0, 0])
while simulation.time < 30.0:
    report = simulation.run(seconds=0.01)
    for sample in report.readings_of(imu):
        belief = filter.predict(belief, model, dt=0.01, control=sample.value)
        smooth = calm.step(smooth, sample.value.acceleration, dt=0.01)  # for a plot
    for fix in report.readings_of(gps):
        belief, _ = filter.update(belief, *Antenna.of(fix.value, arm=mast))
        compass = yaw(quad.pose) + rng.normal(0, 0.05)
        belief, _ = filter.update(belief, Heading(deviation=0.05), [compass])

belief.state.pose, belief.state.velocity, belief.state.gyro_bias
belief.deviations  # fifteen: place, rotation, velocity, and the two biases

# --- checks
off = belief.state.pose.translation - quad.pose.translation
print("quadrotor off by", off.round(2), "m, unsure by", belief.deviations[:3].round(2), "| bias", belief.state.gyro_bias)
assert np.linalg.norm(off) < 2.5 and abs(yaw(belief.state.pose) - yaw(quad.pose)) < 0.1
assert smooth.shape == (3,) and calm.step(None, 3.0, dt=0.01) == 3.0

# --- a rover that knows its room, 10 m by 6, and roughly which way it faces, but not where it is
width, depth = 10.0, 6.0
count = 5000
rng = np.random.default_rng(3)
truth = np.array([4.0, 1.5, 0.0])
filter = ParticleFilter(count, seed=1)
anywhere = rng.uniform([0, 0, -0.5], [width, depth, 0.5], (count, 3))
crowd = Particles(anywhere, angles=DeadReckoning.angles)


def scan(states, beams=np.linspace(-np.pi, np.pi, 16, endpoint=False)):
    """How far each beam goes before it meets a wall, for all the states at once."""
    x, y, way = states[:, :1], states[:, 1:2], states[:, 2:] + beams
    to_side = np.where(np.cos(way) > 0, width - x, x) / np.abs(np.cos(way))
    to_end = np.where(np.sin(way) > 0, depth - y, y) / np.abs(np.sin(way))
    return np.minimum(to_side, to_end)


def drive(states, noise):
    ahead, turn = 0.1 + rng.normal(0, noise, len(states)), 0.05 + rng.normal(0, noise, len(states))
    x, y, heading = states.T
    return np.column_stack([x + ahead * np.cos(heading), y + ahead * np.sin(heading), heading + turn])


for step in range(40):
    crowd = filter.resample(crowd)
    crowd = crowd.moved(drive(crowd.states, noise=0.02))  # a motion of your own, all rows at once
    truth = drive(truth[None], noise=0.0)[0]
    seen = scan(truth[None]) + rng.normal(0, 0.05, 16)  # and a sensor that no model fits
    crowd, _ = crowd.weigh(-0.5 * np.sum(((seen - scan(crowd.states)) / 0.3) ** 2, axis=1))

found = filter.summary(crowd)

# --- checks
print("rover at", truth.round(2), "| found:", found.mean.round(2), "±", found.deviations.round(2), "effective", round(crowd.effective))
assert np.abs(found.mean - truth).max() < 0.15 and found.deviations.max() < 0.2
