"""Known answers for the filters of chunk 6, and how long they take from Python."""
import time

import numpy as np
from thunderjaw.core import ImuNoise, ImuSample, Transform3
from thunderjaw.filters import (
    Antenna, Attitude, Complementary, ComplementaryAttitude, ConstantVelocity, Ekf, ErrorStateEkf, Gaussian,
    Inertial, KalmanFilter, Landmark, LowPass, MeasurementModel, MotionModel, Navigation, ParticleFilter, Particles, Position, Ukf, level,
)

rng = np.random.default_rng(0)

# scipy-free low-pass against the exact answer to a step: 1 - exp(-2 pi f t)
calm, smooth = LowPass(cutoff=2.0), 0.0
for _ in range(50):
    smooth = calm.step(smooth, 1.0, dt=0.01)
assert abs(smooth - (1 - np.exp(-2 * np.pi * 2.0 * 0.5))) < 1e-12
assert np.allclose(calm.step(np.zeros(3), np.ones(3), dt=0.01), 1 - np.exp(-2 * np.pi * 0.02))
blend = Complementary(crossover=1.0)
assert abs(blend.step_angle(3.1, 0.0, -3.1, dt=0.5)) > 3.1  # the short way round
assert blend.step(None, np.zeros(2), np.ones(2), dt=0.1).tolist() == [1, 1]

# attitude
pose = Transform3.from_yaw_pitch_roll(0.7, -0.2, 0.3)
felt = np.linalg.inv(pose.matrix[:3, :3]) @ [0, 0, 9.81]
assert np.allclose(level(felt, heading=0.7).pose.matrix, pose.matrix)
attitude = Attitude()
for _ in range(8000):
    attitude = ComplementaryAttitude(settle=2.0).step(attitude, ImuSample((0.01, 0.02, -0.01), felt), dt=0.01, heading=0.7)
assert np.allclose(attitude.pose.matrix, pose.matrix, atol=1e-4) and np.allclose(attitude.gyro_bias, (0.01, 0.02, -0.01), atol=1e-4)

# Navigation: plus and minus undo each other, and turning takes the velocity along
a = Navigation(pose, velocity=(1.0, 0.0, 0.0))
quarter = np.zeros(15); quarter[5] = np.pi / 2
assert np.allclose(a.plus(quarter).velocity, (0, 1, 0)) and np.allclose(a.plus(quarter).minus(a), quarter)

# Three filters, one loop
class Quiet(MotionModel):
    def predict(self, state, control, dt): return state
    def process_noise(self, state, control, dt): return np.diag([1e-3, 0.0]) # no noise at all on the second

guess = Gaussian([0.0, 1.0], np.eye(2))
means = []
for filter in (KalmanFilter(), Ekf(), Ukf(), ParticleFilter(50_000)):
    belief = filter.start(guess)
    for step in range(20):
        belief = filter.predict(belief, ConstantVelocity(1, wander=0.5), dt=0.1)
        belief, told = filter.update(belief, Position([[0.25]]), [0.1 * step])
    means.append(filter.summary(belief).mean)
print("means", np.round(means, 3).tolist())
assert np.ptp(means, axis=0).max() < 0.02
crowd = ParticleFilter(200).predict(ParticleFilter(200).start(guess), Quiet(), dt=0.1)

# Mistakes raise and change nothing
def raises(kind, call):
    try: call()
    except kind as error: print("  ", kind.__name__, "|", error); return
    raise AssertionError("did not raise")
raises(ValueError, lambda: ParticleFilter(0).start(guess))
raises(ValueError, lambda: ParticleFilter(resampling="sometimes"))
raises(ValueError, lambda: crowd.weigh(np.full(200, -np.inf)))
raises(ValueError, lambda: crowd.weigh([1.0]))
raises(ValueError, lambda: crowd.moved(np.zeros((3, 2))))
raises(ValueError, lambda: calm.step(None, float("nan"), dt=0.1))
raises(ValueError, lambda: calm.step([1.0], [1.0, 2.0], dt=0.1))
raises(TypeError, lambda: ErrorStateEkf().update(belief, Position([[1.0]]), [0.0]))
raises(TypeError, lambda: Inertial(gyro=3))
assert Inertial(gyro=ImuNoise(density=1e-3, bias_walk=1e-5, start_bias=0.01)) != Inertial()

def best(name, call, tries):
    times = []
    for _ in range(7):
        start = time.perf_counter()
        for _ in range(tries): call()
        times.append((time.perf_counter() - start) / tries)
    print(f"{name:<54} {min(times) * 1e6:9.1f} us")

class Range(MeasurementModel):
    def predict(self, state): return [np.hypot(state[0], state[1])]
    def noise(self): return [[0.1]]

filter = ParticleFilter(1000)
crowd = filter.start(guess)
line = ConstantVelocity(1, wander=1.0)
best("1000 particles, predict with a ready-made model", lambda: filter.predict(crowd, line, dt=0.1), 20)
best("1000 particles, update with a ready-made model", lambda: filter.update(crowd, Position([[0.25]]), [0.0]), 20)
best("1000 particles, update with a model written in Python", lambda: filter.update(crowd, Range(), [1.0]), 2)
best("1000 particles, the same with weigh and NumPy", lambda: crowd.weigh(-0.5 * (np.hypot(*crowd.states.T) - 1.0) ** 2 / 0.1), 50)
print("ok")
