"""Not an example: the Python filters against plain NumPy, against models in Python, and timed."""
import time
import numpy as np
from thunderjaw import filters as f
from thunderjaw.filters import ConstantVelocity, Ekf, Gaussian, KalmanFilter, MeasurementModel, MotionModel, Position, Ukf, Unicycle

rng = np.random.default_rng(5)


class Steady(MotionModel):
    linear = True
    def __init__(self, wander): self.wander = wander
    def slope(self, dt): return np.block([[np.eye(2), np.eye(2) * dt], [np.zeros((2, 2)), np.eye(2)]])
    def predict(self, state, control, dt): return self.slope(dt) @ state
    def process_noise(self, state, control, dt):
        q = self.wander**2 * dt
        return np.block([[np.eye(2) * q * dt * dt / 3, np.eye(2) * q * dt / 2], [np.eye(2) * q * dt / 2, np.eye(2) * q]])


class Known(Steady):
    def jacobian(self, state, control, dt): return self.slope(dt)


# 1. The textbook in NumPy, ConstantVelocity, and the same model in Python give the same numbers.
R = np.array([[1.0, 0.3], [0.3, 0.5]])
H = np.eye(2, 4)
x, P = np.zeros(4), np.eye(4)
ways = {"ready-made": (KalmanFilter(), ConstantVelocity(2, wander=0.7)), "in Python": (KalmanFilter(), Known(0.7)), "in Python, no slope": (KalmanFilter(), Steady(0.7)), "Ukf": (Ukf(), ConstantVelocity(2, wander=0.7))}
beliefs = {name: Gaussian(np.zeros(4), np.eye(4)) for name in ways}
worst = dict.fromkeys(ways, 0.0)
for i in range(300):
    F, z = Known(0.7).slope(0.1), rng.normal(size=2)
    x, P = F @ x, F @ P @ F.T + Known(0.7).process_noise(x, None, 0.1)
    S = H @ P @ H.T + R
    K = P @ H.T @ np.linalg.inv(S)
    y = z - H @ x
    x, P = x + K @ y, (np.eye(4) - K @ H) @ P
    for name, (kf, model) in ways.items():
        b = kf.predict(beliefs[name], model, dt=0.1)
        b, told = kf.update(b, Position(R), z)
        beliefs[name] = b
        likelihood = -0.5 * (y @ np.linalg.solve(S, y) + np.log(np.linalg.det(2 * np.pi * S)))
        worst[name] = max(worst[name], abs(b.mean - x).max(), abs(b.covariance - P).max(), abs(told.log_likelihood - likelihood))
print("against plain NumPy, 300 steps:", {k: f"{v:.1e}" for k, v in worst.items()})
assert all(v < 1e-9 for v in worst.values())

# 2. Errors come back as they should.
def says(kind, call):
    try: call()
    except kind as error: print(f"  {kind.__name__}: {error}")
    else: raise AssertionError("no error")
five = Gaussian(np.zeros(5), np.eye(5))
class Wrong(MeasurementModel):
    def predict(self, state): return state[:3]
    def noise(self): return np.eye(2)
class Raises(MeasurementModel):
    def predict(self, state): raise RuntimeError("lens cap on")
    def noise(self): return np.eye(2)
class Unfinished(MeasurementModel): pass
says(ValueError, lambda: KalmanFilter().predict(five, Unicycle(), dt=0.1))
says(ValueError, lambda: Ekf().predict(beliefs["Ukf"], Unicycle(), dt=0.1))
says(ValueError, lambda: Ekf().predict(five, Unicycle(), dt=-0.1))
says(ValueError, lambda: Ekf().update(five, Position(np.eye(2)), [0.0, np.nan]))
says(ValueError, lambda: Ekf().update(five, Position(np.eye(2)), [0.0]))
says(ValueError, lambda: Ekf().update(five, Wrong(), [0.0, 0.0]))
says(ValueError, lambda: Gaussian([0, 0], np.eye(3)))
says(ValueError, lambda: Ukf().predict(Gaussian([0] * 5, -np.eye(5)), Unicycle(), dt=0.1))
says(TypeError, lambda: Ekf().predict(Gaussian([0] * 3, np.eye(3)), f.DeadReckoning(), dt=0.1))
says(TypeError, lambda: Ekf().predict(five, "Unicycle", dt=0.1))
says(RuntimeError, lambda: Ekf().update(five, Raises(), [0.0, 0.0]))
says(AttributeError, lambda: Ekf().update(five, Unfinished(), [0.0, 0.0]))

# 3. What a call costs.
def timed(name, step, count=3000):
    best = 9e9
    for _ in range(7):
        start = time.perf_counter()
        for _ in range(count): step()
        best = min(best, (time.perf_counter() - start) / count)
    print(f"  {name:<44}{best * 1e6:7.2f} us")
four, z, gps = Gaussian(np.zeros(4), np.eye(4)), np.zeros(2), Position(R)
def pair(kf, model, belief): return lambda: kf.update(kf.predict(belief, model, dt=0.1), gps, z)
print("one predict and one update:")
timed("KalmanFilter, ready-made, 4 numbers", pair(KalmanFilter(), ConstantVelocity(2, wander=1.0), four))
timed("Ekf, Unicycle, 5 numbers", pair(Ekf(), Unicycle(), five))
timed("Ukf, Unicycle, 5 numbers", pair(Ukf(), Unicycle(), five))
timed("KalmanFilter, model in Python with a slope", pair(KalmanFilter(), Known(1.0), four))
timed("KalmanFilter, model in Python without one", pair(KalmanFilter(), Steady(1.0), four), 1000)
def plain(F=Known(1.0).slope(0.1), Q=Known(1.0).process_noise(None, None, 0.1), I=np.eye(4)):
    x, P = F @ four.mean, F @ four.covariance @ F.T + Q
    S = H @ P @ H.T + R
    K = P @ H.T @ np.linalg.inv(S)
    return x + K @ (z - H @ x), (I - K @ H) @ P
timed("the same sums in plain NumPy", plain)
