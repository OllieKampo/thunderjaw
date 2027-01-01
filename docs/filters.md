# thunderjaw-filters

Release 0.3.0. Five filters, the error-state EKF among them, estimate a state from a motion model and a measurement model, and two signal filters clean a reading; the complementary filter also has a 3D attitude form that fuses gyroscope and accelerometer. The crate builds `no_std`, so the same code can run on the quadruped.

| Filter | Type | Belief it keeps | What the models must supply | Use it when |
| --- | --- | --- | --- | --- |
| Kalman | `KalmanFilter` | Mean and covariance | Linear models | The system is linear with Gaussian noise; the answer is then optimal |
| Extended Kalman | `Ekf` | Mean and covariance | Nonlinear models, with Jacobians if they are known | The system is mildly nonlinear |
| Unscented Kalman | `Ukf` | Mean and covariance | Nonlinear models, no Jacobians | The nonlinearity is stronger |
| Particle | `ParticleFilter` | A set of weighted samples | Any model that can be sampled and scored | The belief has several peaks, such as a robot that may be in one of three rooms |
| Low-pass | `LowPass` | One value | A cutoff frequency | A noisy signal needs smoothing |
| Complementary | `Complementary` | One value | A crossover time | Two sensors measure the same thing, one good fast and one good slow |

## Modules

Filters are generic over state size through const generics, so small states never allocate.

**Decided (14 December 2026).** Each filter also has a form sized at run time, behind `alloc`, for a state whose size is not known when the crate is compiled. Python uses that form. The run-time form arrives with step 2 of the Python track, in 0.6.0, as confirmed on 17 December 2026. The two forms have separate traits with the same names and share their update equations (decided 22 December 2026).

```text
filter.rs        the Filter trait; Innovation, how a reading compared
gate.rs          Mahalanobis gating: whether a reading is near enough to count, for the tracker and for pose fusion
model.rs         MotionModel, MeasurementModel
equations.rs     the update equations, shared by both kinds of size (private)
models/          ready-made models: constant velocity, constant acceleration, coordinated turn, unicycle, range-bearing (or either alone), GPS position, wheel odometry
                 (as what drives the filter, or as a reading), the same with the offset of a GPS that wanders, turn rate, a body in space driven by its IMU;
                 what a radar and a camera see of a target in space (0.5.0)
kalman.rs        KalmanFilter
ekf.rs           Ekf
ukf.rs           Ukf, with one setting for how far its points reach
error_state.rs   ErrorStateEkf and its model traits, for states that contain a 3D rotation
particle.rs      ParticleFilter, resampling schemes (needs alloc)
signal.rs        LowPass, Complementary
attitude.rs      ComplementaryAttitude: 3D attitude on the rotation group
dynamic.rs       run-time-sized forms of the Gaussian, the models and the filters (needs alloc)
```

**Decided (22 December 2026):** a filter's settings and its belief are two types, and the model traits, the three Kalman filters and the ready-made models take the shape described on this page. The choices are on the filters and tracking pages, under "Models and the Gaussian state".

**Decided (23 December 2026):** the error-state, particle, low-pass, complementary and attitude filters take the shape described on this page, and the `Filter` trait also starts a belief and sums it up. The choices are on the filters and tracking pages, under "Models and the Gaussian state".

**Decided (23 December 2026):** the tracker, its two assignment solvers and its score take the shape described on this page. The target motion models live in `filters`, and `TrackedObject` and `TrackId` live in `core`, so a planner takes tracks without needing the tracking crate. The choices are on the filters and tracking pages, under "thunderjaw-tracking".

## Models and the Gaussian state (`MotionModel`, `MeasurementModel`, `Gaussian<N>`)

One pair of models drives every filter, so swapping the filter in the Estimation workspace changes nothing else.

- **How it works.** A motion model predicts the next state from the current state, a control and a time step, and gives the process noise of that step. A measurement model predicts the measurement a state would produce, with its noise. Either may also give its Jacobian, which is otherwise found by small steps. The EKF uses the Jacobians. The UKF and the particle filter call only the prediction.
- **Ready-made models.** Constant velocity and unicycle for motion, and range-bearing for measurement. A position model for GPS and an odometry model are needed for the 0.3.0 gate, and are now on the 0.3.0 list and in models/ on the crate pages (applied, 21 December 2026). Range and bearing each have a model of their own as well, for [beacons](sim.md#beacon-sensor) that give only one of them (decided 1 January 2027).
- **A GPS that wanders.** Decided (1 January 2027): one more pair of ready-made models has a place for it, [below](#a-gps-that-wanders).
- **Sizes.** The state size is a const generic, so small filters never allocate. Each filter also has a form sized at run time behind `alloc`. Decided (14 December 2026).
- **Angles.** A heading near 180 degrees wraps, so a model must say how to subtract two measurements and how to average states. The state stays a flat vector, and each model lists which of its numbers are angles. The filters do the rest.
- **Limits.** The state is a flat vector, and a full 3D orientation does not fit a flat vector well. The error-state form below handles it.

**Decided (22 December 2026):** a filter holds only its settings, and the belief is a value beside it. The state is a flat vector, and each model lists its angles. `KalmanFilter` refuses a nonlinear model when the program is built. A model may leave its Jacobian out, and its process noise may depend on the state and the control. Wheel odometry can drive a filter or be one of its readings, and models for both ship. The unscented filter has one setting. A NaN, a step back in time or a broken covariance is an error that leaves the belief as it was. In Python, a filter returns a new belief. A gyroscope's bias has its place in the error-state filter and not in the simple models. The fixed and run-time sizes have separate traits with the same names, and share their equations.

**Decided (23 December 2026):** only the error-state filter takes a state with its own way to add and compare. In it, an error in the heading turns the velocity along. A quadrotor in flight gets its attitude from the error-state filter, and the complementary attitude filter serves robots that stand, hover or drive gently. Every filter can start a belief and give it as one best guess, so any filter can take another's place. The particle filter resamples just before it predicts, reports how many particles still count and leaves the remedy to its caller, and can weigh a whole scan by any likelihood. The low-pass filter is set by a frequency, the complementary filter by a time, and the attitude filter by one settling time and a tolerance. An IMU's noise numbers live in `core`, shared with the simulator. In Python, the error-state filter comes with its ready-made state only.

### A GPS that wanders

The error of a real GPS lasts for many seconds, and the receiver does not report it. A filter takes it for noise that averages out, and ends up at the wrong place and sure of it.

**Decided (1 January 2027):** a ready-made pair of models gives that error a place in the state.

- **How it works.** Beside x, y and heading, the state holds how far off the GPS is now along x and along y. The motion model drives the first three by the wheels, as dead reckoning does, and lets the other two fade toward zero and be topped up at random. The sensor model reads the place with the offset on it.
- **Parameters.** How large the offset usually is, in metres, and how long it lasts, in seconds. The GPS's `drift` in the [simulator](sim.md#limits-shared-by-all-sensors) is set by the same two.
- **When to use it.** When the GPS wanders. It is a model of its own and not a part of the plain one, because it costs accuracy where there is nothing to find.
- **Who else uses it.** Pose fusion in [`nav`](nav.md) takes it from here in 0.4.0.

| How far off the place usually was | GPS wanders by 2 m | GPS does not wander |
| --- | --- | --- |
| Plain dead reckoning with GPS | 2.25 m, surprise 443 | 0.18 m, surprise 2.6 |
| With a place for the offset | 0.83 m, surprise 2.3 | 0.55 m, surprise 1.9 |
| Plain, with the GPS taken to be 28 m rough | 0.96 m, surprise 2.5 | 0.84 m, surprise 2.3 |

Measured in the trial code with the EKF: 24 drives of two minutes, seeds 0 to 23, GPS with noise of 1 m five times a second, an offset that lasts 20 s. An honest filter's surprise is 3.

Wheel slip needs no model of its own. The setting `doubt` of the wheel odometry models takes the wheels to be less exact than they say. Set to 30, in the same drives with a good GPS and wheels that slip, it brought the surprise from 17 to 2 and the error from 0.37 to 0.29 m.

## Error-state EKF (`error_state.rs`)

Release 0.3.0. **Decided (19 December 2026):** the filters crate handles states that contain a 3D rotation (gap G8 on the algorithms page).

- **How it works.** The filter keeps the full state, with its rotation as a unit quaternion, outside the filter. The filter itself tracks only a small error around it, with the rotation error as a three-number vector. A turn in that error takes the velocity along, because a robot that has its heading wrong has the direction of its velocity wrong too. After each correction the error is folded into the full state and reset to zero, so the rotation never leaves the rotation group.
- **Takes and gives.** Takes a motion model and measurement models written for the full state, plus their Jacobians with respect to the error where they are known. Gives the full state and a covariance over the error.
- **Parameters.** Process and measurement noise, as for the EKF.
- **Limits.** Its Jacobians are harder to write than a plain EKF's, so ready-made models for IMU propagation and position fixes ship with it.
- **Follows.** Solà, "Quaternion kinematics for the error-state Kalman filter" (2017); Barrau and Bonnabel, "The invariant extended Kalman filter as a stable observer" (2017), for how the heading and velocity errors are measured together.

## Kalman filter (`KalmanFilter`)

The exact solution for a linear system with Gaussian noise, and the pattern the next two filters copy.

$$\begin{matrix}
\text{predict:}\quad  & \widehat{x} \leftarrow F\widehat{x} + Bu,\qquad P \leftarrow FPF^{\top} + Q \\
\text{update:}\quad  & y = z - H\widehat{x},\qquad S = HPH^{\top} + R,\qquad K = PH^{\top}S^{- 1} \\
 & \widehat{x} \leftarrow \widehat{x} + Ky,\qquad P \leftarrow (I - KH)P(I - KH)^{\top} + KRK^{\top}
\end{matrix}$$

- **How it works.** Predict moves the estimate forward and grows its uncertainty. Update compares the measurement with what was expected, and moves the estimate toward it in proportion to how much the prediction is trusted against the sensor.
- **Takes and gives.** Takes a control and a measurement. Gives the mean, the covariance, and the innovation with its covariance, which tracking uses for gating.
- **Under rounding.** The covariance update uses the Joseph form shown above, which stays symmetric and positive. The gain is found by a Cholesky solve, not an explicit inverse. Settled with 0.3.0's other filter choices (1 January 2027).
- **Limits.** Optimal only for linear models with correctly known noise. Badly chosen noise values make it overconfident, which the app's error plots are meant to show.
- **Follows.** Kalman (1960); Bar-Shalom, Li and Kirubarajan (2001).

## Extended Kalman filter (`Ekf`)

The Kalman filter applied to nonlinear models by linearising them at the current estimate.

- **How it works.** The state is pushed through the nonlinear model itself. The covariance uses the model's Jacobian in place of the fixed matrices.
- **What it is for.** Fusing wheel odometry, IMU and GPS into a pose is the 0.3.0 gate. It is also the per-target filter in the tracker.
- **Limits.** The linearisation is first order, so the filter can diverge when the model bends sharply or the first guess is far off. A wrong Jacobian fails silently, so each ready-made model's Jacobian is tested against small steps (1 January 2027).
- **Follows.** Thrun, Burgard and Fox (2005), chapter 3.

## Unscented Kalman filter (`Ukf`)

A Kalman filter that needs no Jacobians: it samples the uncertainty and watches where the samples go.

- **How it works.** For a state of size n it picks 2n + 1 sigma points from the mean and a square root of the covariance. Each point goes through the nonlinear model, and the weighted points are recombined into a new mean and covariance.
- **Parameters.** One number, how many standard deviations the points stand from the mean, √2 by default. The weights follow from it. It takes the place of the three numbers of the scaled unscented transform.
- **Limits.** The belief is still one Gaussian. It calls the model 2n + 1 times a step. The covariance can lose its positive form under rounding, in which case the square root fails and the filter returns an error.
- **Follows.** Julier and Uhlmann, "Unscented filtering and nonlinear estimation" (2004); Wan and van der Merwe (2000).

## Particle filter (`ParticleFilter`)

A filter that represents the belief by samples, so it can hold several hypotheses at once.

- **How it works.** Each particle is one guess at the state. Predict moves each particle through the motion model with random noise. Update multiplies each particle's weight by how well it explains the measurement. When too few particles carry most of the weight, the next predict first resamples the set: likely particles are copied and unlikely ones dropped.
- **Parameters.** The number of particles, 1,000 unless set, the resampling scheme, and the share of particles that must still count, a half unless set, below which the set is resampled. Systematic resampling is the default, with stratified and multinomial also offered (1 January 2027).
- **Takes and gives.** Takes readings through a measurement model, or any likelihood for a whole scan. Gives the weighted mean and covariance, the best particle, how many particles still count, and the whole set for drawing.
- **Limits.** The number of particles needed grows quickly with the size of the state, so it suits states of a few dimensions. It needs `alloc`. If the truth jumps to where no particle is, as when a robot is picked up, the caller has to spread them anew: [how many that takes](sim.md#beacon-sensor).
- **What it enables.** Monte Carlo localisation in `thunderjaw-slam` is this filter with a map-based measurement model.
- **Follows.** Gordon, Salmond and Smith (1993); Arulampalam, Maskell, Gordon and Clapp, "A tutorial on particle filters" (2002).

## Low-pass filter (`LowPass`)

Smooths a signal by letting slow changes through and damping fast ones.

- **How it works.** Each new output moves a fraction of the way from the old output toward the new input. The fraction comes from the cutoff frequency and the time step.
- **What it is for.** Cleaning a single noisy reading before it is used. The PID controller carries its own small copy for its derivative term, because the control crate does not depend on the filters crate.
- **Limits.** Smoothing always adds delay. It is first order only (1 January 2027).

## Complementary filter (`Complementary`)

Blends a fast sensor that drifts with a slow sensor that does not.

- **How it works.** For tilt, the gyroscope's rate is integrated for short-term accuracy, and the accelerometer's gravity direction pulls the result back over the long term. One time, in seconds, sets the crossover, so the settings hold at any rate of readings.
- **What it is for.** Roll and pitch from an IMU at almost no cost, which suits the quadruped's firmware.
- **Limits.** The scalar form treats roll and pitch separately and degrades at large tilt. Accelerations other than gravity disturb it. Yaw cannot be corrected without another sensor. The 3D form below lifts the first limit.
- **Follows.** Mahony, Hamel and Pflimlin, "Nonlinear complementary filters on the special orthogonal group" (2008).

## Complementary attitude filter (`ComplementaryAttitude`)

The complementary filter for a full 3D orientation. Decided (19 December 2026).

- **How it works.** The orientation is a unit quaternion, advanced by the gyroscope's rate on the rotation group. The accelerometer's gravity direction, and a magnetometer's or another heading source's direction where there is one, give a correction that is fed back through a proportional and an integral gain, both set by one settling time. The accelerometer is left out while it reads much more or less than gravity. The integral term also estimates the gyroscope's bias.
- **Takes and gives.** Takes `ImuSample` values. Gives an orientation and the estimated gyroscope bias.
- **What it is for.** Roll and pitch that hold at any tilt on the quadruped's firmware, and attitude for robots that stand, hover or drive gently. A quadrotor in flight uses the error-state EKF, because its accelerometer always points along its own thrust. It builds `no_std` and lands in 0.3.0.
- **Limits.** Without a heading source, yaw drifts. Long accelerations other than gravity still pull the estimate. It gives no covariance, so a filter that needs one uses the error-state EKF.
- **Follows.** Mahony, Hamel and Pflimlin (2008); Madgwick, Harrison and Vaidyanathan (2011) for a gradient-descent alternative.

## Later

Square-root and information forms and smoothers are deferred until after 1.0.0, as the milestones lists.
