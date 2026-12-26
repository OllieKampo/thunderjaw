# Decisions: Estimation

Choices that constrain later work, newest first. This file covers `thunderjaw-filters` and `thunderjaw-tracking`. To change one, add a new entry that says what it replaces and why. Do not edit or argue an old one.

Entries up to 2026-12-26 were made while the design was written, before this repository held it. Each is the developer's own decision unless it says a proposal was accepted, and each keeps the wording it was recorded in, with its reason in its own sentences and any later change noted inside it. What an entry leaves as a proposal is settled when its release opens.

2026-12-23 · Tracking: a detection and a track are paired by how likely they belong together and not by distance alone, confirmed tracks choose first, a track is confirmed by evidence worked out from how often the sensor sees a target and how often it reports clutter, the gate keeps 99.9 percent of true pairings, a confirmed track is dropped after a time without a detection, nearest and global nearest neighbour are one step with two solvers, the target motion models live in the filters crate, what planners and the app get is a small TrackedObject in core, the caller moves detections into a still frame, the score of a run lives in the tracking crate, Python takes the three ready-made target models, and exact assignment solvers must agree on the total cost and not on the pairs.

2026-12-23 · The other filters: only the error-state filter takes a state with its own way to add and compare, an error in the heading turns the velocity along, a flying quadrotor gets its attitude from the error-state filter and the complementary attitude filter serves robots that stand, hover or drive gently, every filter can start a belief and sum it up, the particle filter resamples just before it predicts, leaves the remedy for too few particles to its caller and weighs whole scans by any likelihood, the low-pass filter is set by a frequency, the complementary filter by a time and the attitude filter by one settling time, an IMU's noise numbers live in core, and the error-state filter in Python comes with its ready-made state only.

2026-12-22 · The Kalman filters and their models: a filter holds only settings and the belief stands beside it, the state is a flat vector whose model lists the angles, a plain Kalman filter refuses a nonlinear model when the program is built, a model may leave its Jacobian out and its noise may depend on the state and the control, wheel odometry can drive a filter or be a reading, the unscented filter has one setting, a NaN or a broken covariance is an error that leaves the belief as it was, a filter in Python returns a new belief, a gyroscope's bias waits for the error-state filter, and the fixed and run-time sizes have separate traits and shared equations.

2026-12-19 · An error-state EKF joins filters in 0.3.0 for states that contain a 3D rotation.

2026-12-19 · Assignment has three solvers behind one interface: Hungarian in 0.3.0, then Jonker-Volgenant and auction before 1.0.0, tested against Hungarian for identical answers.

2026-12-19 · Thunderjaw-filters gains a 3D attitude form of the complementary filter, on the rotation group, beside the scalar form.

2026-12-14 · `thunderjaw-filters` gains filters sized at run time, behind `alloc`, beside the const-generic ones, so that Python can run every filter at any state size. They arrive with step 2 of the Python track, in 0.6.0, so 0.3.0 and 0.4.0 do not grow (confirmed 17 December 2026).
