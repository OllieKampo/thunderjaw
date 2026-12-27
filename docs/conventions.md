# Conventions

Every crate, the app and the Python package follow these rules, decided on 26 December 2026. They are covered by tests from 0.1.0 on: `tests/conventions.rs` in `core` has one for each row, or the release whose crate can first break it. A type that differs says so in its docs.

## Frames

| What | Rule |
| --- | --- |
| Axes | Right-handed: x forward, y left, z up. Cameras too: a camera looks along x |
| World | `world` is fixed, with z up and the floor at z = 0 |
| Body, on wheels | On the floor under the robot's middle. For a car, under the middle of the rear axle |
| Body, flying | The centre of mass |
| Body, on legs | The base link, as the model file places it |
| Names | `world`, then the robot's name, then `robot/sensor`, such as `rover/lidar` |
| Transforms | `a_to_b` is the pose of b in a. Chains read left to right: `world_to_lidar = world_to_body * body_to_lidar` |
| Shapes | Centred on their own origin and upright along z. Sizes are whole and not halves, and a capsule's height counts its round ends |
| Readings | In the sensor's own frame. Odometry is given in the frame where the robot started, and a GPS fix in `world` |

## Units

| What | Rule |
| --- | --- |
| Everything | SI: metres, seconds, kilograms, newtons, radians. This holds in files and in Python as well |
| Time | A whole number of nanoseconds inside, seconds in text files and in Python |
| Gravity | 9.81 m/s², one constant in `core` |
| Accelerometer | Reads what a real one does: +9.81 along z when it stands still |
| Pixels | Row 0 is the top row. A whole number is the middle of a pixel |
| Depth | Along the way the camera looks, its x axis, and not along the pixel's ray |

## Rotations and motion

| What | Rule |
| --- | --- |
| Angles | Positive by the right-hand rule, so anticlockwise seen from above. Wrapped to (-π, π] |
| Yaw, pitch, roll | Turn about z, then the new y, then the new x. For input and display only |
| Quaternions | A type of their own. As bare numbers they are x, y, z, w |
| Velocities | In the body's own axes. A [velocity command](core.md#the-velocity-command-velocitycommand) stays level when the robot tilts |
| Six numbers of a motion | The straight part first, then the turn: x, y, z, then about x, y, z. Covariances use the same order |
| Small changes to a pose | Given in the pose's own frame, as `plus` and `minus` do |
| Uncertainty of a pose | Along the pose's own axes too, so along and across the way a robot faces. Drawn on a map, it is first turned by the heading |

## Numbers

| What | Rule |
| --- | --- |
| Type | `f64` unless a caller picks `f32`. An algorithm stays in [one type](core.md#numbers-float) |
| Not finite | An input that holds NaN or infinity is refused, and the state stays as it was |
| Ranges | The exception: infinity where nothing was hit, minus infinity where it was too near, NaN where the reading was lost |
| Spread | `deviation` is a standard deviation, `covariance` holds variances |
| Grids | Cell 0 is at the lowest corner. A NumPy array is `[y, x]`, with the lowest y in row 0 |
| Joints | In the order of the robot's model |
| Beams | In the order they were taken. The last is taken at the scan's own time |
