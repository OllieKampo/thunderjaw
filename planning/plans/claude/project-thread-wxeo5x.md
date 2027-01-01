# Plan: `claude/project-thread-wxeo5x`

**Status:** Agreed 2027-01-01

**Part of:** [the simulator without a window](../../roadmaps/sim.md), phase 4: G7 of [0.2.0](../../milestones/0.2.md)

## Objective

A robot carries wheel odometry, an IMU, a GPS and a 2D lidar. Each reads the true state with errors like a real one's, from a random stream of its own, and the step hands the readings over. Filters, maps and the app need them.

## Scope

- **In:** `Reading` in `core`, the `Sensor` trait, mounting, the four sensors, stored readings and benchmarks.
- **Out:**
  - Late and lost readings (phase 5), scenario files (phase 6), logs (phase 7).
  - Wheel slip and GPS drift (0.3.0), and the lidar's sweep (0.9.0).

## Acceptance criteria

1. Without noise, each gives its closed form, in `f64` and `f32`:
   - The wheels give the true pose since the start after ten minutes, to 1e-9 m and 5 mm.
   - An IMU at rest reads gravity along its own axes, however it is mounted. On a circle it reads the turn and the pull of the curve. Over a minute with crashes, its readings add up to the true speed, to 1e-7 and 5e-3 m/s.
   - The GPS gives the place of its antenna.
   - Each lidar beam gives the distance to a room's walls and to each of the four shapes, to 1e-9 m and 2e-5 m. Too near is minus infinity, and nothing in range is infinity.
2. With noise, 10,000 readings have the mean and the spread that were set, to 3%, for each setting by itself. A bias wanders as set.
3. The error of the wheels grows with the square root of the way driven, alike at 1, 10 and 500 Hz, also for a robot that drives to and fro.
4. The covariances that the wheels and the GPS report match their errors, to 5%.
5. One more sensor changes no reading of another by a bit. The same seed gives the same readings, and another seed others.
6. A sensor reads at exactly its steps, and each reading carries its time and frame. A rate moves to the nearest that fits the step. One more than 5% away is refused, and the error names the two nearest.
7. Refused, with the simulation left as it was: senseless settings, a robot that is not there, a name that is taken, and a place for the wheels, which have none.
8. A user's own sensor works through the public API alone. A sonar in the docs shows it.
9. Stored readings of all four hold in CI on Intel, ARM and Windows, on macOS daily, and by hand in WebAssembly.
10. `just bench` times each sensor. A scan of 360 beams among 60 solids takes under 100 µs. `just check`, `just oldest`, `just package` and `just targets` pass.

## Approach

1. **One type for any reading** (`core`, `data/reading.rs`). `Reading` is an enum of the four, and `Numbers` for any other sensor. `Measurement` turns one back into its own type. It has `cast`, `validate` and `serde` like the other shared data.
2. **Mounting, with the GPS as the first sensor** (`sensor.rs`, `sensor/gps.rs`, `simulation.rs`, `clock.rs`).
   - `Sensor` holds settings, and its `State` what it remembers. `start` is called as it is mounted, `follow` after every step, and `sense` when a reading is due.
   - `Scene` shows it the world, the robot, its place and the time.
   - `Simulation::new` takes a seed. `mount(robot, name, at, hz, sensor)` gives a `SensorId` that knows the type, and `Report::readings_of` takes it. The stream is the seed's child by the name `rover/gps`.
   - The GPS has noise, and outages by time or place.
3. **Wheel odometry** (`sensor/odometry.rs`). Each step's motion gets its errors in `follow`, with variances in proportion to the distance and the turn, after Thrun, Burgard and Fox (2005), section 5.4. Wrong wheel and axle sizes bend the path.
4. **IMU** (`sensor/imu.rs`). The average since the last reading, from the pose and the speed at both ends. Noise by `core`'s `ImuNoise`, after Woodman (2007).
5. **2D lidar** (`sensor/lidar.rs`). One `World::cast_ray` for each beam. Each beam draws noise, hit or not.
6. **Stored readings and benchmarks.** `tests/same_bits.rs` and `benches/sense.rs`.
7. **Records.** The sim and core pages, the decisions, G7, the roadmap and the changelog.

## Commit points

- [x] `feat(core): hold a reading of any sensor in one type`: step 1
- [x] `feat(sim): mount sensors on a robot, and the GPS`: step 2
- [x] `feat(sim): add wheel odometry`: step 3
- [x] `feat(sim): add the IMU`: step 4
- [x] `feat(sim): add the 2D lidar`: step 5
- [ ] `perf(sim): time each sensor`: step 6
- [ ] `docs: record the sensors`: step 7

## Checks

- Readings are in the sensor's own frame, the wheels' where the robot started, the GPS's in `world`. SI units, +9.81 along z at rest.
- The closed forms in the tests share no code with the crate.
- Tests in both types, long ones by hand. Deliberate faults.

## Next step

Step 6: stored readings of all four in `tests/same_bits.rs`, and `benches/sense.rs`.

## In progress

Nothing.

## Decisions

- 2026-12-22 and 2026-12-28: settings apart from what a sensor remembers, averages from the IMU, errors that grow with the square root of the distance, the 5% rule, the three values of a range that are no distance, and which fault joins when, in [the decisions](../../decisions/sim.md).
- 2027-01-01, a proposal: a sensor also gets to follow every step, which changes the trait of 22 December. The trial code looked only at where the robot was at two readings. At 1 Hz, for a robot that drove 27 m to and fro, its error was 0.5 cm in place of 10 cm. One that turned at 4 rad/s was said to turn at -2.3. Following costs about 0.1 µs a step for each wheel odometry, and nothing for the others.
- 2027-01-01, a proposal: `sense` gets no stream for faults yet. The first sensor with a fault of its own comes in 0.3.0, and until then nothing would read it. Late and lost readings do not need it.
- 2027-01-01, a proposal: the wheels report no variance where there is no error, as `Odometry` says. The trial code added 1e-6 everywhere, for filters that cannot do without. Such a floor belongs in the filter.
- 2027-01-01, a proposal: the first reading comes one interval after mounting, so an average has something to be over.
- 2027-01-01, a proposal: an IMU that nobody has set up is like a small real chip. The noise and the offsets are those of Bosch's BMI088 (data sheet 1.3, tables 4 and 5). That sheet does not say how the bias wanders, so this comes from the sensor file of the EuRoC data set (ADIS16448).
- 2027-01-01: the IMU works out its turns in `f64` for both types. In `f32` their roundings added up to a tilt, and the speed was off by 0.65 cm/s after a minute in place of 0.001.
- 2027-01-01: the simulator tests by itself whether a ray gets to a box of the tree, with the same answer as parry to the last bit. Parry divides by the direction anew for each box, and with that a scan of 360 beams among 60 solids took 130 µs, over the criterion. It now takes 85.
- 2027-01-01, a proposal: the fingerprint leaves readings out. The report has them, and the log will keep each one.

## Tried and dropped

- Following every step in the IMU too. Readings made so did not add up to the true speed: 0.3 cm/s off after a minute at 100 Hz and 27 cm/s at 10 Hz, against nothing measurable from the two ends.
- The trial code's lidar with one beam, which looked to the right edge of its view. One beam looks ahead.

## Open questions

- Whether a sensor may follow every step. Recommended: yes, for the reason above. The other way is to keep the trait as it was agreed and to say on the sim page that wheels which read slowly come out too good.
