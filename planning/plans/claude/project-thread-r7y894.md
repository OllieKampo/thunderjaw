# Plan: `claude/project-thread-r7y894`

**Status:** Agreed 2026-12-27

**Part of:** phase 5 of the [core crate's roadmap](../../roadmaps/core.md), for G9 and G11 of [0.1.0](../../milestones/0.1.md)

## Objective

`thunderjaw-core` gets the plain data that the other crates hand each other: how a robot moves, what its sensors see, and its joints. Each value can be checked, and a stored one is checked as it is read. The branch also mends the check of a covariance, which refuses some good ones in `f32`.

## Scope

- **In:** `Odometry`, `VelocityCommand`, `Path`; `ImuSample`, `ImuNoise`, `PositionFix`, `Detection`, `TrackId`, `TrackedObject`, `LaserScan`, `CameraIntrinsics`, `DepthImage`, `PointCloud`; `JointState`, `JointCommand`. The fields are those of [sketch 1](../../../docs/sketches/01-core-types.md), and of the trial code for `ImuNoise` and `TrackedObject`, which it lacks. The methods that say what the fields mean, and those that move a reading to the parent frame.
- **Out:** types of a later release. Methods that only one later crate needs, which come with it: a path through places, its length and duration (0.4.0), picking points of a cloud (0.9.0), a camera from its angle of view (0.9.0), the noise of a typical IMU (0.2.0).

## Acceptance criteria

1. Every type above exists with `cast` and `validate`. Those that hold no list build without an allocator.
2. Each comes back to the last bit from TOML, JSON and postcard, and from `f32` through `f64`, a scan with infinity, minus infinity and NaN included.
3. `validate` refuses lists whose lengths do not match, a number that is not finite outside a range, a finite range outside the sensor's limits, a matrix that is no covariance, and a noise, a sweep or a focal length below zero. The error names the part and the place. Reading refuses the same.
4. A misspelt name in a file is an error wherever a part may be left out.
5. A detection and a cloud that are moved to the parent frame land where `Transform3` puts their points. The covariance, the normals and the place that the cloud was seen from turn with them.
6. The angle and the age of a beam, and the way a pixel looks, match values worked out by hand from the [conventions](../../../docs/conventions.md).
7. Of a million random covariances turned into another frame in `f32`, with deviations from 1 mm to 30 m, none is refused. Today it is one in 250 of those that have variance in one direction only.
8. `just check`, `just oldest` and `just targets` pass.

## Approach

1. **The covariance check.** `src/noise/gaussian.rs`: a step takes the first number whose variance left is at least 1/π of the most that any has, and no longer compares shares. A column that explains more of a number than is there explains nothing. The rule for small numbers goes. `tests/draws.rs`, its Python program and the stored bits follow.
2. **Checks.** `src/error.rs`: `LengthMismatch` and `OutOfRange`. `src/data/stored.rs`: a macro that reads a type by its own fields and then calls `validate`, so no type is written down twice.
3. **Motion.** `src/data/motion.rs`: `Odometry`, `VelocityCommand`, `Path`.
4. **Small readings.** `src/data/sensing.rs`: the IMU, the fix, the detection with `to_parent`, the tracked object.
5. **Ranges.** `src/data/sensing/ranges.rs`: `LaserScan` with `angle` and `age`, `CameraIntrinsics` with `ray`, `DepthImage`. In text formats a range that is not finite is written as `"Infinity"`, `"-Infinity"` or `"NaN"`, as in Protocol Buffers' JSON. TOML's own words are read too.
6. **Clouds and joints.** `src/data/sensing/cloud.rs`: `PointCloud` with `new` and `to_parent`. `src/data/joints.rs`.
7. **Records.** The core page, the conventions page, the README, the changelog, two decisions, G11.

## Commit points

- [x] `fix(core): keep a covariance one in every frame`: step 1
- [x] `feat(core): add the motion data`: steps 2 and 3
- [x] `feat(core): add the small readings`: step 4
- [ ] `feat(core): add scans and depth images`: step 5
- [ ] `feat(core): add point clouds and joints`: step 6
- [ ] `docs: record the core crate's shared data`: step 7

## Checks

- By hand: a lidar that looks left and sees a post, whose covariance is long one way and short the other; a camera's corner pixels; a scan of four beams that takes 60 ms.
- The root of a covariance against the Python program, which is changed from the page's text alone.
- TOML, `serde_json` with `float_roundtrip`, and `postcard`, as development dependencies. Logs and `link` will use postcard.
- Every test with numbers runs in `f32` and `f64`. Rows in `tests/same_bits.rs` for a moved detection and a pixel's way.

## Next step

The fourth commit point: step 5, with the two rows in `tests/same_bits.rs`.

## In progress

Nothing.

## Decisions

- 2026-12-27: the developer agreed the plan, with infinity and NaN as text in text formats.
- 2026-12-27: the covariance check is mended here, for five of the new types rest on it. Of 600,000 covariances of places in `f32`, half of them turned, the merged code refused 395. The new rule refused none, nor any of 1.2 million covariances of motions moved some 10 m by `adjoint`. The cause: a number with a small variance was taken first, and its rounding was then blown up. What a seed gives changes for numbers that vary together. Nothing is released, so no seed is in use.
- 2026-12-27: criterion 2 has one exception. `Transform3::cast` brings a rotation back to a length of 1, since phase 2, so the last digit of a rotation can change from `f32` through `f64`.
- 2026-12-27: ranges that are not finite are text in text formats. `serde_json` writes all three as `null`, without an error, and then cannot read them.
- 2026-12-27: a finite range must lie between the sensor's limits, for many drivers report 0 for a lost beam, and that would be a wall at the sensor. A depth image has no limits, so its depths must be above zero.
- 2026-12-27: `age` belongs in `core`. The trial code worked it out twice, in the simulator and in `cloud`, and the two differ for a scan of one beam.
- 2026-12-27: `PointCloud::to_parent` turns by a matrix. For 100,000 points it takes 0.27 ms in `f64` and 0.16 ms in `f32`, against 0.56 ms for both by the quaternion (Intel Xeon at 2.8 GHz, release build).
- 2026-12-27: in `JointState` an empty list of velocities or efforts means that they were not measured, as in ROS. The positions are always there.

## Tried and dropped

- serde's `remote = "Self"`, which needs no second list of fields: it leaves a public function on the type that reads without the check. The macro gives each type a private twin instead.
- The new order with the old rule for small numbers beside it: refused 7 of the 1.2 million motions.

## Open questions

- Assumption: the fields stay public and unchecked. A function that needs a valid value calls `validate`, as the trial code did for clouds.
- Assumption: `JointCommand` can be matched without a catch-all arm, so a driver that does not know a new kind of command fails to compile.
