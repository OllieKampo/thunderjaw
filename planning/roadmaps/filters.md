# Roadmap: the filters and the sensors they need

**Status:** Planned

**Goal:** G1 to G6, G8, G12 and G14 to G16 of [0.3.0](../milestones/0.3.md), and the first half of its gate

A program works out where a robot is from noisy sensors, and knows how sure it can be. It takes six branches because each kind of filter has mathematics and tests of its own, and two of them need sensors that the simulator does not have yet.

## Scope

- **In:** every part of the [filters page](../../docs/filters.md) that names no later release. The simulator's [beacons](../../docs/sim.md#beacon-sensor), wheel slip and GPS drift, and the order that puts a robot down elsewhere. `RangeBearing` in `core`. The add-algorithm skill.
- **Out:**
  - Moving targets and their motion models, which have a [roadmap of their own](tracking.md).
  - The app's views, which have [one too](estimation.md).
  - Filters sized at run time, and Python (0.6.0).
  - What a radar and a camera see (0.5.0).
  - Late readings and wild fixes, which pose fusion handles (0.4.0).
  - Publishing `thunderjaw-filters`, which joins crates.io at 0.4.0.

The trial code of sketches [5](../../docs/sketches/05-kalman-filters.md) and [6](../../docs/sketches/06-other-filters.md) has tried these shapes. Each branch takes from it what holds, and adds the errors, the docs and the tests.

## Phases

"Surprise" compares an error with how unsure the filter said it was. An honest filter's is the count of the numbers it is taken over, such as 3 for a place and a heading.

| Phase | Done when | Branch | PR | Status |
| --- | --- | --- | --- | --- |
| 1. The models, and the Kalman, extended and unscented filters | On a linear model all three give the textbook answer. Each written slope agrees with small steps. The first half of the gate holds with the extended and the unscented filter, in `f32` and `f64`. The crate builds for a Cortex-M4F without the standard library. | | | Planned |
| 2. Beacons, and a robot put down elsewhere | Without noise, a beacon in view gives its true distance and direction, and one behind a wall gives nothing. With four named beacons, the filters of phase 1 find the gate's robot to 0.1 m. A robot that a script puts down elsewhere stands there, and its wheels and its IMU do not notice. | | | Planned |
| 3. The particle filter, and the add-algorithm skill | It finds the gate's robot as well as the extended filter does, to 10%. Distances to two beacons leave two places, and it keeps both until a third settles it. With beacons that look alike, a program that spreads the particles again finds a moved robot in at least 95 of 100 runs. | | | Planned |
| 4. Wheel slip and GPS drift, and models that cope with them | With a GPS that wanders by 2 m, the models with a place for it are at most half as far off as those without, with a surprise below 4.5 of 3. A run with both faults switched off is the same as one without them. | | | Planned |
| 5. The error-state filter, for a body that turns in space | Its slopes agree with small steps. From an IMU, GPS and wheels it finds the gate's robot to 0.5 m and 6°, with a surprise below 13 of 9. An IMU's offsets come out as they were set. | | | Planned |
| 6. Low-pass, complementary and attitude filters | Each meets its closed form at any rate of readings. The tilt of a robot that stands or drives gently is right to 2°, and the gyroscope's offset is found. | | | Planned |

The first half of the gate is the least certain part, so it comes first. Phases 2 to 6 each need only phase 1, but for phase 3, which needs the beacons of phase 2. So up to three of them can be built side by side.

Three things were found before this was written, with the trial code on the real simulator (2 January 2027, 200 drives of a minute, seeds 0 to 199):

- **The unscented filter stopped with an error.** Wheels that stand still report no variance, and the sketch cannot take a belief that is certain of something. Phase 1 changes how it draws its points.
- **The gate's figures hold.** From wheels and GPS the robot was 0.27 m off, against 0.58 m by its wheels alone and 2.12 m by GPS alone, with a surprise of 2.8.
- **A gyroscope made the simple filters worse,** because its offset has no place in them: 0.61 m, and no setting was better than leaving it out. So its model waits for phase 5, where the offset is estimated.
