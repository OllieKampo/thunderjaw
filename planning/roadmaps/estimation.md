# Roadmap: the Estimation workspace

**Status:** Planned

**Goal:** G11 and G18 of [0.3.0](../milestones/0.3.md)

The app shows what the filters and the trackers believe beside what is true, while the robot drives. It takes three branches because the Localisation view is the first in which an algorithm runs beside the simulator, and watching it, taking part in it and tracking can each be tried by hand.

## Scope

- **In:** the [Localisation](../../docs/app.md#localisation) and [Tracking](../../docs/app.md#tracking) views as they are drawn, and the demos Lighthouse and Crossing targets that play in them.
- **Out:**
  - Tracking in 3D (0.5.0).
  - The Lab view (0.4.0). The lab itself has a [roadmap of its own](lab.md).
  - The crate that holds whole demos (0.4.0). Until then what drives these two is part of the app's Rust side, which a test plays without a window.
  - Installers (0.4.0).

## Phases

| Phase | Done when | Branch | PR | Status |
| --- | --- | --- | --- | --- |
| 1. Localisation, to watch: the workspace switcher, a filter in each of two panes, its ellipse, and the plots of error and surprise | The numbers in the window are those that the same filters give in a run without it, at every playback speed. Opening a scenario that the workspace cannot show says why. | | | Planned |
| 2. Localisation, to take part in: the settings of filters and sensors, the scene with all of them, and the robot picked up and put down. Lighthouse | A run in which a person moved the robot can be saved, and gives the same numbers again. Lighthouse plays without a window in CI: within 12 s of the move the particle filter is right to 0.5 m, and the extended filter is not. | | | Planned |
| 3. Tracking: two solvers on the same detections, the list of tracks and the score. Crossing targets | Both panes get the same detections. Crossing targets plays without a window in CI over 40 seeds: the Hungarian solver mixes the walkers up at most half as often as the greedy one. | | | Planned |

Phase 1 needs the first phase of the [filters](filters.md), phase 2 their beacons and the particle filter, and phase 3 the [tracker](tracking.md). All three come after the app's Replay view in 0.2.0, since they change the same files.

The least certain part is what it costs to run three filters, one of them with 2,000 particles, beside the simulator in a window that stays smooth. Phase 1 measures it with a stand-in of as many particles before the real one is there.
