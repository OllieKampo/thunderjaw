# Roadmap: following many targets

**Status:** Planned

**Goal:** G7, G9 and G10 of [0.3.0](../milestones/0.3.md), and the second half of its gate

Several things that move are followed through misses, false alarms and crossings, each under a number that stays. It takes three branches because who gets which detection is a problem that can be solved and tested by itself, and the tracker needs targets in the simulator to be judged by.

## Scope

- **In:** every part of the [tracking page](../../docs/tracking.md) that names no later release, and the simulator's [moving targets](../../docs/sim.md#moving-targets-target) and [detection sensor](../../docs/sim.md#detection-sensor).
- **Out:**
  - The Jonker-Volgenant and auction solvers, which join before 1.0.0.
  - The radar, the turning camera and their models (0.5.0). The tracker takes readings like theirs from the start.
  - Obstacles that lidar sees moving (0.9.0).
  - Trackers that switch between motion models, or weigh several pairings (after 1.0.0).
  - Publishing `thunderjaw-tracking`, which joins crates.io at 0.4.0.

The trial code of [sketch 7](../../docs/sketches/07-tracking.md) has tried these shapes, but for the readings of more than one kind, which were [tried later](../../docs/tracking.md#readings-of-more-than-one-kind).

## Phases

| Phase | Done when | Branch | PR | Status |
| --- | --- | --- | --- | --- |
| 1. Who gets what: the cost table with its two solvers, and three ways a target moves | The Hungarian solver finds the lowest total of 10,000 small tables whose every answer was tried, and no larger total than the greedy one on large ones. Each motion model meets its closed form, and one long step gives what many short ones do. | | | Planned |
| 2. Moving targets and the detection sensor, in scenario files and logs too | Over 10,000 looks, misses, false alarms and noise come at the rates that were set. Nothing is seen through a wall. One more target changes no draw of another. | | | Planned |
| 3. The tracker and its score | The second half of the gate holds. A reading that gives only a direction sharpens a track, and a track that a sensor cannot see now is charged with no miss. The score counts swaps, misses and false tracks as by hand. | | | Planned |

Phase 1 needs the first phase of the [filters](filters.md) for its motion models, and phase 2 needs nothing but the simulator, so the two can be built side by side.

The least certain part is how the tracker takes readings of any kind, which is still on the milestone's To settle list. It is settled when phase 3 is planned, and no other phase waits for it.
