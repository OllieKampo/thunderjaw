# Roadmap: the lab

**Status:** Planned

**Goal:** G13 and G17 of [0.3.0](../milestones/0.3.md)

Any algorithm's settings can be tried in many seeded runs, and the best ones come with a figure for how much better they are. It takes two branches because running an experiment so that it always repeats, and judging what came out, each need their own tests.

## Scope

- **In:** the parts of the [lab page](../../docs/lab.md) that are marked 0.3.0, with the comparisons and the acceptance rule that say what a result is worth. The run-experiment skill.
- **Out:**
  - Scenario files as experiments and the command-line tool, CMA-ES and Bayesian optimisation, and the app's Lab view (0.4.0).
  - Python (0.6.0), and the other searches (0.7.0 and 0.9.0).
  - Publishing `thunderjaw-lab`, which joins crates.io at 0.4.0.

The trial code of [sketch 8](../../docs/sketches/08-lab.md) has tried these shapes.

## Phases

| Phase | Done when | Branch | PR | Status |
| --- | --- | --- | --- | --- |
| 1. Experiments: settings, scores, the grid and the random search, the runner and its record | The same experiment leaves the same record, byte for byte, on one thread and on eight. One that was stopped goes on from its record to the same end. On a function whose best setting is known, the grid finds the nearest of its points. | | | Planned |
| 2. What a result is worth: comparisons and the acceptance rule, the first experiment and the run-experiment skill | The 95% ranges hold the true value in 94 to 96 of 100 made-up experiments. One command tunes a filter's noise, and on fresh seeds the new settings are better than wrong ones by more than luck. | | | Planned |

Phase 1 needs only `core`, so it can be built beside everything else in 0.3.0. Phase 2 needs the first phase of the [filters](filters.md), for there has to be something to tune.
