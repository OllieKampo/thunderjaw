# thunderjaw-lab

Release 0.3.0. The lab scores a setting of any algorithm over many seeded runs, and searches for a better one.

## Modules

The crate, its dependence on core alone, its releases, its optimisers, its Python reach and its outside reach were decided on 19 December 2026.

**Decided (23 December 2026):** the crate takes the shape described on this page.

- **Seeds.** Every setting is tried on the same seeds, so two settings are compared seed by seed. The best one is then compared with today's setting on fresh seeds that the search never saw, and that is the result reported.
- **Ranking.** A setting with fewer failed runs is better, then the limits decide in the order given, and then the goal. There are no weights. A mistake in the objective's code stops the experiment.
- **Determinism.** A search asks for whole batches, so results and record files are the same whatever the number of threads. A record is one line of JSON for each run, without clock times.
- **Searches.** CMA-ES takes new seeds for every cloud and answers with the middle of the last one. The Pareto search uses the Bayesian map on another mix of the goals each time. Bayesian optimisation moves up to 0.4.0, and successive halving moves to 0.7.0 in its place.
- **Numbers.** Settings and scores are `f64` only. This is the one exception to the rule that every crate is generic over f32 and f64, and what is tuned may use either.
- **No** `rayon`**.** Threads from the standard library are enough, so the crate also builds for `wasm32`. A sweep is a grid over one parameter.
- **Scenarios.** A parameter's name is its place in the scenario's file, such as `scenario.robots.rover.sensors.lidar.hz`.
- **Filter noise.** It is tuned for the readings that the filter finds likely, which needs no true pose, with the error and the surprise reported beside it.

<!-- -->

```text
setting.rs       Setting: one value for each parameter, by name; fills a settings type of any crate
space.rs         Space: named parameters, each continuous, integer, log-scaled or a choice, with bounds
score.rs         Scores of one run, Goal, Limit, and how a setting's runs become its rank
objective.rs     Objective trait: a setting and a seed in, scores out; other Rust projects can implement it
experiment.rs    Experiment: a space, goals, limits, a search, seeds and a budget, loaded from and saved to TOML
runner.rs        runs trials in parallel on threads and hands them over in order; Results: best, gain, front
record.rs        one line of JSON for each run, so a run can be compared, repeated and continued
training.rs      Training: reads the record of a training run, a line for each round (0.8.0)
stats.rs         Summary and Comparison with 95% ranges; Rule: acceptance checks on fresh seeds, such as at most 3 failures in 100 (decided 22 December 2026)
search/          Search and Hunt traits, for a search of your own
├── grid.rs      grid search, and a sweep with one parameter (0.3.0)
├── random.rs    random search, spread evenly (0.3.0)
├── cma_es.rs    CMA-ES (0.4.0)
├── bayes.rs     Gaussian-process Bayesian optimisation (0.4.0)
├── halving.rs   successive halving: drops weak settings early across seeds (0.7.0)
└── pareto.rs    Pareto multi-objective search (0.9.0)
scenario.rs      behind the sim feature: a scenario file as an objective, scored by its pass conditions and logged values (0.4.0)
bin/lab.rs       behind the sim feature: tunes or accepts a scenario from the command line (0.4.0)
```

From 0.6.0 the crate is bound into `thunderjaw.lab`, where an objective can also be a Python function. It runs in that Python process, on one thread unless asked for more. A process protocol for programs in any language follows after 1.0.0.
