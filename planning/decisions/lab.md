# Decisions: Lab

Choices that constrain later work, newest first. This file covers `thunderjaw-lab`: experiments, benchmarks and tuning. To change one, add a new entry that says what it replaces and why. Do not edit or argue an old one.

Entries up to 2026-12-26 were made while the design was written, before this repository held it. Each is the developer's own decision unless it says a proposal was accepted, and each keeps the wording it was recorded in, with its reason in its own sentences and any later change noted inside it. What an entry leaves as a proposal is settled when its release opens.

2027-01-02 · The lab's command-line tool, and a scenario file as what it tunes, are a launch item of 0.4.0. Sketch 8 put the tool there and no milestone had it. A scenario can name the program that drives it only from 0.4.0, with the demos crate, and until then it holds little to tune. In 0.3.0 the first experiment, which tunes a filter's noise, is a program of its own that one command starts. Building both in 0.3.0 was the alternative. Proposal accepted.

2027-01-01 · The crate keeps the name `thunderjaw-lab`, which was a proposal until now. It covers experiments, sweeps and tuning alike, and the app's Lab tab and `thunderjaw.lab` in Python already go by it. `thunderjaw-tune` leaves out the experiments, and `thunderjaw-bench` sounds like a speed benchmark, which it is not. All three were free on crates.io that day. Proposal accepted.

2026-12-23 · The lab: every setting is tried on the same seeds and the best one is reported against today's setting on fresh ones, a mistake stops an experiment while a run that went badly ranks last, limits come before goals and nothing is weighed, a search asks for whole batches so that threads never change a result, CMA-ES takes new seeds for every cloud, several goals are searched with the Bayesian map, Bayesian optimisation ships in 0.4.0 and successive halving in 0.7.0, the lab is the one crate that is f64 only, it does without rayon and builds for wasm32, a sweep is a grid over one parameter, a record is one line of JSON for each run without clock times, a scenario's parameters are named by their place in its file, and filter noise is tuned for likely readings.

2026-12-19 · Algorithms outside Thunderjaw reach the tool through a Rust objective trait or through Python. A process protocol for programs in any language comes after 1.0.0.

2026-12-19 · Python drives the tool from step 2 of the Python track (0.6.0), and an objective can be a Python function, run in that Python process.

2026-12-19 · Optimisers arrive by demo need: CMA-ES and successive halving in 0.4.0, Gaussian-process Bayesian optimisation in 0.7.0, Pareto multi-objective search in 0.9.0. Changed on 23 December 2026: Bayesian optimisation comes in 0.4.0 and successive halving in 0.7.0 (the entry of that date on the lab).

2026-12-19 · Thunderjaw-lab starts in 0.3.0 with the experiment runner, seed sweeps, and grid and random search, first tuning filter noise. It is published with 0.4.0 and grows each release with what that release's demo tuning needs.

2026-12-19 · The benchmarking and tuning tool is its own crate, thunderjaw-lab, depending only on core so that other projects can use it without the simulator. Simulator scenarios plug in behind a feature.

2026-12-18 · Thunderjaw holds a general tool for experimental benchmarking of algorithms and optimisation of their parameters, so that algorithms in Thunderjaw and elsewhere are designed and improved deterministically. Its crate, releases and reach were decided on 19 December 2026 (the entries of that date).
