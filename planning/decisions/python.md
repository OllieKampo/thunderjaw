# Decisions: Python

Choices that constrain later work, newest first. This file covers the Python package and its bindings. To change one, add a new entry that says what it replaces and why. Do not edit or argue an old one.

Entries up to 2026-12-26 were made while the design was written, before this repository held it. Each is the developer's own decision unless it says a proposal was accepted, and each keeps the wording it was recorded in, with its reason in its own sentences and any later change noted inside it. What an entry leaves as a proposal is settled when its release opens.

2026-12-23 · In Python, Thunderjaw accepts another library's transform wherever it takes one of its own, and neither package depends on the other. Dropped on 27 December 2026 (the entry of that date in [project](project.md)).

2026-12-14 · Controllers, filter models, sensors and kinematic robots can be written as Python classes. They run in a Python process only and never in batched training.

2026-12-14 · The Python package keeps its own version and stays below 1.0.0 when the crates freeze. It freezes later, once it has had outside use.

2026-12-14 · Python work starts in the first release after 0.4.0 and rides the existing releases as a track with its own gates. No Rust release waits for its bindings, except 0.8.0, whose gate is training from Python.

2026-12-14 · The Python package is one distribution, `thunderjaw`, with one compiled module and a sub-package per area, the gym included.

2026-12-14 · Most features are reachable from Python, scenario building and simulation assets included, as long as the quality of Thunderjaw as a whole does not suffer.

2026-12-14 · The bindings live in separate crates under `python/`, and the published crates stay free of Python.

2026-12-14 · Thunderjaw has a Python integration built with PyO3 and maturin.
