# Design

The design of Thunderjaw: what it is for, how its crates fit together, and what each one holds. It was written before the code, so most of it describes what is planned, release by release. The releases themselves are in [`planning/`](../planning/README.md).

A statement marked Decided is the developer's decision and carries its date, and the full list is in [`planning/decisions/`](../planning/README.md#the-records). Everything else is a proposal. Proposals inside decided items are settled when work on their release starts, and each release lists them under To settle in its [milestone](../planning/README.md). No design choice is open.

A design change is agreed with the developer, then written here in the same branch as the code it affects.

## The whole

| Page | What it holds |
| --- | --- |
| [Overview](overview.md) | Goals and non-goals, the architecture, the shared conventions, every crate at a glance and the build order |
| [Conventions](conventions.md) | Frames, units, rotations and numbers: the rules every crate, the app and Python follow |
| [Repository](repository.md) | The workspace layout, the shape of a crate, the dependencies between crates, what is public, licensing and publishing |
| [Algorithms](algorithms.md) | The loop the algorithms form, what each release adds, what the set can build, and the gaps and choices that were settled |
| [Demos](demos.md) | The six headline demos, the supporting ones and the rules each follows |
| [The app](app.md) | The four workspaces, how a view is built, how gates are checked, the colours |
| [Views of the app](views.md) | A drawing of each view, as an image and as an HTML file |
| [Logo](logo/README.md) | Each version of the logo and where to use it |
| [Python](python.md) | What the Python package offers, the rules that keep it from costing the crates anything, and its steps |
| [Training and testing a gait](gait.md) | What a simulator needs before a walking policy can be trusted in it |
| [API sketches](sketches/README.md) | Indicative Rust and Python for every part of the planned API, in twenty chunks, with what each chunk's code was checked against |

## The crates

| Crate | Page | First release |
| --- | --- | --- |
| `thunderjaw-core` | [Shared types, frames, time and seeded noise](core.md) | 0.1.0 |
| `thunderjaw-sim` | [World, clock, robots, sensors, scenarios and replay](sim.md) | 0.2.0 |
| `thunderjaw-filters` | [State estimation](filters.md) | 0.3.0 |
| `thunderjaw-tracking` | [Multi-target tracking](tracking.md) | 0.3.0 |
| `thunderjaw-lab` | [Benchmarking and tuning](lab.md) | 0.3.0 |
| `thunderjaw-planning` | [Path planning](planning.md) | 0.4.0 |
| `thunderjaw-control` | [Control](control.md) | 0.4.0 |
| `thunderjaw-nav` | [Navigation](nav.md) | 0.4.0 |
| `thunderjaw` | [The umbrella crate](umbrella.md) | 0.1.0 |
| `thunderjaw-dynamics` | [Rigid-body dynamics, contact and actuators](dynamics.md) | 0.5.0 |
| `thunderjaw-gym` | [Training environments](gym.md) | 0.8.0, unpublished in 0.7.0 |
| `thunderjaw-cloud` | [Point-cloud processing](cloud.md) | 0.9.0 |
| `thunderjaw-mapping` | [Maps](mapping.md) | 0.9.0 |
| `thunderjaw-slam` | [Localisation and SLAM](slam.md) | 0.10.0 |
| `thunderjaw-link` | [External control](link.md) | 0.11.0 |
