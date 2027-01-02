# Repository, licensing and publishing

Development happens in one repository, public from 0.1.0 (decided 24 December 2026, over a proposal of going public at 0.4.0). `thunderjaw-core` and the umbrella crate are published from 0.1.0 (decided 26 December 2026), the other crates from 0.4.0, and the app is a free download.

One rule follows from publishing: a published crate ships its source, so nothing proprietary can sit inside a published crate or be a dependency of one. The line between public and private runs between repositories, never through a crate.

## Workspace layout

One Cargo workspace holds the published crates, the app and everything that tests them.

```text
thunderjaw/
├── Cargo.toml              workspace members, the one version every crate carries, shared dependency versions, lints
├── AGENTS.md               map of the repository, commands and rules; crates/, apps/ and python/ add their own
├── crates/
│   ├── thunderjaw-core/
│   ├── thunderjaw-filters/
│   ├── thunderjaw-tracking/
│   ├── thunderjaw-cloud/
│   ├── thunderjaw-mapping/
│   ├── thunderjaw-slam/
│   ├── thunderjaw-planning/
│   ├── thunderjaw-control/
│   ├── thunderjaw-nav/
│   ├── thunderjaw-sim/
│   ├── thunderjaw-dynamics/
│   ├── thunderjaw-gym/
│   ├── thunderjaw-link/
│   ├── thunderjaw-lab/
│   └── thunderjaw/         umbrella crate
├── apps/
│   ├── shell/              shared Rust crate: frame encoding, and which frame goes to the window when; without Tauri
│   ├── ui/                 shared front-end package: 3D view, plots, panels, video export from Replay
│   ├── desktop/            the one Tauri app, with its commands: a workspace each for estimation, planning, mapping and simulator
│   └── web/                the Planner race built for the browser (0.4.0)
├── demos/                  unpublished crate: the headline demos as whole programs, and the program that plays them (decided 25 December 2026)
├── python/                 the Python package and its binding crate, shown under Python bindings
├── scenarios/              scenario files for the app, tests and benchmarks
├── reference/              MuJoCo comparison scripts, in Python on the official mujoco package (decided 22 December 2026), and recorded trajectories
├── sketches/               the frozen trial code behind the API sketches: a Cargo workspace of its own, outside the checks
├── docs/                   the design, one page for each crate, with the views of the app, the API sketches and the logo
├── planning/               milestones, roadmaps, branch plans and decisions (decided 24 December 2026)
└── changelogs/             one file for each release
```

The quadruped's policy and robot loop live in a small private repository of their own (decided 24 December 2026).

**Decided (25 December 2026):** the headline demos live in one crate, `demos`, which is not published. A scenario file names the program that drives it, with its settings, in its `[program]` section. The app, the command line, CI, the lab and Python all play the same program, and the lab can tune any setting in that section. The demos use Thunderjaw through the umbrella crate, so they also show that its names fit together.

## Anatomy of a crate

Every published crate has the same shape, shown here for `thunderjaw-filters`.

```text
thunderjaw-filters/
├── Cargo.toml
├── README.md               what the crate does, with one runnable example
├── src/
│   ├── lib.rs              crate docs, feature gates, public re-exports
│   ├── error.rs            the crate's one error type
│   └── ...                 one module per algorithm or concept
├── examples/               one small program per headline feature
├── tests/                  integration tests that run simulator scenarios
└── benches/                benchmarks for the hot paths, which `just bench` runs
```

- **Flat public surface.** `lib.rs` re-exports every public type, so users write `thunderjaw_filters::Ekf` and never a deep module path.
- **One error type.** Each crate has one `Error` enum and a `Result<T>` alias.
- **Two standard features.** `serde` is optional in every crate but those that read and write files themselves, such as `sim` with its scenarios (decided 1 January 2027). `std` is a default feature in the `no_std` crates. Any other feature is listed with its crate below.
- **Two layers of tests.** Unit tests beside the code check the mathematics against closed-form answers. Integration tests under `tests/` run a simulator scenario with a fixed seed and check a number.
- **The simulator is a dev-dependency.** Algorithm crates use `thunderjaw-sim` in tests and examples only, so the published dependency graph stays one-way.
- **References in the docs.** Each algorithm's module doc names the paper or textbook it follows.

## Dependencies

No algorithm crate depends on the simulator, and only the gym crate, and the sim features of the link and lab crates, sit above it, with the unpublished demos and binding crates above them all. The diagram in the [overview](overview.md#architecture) shows the same graph as a picture.

| Crate | Thunderjaw crates it uses | External crates | `no_std` | `wasm32` |
| --- | --- | --- | --- | --- |
| `thunderjaw-core` | None | `nalgebra`, `rand_chacha` | Yes | Yes |
| `thunderjaw-filters` | `core` | `nalgebra` | Yes | Yes |
| `thunderjaw-tracking` | `core`, `filters` | `nalgebra` | No | Yes |
| `thunderjaw-cloud` | `core` | `nalgebra` | No | Yes |
| `thunderjaw-mapping` | `core` | `nalgebra` | No | Yes |
| `thunderjaw-slam` | `core`, `filters`, `cloud`, `mapping` | `nalgebra` | No | Yes |
| `thunderjaw-planning` | `core` | `nalgebra` | No | Yes |
| `thunderjaw-control` | `core` | `nalgebra` | Yes | Yes |
| `thunderjaw-nav` | `core`, `filters`, `planning`, `control`, and `mapping` from 0.10.0 | `nalgebra` | No | Yes |
| `thunderjaw-sim` | `core`, and `dynamics` behind a feature | `nalgebra`, `parry3d`, `postcard`, `serde`, `toml` | No | Yes |
| `thunderjaw-dynamics` | `core` | `nalgebra`, `glamx`, `mjcf-rs`, `roxmltree` | No | Yes |
| `thunderjaw-gym` | `core`, `filters`, `sim`, `dynamics` | `rayon`, `safetensors`, `serde`, `toml` | No | No |
| `thunderjaw-link` | `core`; `sim` behind the feature `sim`, for the server that steps a simulation (decided 22 and 25 December 2026) | `serde` and `postcard` for the schema, and `mavlink` behind the bridge's feature. No `tokio`, because the link runs on the standard library's threads; an async client behind an optional `tokio` feature may join when an outside system needs it (decided 25 December 2026) | No | No |
| `thunderjaw-lab` | `core`, and `sim` behind a feature | `nalgebra`, `serde`, `serde_json`, `toml` | No | Yes |
| `thunderjaw` | All, one feature each | None | Follows the features on | Follows the features on |

The `wasm32` column is the target, and for a crate that is built a result: CI runs its tests in WebAssembly. For `dynamics` it depends on the model readers building there, which is one of the dependency checks listed in the [overview](overview.md#open-questions).

`serde` is left out of the table where a crate offers it as an optional feature.

The two crates under `apps/` are left out of the table because they are not published. They share the workspace's one lock file, so the app and a program in the same checkout use the same versions. The window's crate needs a newer Rust than the published crates promise, and Node and a web view to be built, so `just check` and the check on the oldest Rust leave it out, and `just check-app` checks it (decided 1 January 2027).

The binding crate under `python/` is left out of the table because it is not published. It uses every crate in the table with `pyo3` and `numpy`, and no published crate depends on it or on either of those two. The demos crate is left out for the same reason. It uses Thunderjaw through the umbrella crate, and the binding crate uses it.

## What is public

**Decided (21 December 2026).** The quadruped's MuJoCo model and its fitted actuator parameters are public, so the 0.5.0 and 0.6.0 gates and the checks against MuJoCo run anywhere. Its ONNX policy and its Rust robot loop stay private, in a repository of their own: the gates that use them, from 0.7.0, run in that repository's CI, and public demos that need them ship as videos. More can be opened later. Nothing else is proprietary (decided 21 December 2026): the development workflow, with its skills, agents, hooks and planning records, is public, so outside contributors and their agents can follow it, and the crates, the app, the Python package and the scenarios are all in the public repository. Whether the free app download carries the policy and loop compiled in is settled when 0.7.0 starts. Decided (22 December 2026): a policy trained only in the public gym on the public model is published from 0.8.0, and the public demos run on it, so anyone can run Errand; the hardware-tuned policy and the robot loop stay private. A proposal, settled when 0.8.0 starts: the public policy runs through the Walking view's policy player and not the private loop, it is retrained with the other training runs once per release, and the Shove test and Two-way trot keep their videos of the private policy beside it. Decided (24 December 2026): the gym's own small network runner plays the public policy, from a safetensors file that names its task and its robot.

## Workflow

**Decided (21 December 2026).** The project is long-term with no delivery deadlines, and most of its milestones and design are written ahead of time, so it has no iterations. Each release is a milestone, and it ships when all of its goals are done. Decided (22 December 2026): 0.4.0 is the one exception; its items are marked launch or may follow in 0.4.x, and it ships when its launch items and its gate are done. Decided (1 January 2027): 0.5.0 is a second one, for the three goals of the [Sky watch](demos.md#sky-watch-050) demo alone. A feature roadmap is written ahead of time for a large feature that clearly needs that detail, or when a goal that looked small clearly needs more than one branch; every roadmap belongs to a milestone. There is one changelog for each release. Milestones can be changed, and new ones added, as the work needs.

**Decided (24 December 2026).** What the workflow is made of. [`AGENTS.md`](../AGENTS.md) and [`planning/README.md`](../planning/README.md) hold the rules themselves.

- **Skills:** ten, each arriving with the release that first needs it. start-milestone, plan-roadmap, plan-branch, finish-branch and release at 0.1.0, run-app at 0.2.0, add-algorithm and run-experiment at 0.3.0, bind-python at 0.5.0 and train-policy at 0.8.0.
- **Reviewers:** a general reviewer, which reports only what makes a branch wrong, its paperwork included; an architect when a branch crosses crates; and a performance hawk when it changes a step loop, a solver, a planner or a benchmark (decided 25 December 2026).
- **Agents for a release:** four run only before a release. A first-use tester, from 0.4.0, asks whether an agent that has never seen a package can use it correctly at the first try. A product owner, from 0.1.0, asks whether the release delivers what its milestone file promised its users. An auditor, from 0.4.0, asks whether the crates and packages install and run on every Python version, Rust version and system we promise: scripts do the installs, and the auditor checks that they covered every promise. Any of these three can hold a release, and the developer decides each finding. An enthusiast, from 0.1.0, asks what the release makes possible that isn't planned, and what else would improve Thunderjaw. Its ideas are inspiration only: nothing is planned because it suggested it, and it holds nothing up. Decided (24 December 2026 for the first-use tester, 25 December for the other three).
- **Files:** a milestone file for each release, feature roadmaps, branch plans, decisions split by area, and one changelog for each release with a section for its gate's measurements. A branch plan is detailed enough that a branch that runs long can be stopped and picked up later.
- **Size limits, in words, which the check enforces:** 800 for the root `AGENTS.md`, 400 for a folder's, 500 for a skill or an agent, except 1,200 for the reviewer, 900 for plan-branch, 700 for finish-branch and 300 each for the product owner, the auditor and the enthusiast, 10,000 for all of these together (raised from 8,000 on 25 December 2026, for the release agents and the longer reviewer), and 1,400 for a branch plan, of which 800 are what the developer agrees and 600 say where the work stands.
- **Settled when 0.1.0 opened (26 December 2026):** the wording of each skill and agent and the sections of each template, and that `thunderjaw-core` and the umbrella crate are published from 0.1.0 while the other crates and the installers wait for 0.4.0.

## Licensing and publishing

| Item | Proposal |
| --- | --- |
| Crate licence | MIT OR Apache-2.0, the Rust convention |
| App licence | Free to download; source under MIT OR Apache-2.0, the same as the crates (decided 21 December 2026) |
| Versioning | Every published crate, the umbrella included, carries the workspace release number under semantic versioning. A crate is first published at the number of its release, 0.1.0 for `thunderjaw-core` and the umbrella (decided 26 December 2026) and 0.4.0 for the next seven, and all are bumped with every release (decided 22 December 2026; before that only the umbrella carried the release number and each crate kept its own version) |
| Crate releases | To crates.io with each release, all crates at one version. A crate joins once its app view and tests exist, except `thunderjaw-core` and the umbrella, which are there from 0.1.0. The developer publishes 0.1.0 by hand, because crates.io lets CI publish a crate only after a person has. From 0.2.0 CI does it by trusted publishing, without a stored token (decided 27 December 2026): a workflow started by hand packs and tests the crates, waits for the developer's approval, uploads the same files and tags the commit (decided 31 December 2026). A crate's first version still goes up by hand |
| App releases | Installers attached to releases on the public repository, for Windows, macOS and Linux from 0.4.0. Decided (21 December 2026): they ship unsigned, with install notes for the warnings Windows and macOS show, and the Windows and macOS installers are signed before 1.0.0. Decided (22 December 2026): the app has no updater until then and shows a link when a new version is out, and the macOS builds are ad hoc signed from 0.4.0 |
| Rust | 2024 edition, stable toolchain only. The published crates support Rust 1.89 and later, raised only in a new release and only when something needed asks for more (decided 26 December 2026) |
| Names | Check that `thunderjaw` and the `thunderjaw-*` names are free on crates.io and the Python package name is free on PyPI, and reserve them before the first release. Checked 21 December 2026: all free. Checked again on 25 December 2026: still all free. crates.io does not allow a crate that only holds a name, so `thunderjaw` and `thunderjaw-core` are held from 0.1.0 and each other name once its crate is published (decided 26 December 2026). |
| Python package | One distribution named thunderjaw with its own version, released to PyPI from CI by trusted publishing; the binding crate is never published to crates.io |
| Python versions | 3.12 and later, with free-threaded builds a first-class target |

**Decided (22 December 2026).** Until its builds are signed the app has no updater, and it shows a link when a new version is out. The macOS builds carry an ad hoc signature from 0.4.0, which Macs with Apple silicon need before they will run an app; this is not the Developer ID signing that comes before 1.0.0. The route for signing the Windows builds is chosen when signing work starts, before 1.0.0, because prices and rules may have changed by then. Whether the app updates itself once its builds are signed is not decided.
