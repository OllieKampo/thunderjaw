# Planning

What is being built, in order. This page is the public roadmap.

Twelve releases lead to 1.0.0, in four phases. Each release adds one capability, ends at a gate that can be measured, and leaves the workspace building and tested. The design they build is in [`docs/`](../docs/README.md).

| Release | Phase | What it is for | Status |
| --- | --- | --- | --- |
| [0.1.0 Foundations](milestones/0.1.md) | 1 | A workspace that builds and tests, and the types that every crate shares | Released 2026-12-28 |
| [0.2.0 Simulator spine](milestones/0.2.md) | 1 | A kinematic robot drives a world with sensors, with or without a window | Open |
| [0.3.0 Estimation](milestones/0.3.md) | 1 | Filters and trackers run live against the simulator | Planned |
| [0.4.0 Planning and control, first public release](milestones/0.4.md) | 1 | The robot plans through a drawn world and follows the path | Planned |
| [0.5.0 Articulated dynamics](milestones/0.5.md) | 2 | A jointed robot moves correctly under gravity and joint torques, with no contact yet | Planned |
| [0.6.0 Contact and actuators](milestones/0.6.md) | 2 | The quadruped model stands, falls and lands as it does in MuJoCo | Planned |
| [0.7.0 Gait testing](milestones/0.7.md) | 2 | The robot's own control loop runs against the simulator | Planned |
| [0.8.0 Gait training](milestones/0.8.md) | 2 | A walking policy trains in Thunderjaw from Python | Planned |
| [0.9.0 Point clouds and mapping](milestones/0.9.md) | 3 | Simulated lidar scans become clouds, and clouds become maps | Planned |
| [0.10.0 SLAM](milestones/0.10.md) | 3 | The robot builds the map and its own position at the same time | Planned |
| [0.11.0 Command](milestones/0.11.md) | 4 | An outside system drives simulated robots | Planned |
| [1.0.0 Stable](milestones/1.0.md) | 4 | No new features | Planned |

- **Phase 1.** Navigation core. It ends with the first public release: a simulated wheeled robot that estimates its state, plans a path and follows it.
- **Phase 2.** Legged dynamics. It ends with Thunderjaw trusted as a gait simulator: a policy trained in it walks in MuJoCo, and one trained in MuJoCo walks in it.
- **Phase 3.** Perception. It ends with a robot that maps a world it has never seen and knows where it is in that map.
- **Phase 4.** Command and stable. It opens the simulator to outside systems and then freezes the public APIs.

Python bindings are not a phase. They run beside phases 2 to 4 as the [Python track](../docs/python.md#the-python-track), and each step ships inside a release that is already here.

A milestone that is still *Planned* lists its goals as the design gives them. Their checks, and what the release promises its users, are set when it opens.

## How versions work

- **A release number is the workspace's.** A release is a tag on the repository and the version of the app. It is also the version of every published crate, the `thunderjaw` umbrella crate included (decided 22 December 2026, widening the decision of 20 December 2026 that the umbrella carries it).
- **Every crate carries the release number.** A crate is first published at the number of the release that publishes it, so `thunderjaw-filters` is 0.4.0 at the 0.4.0 launch. Every published crate is then bumped with each release, changed or not, so one number says which crates work together. All crates reach 1.0.0 together. Decided (22 December 2026); before that each crate kept its own version from 0.1.0.
- **The Python package keeps its own version.** It starts at 0.1.0 when it first goes to PyPI. It stays below 1.0.0 when the crates freeze and reaches its own 1.0.0 later, once it has had outside use. Decided (14 December 2026).
- **Releases 0.1.0 to 0.3.0 publish only `thunderjaw-core` and the umbrella crate.** The repository is public from 0.1.0 (decided 24 December 2026; before that these three were to stay private), and those two crates are on crates.io from 0.1.0 (decided 26 December 2026). Release 0.4.0 is the first full public one: the other finished crates join them, and the app's installers go on the repository's release page.
- **A release ships when every goal of its milestone is done.** Each release is a milestone, and its gate is one of the goals (decided 21 December 2026). There are two exceptions. The items of 0.4.0 are marked launch or may follow in 0.4.x, and it ships when its launch items and its gate are done (decided 22 December 2026). In 0.5.0 the three goals of the Sky watch demo may follow in 0.5.x, and every other goal has to be done (decided 1 January 2027). The gate runs in CI, which runs in three tiers (decided 21 December 2026): fast gates on each change; the MuJoCo, lab-sweep and private-loop gates nightly; policy training and headline video regeneration once per release. The feature list under each release is the work expected to get there. It can change, and milestones can be added, as the work needs (decided 21 December 2026). Before a release ships, a product owner agent checks it against what its milestone promised users, and an enthusiast agent offers ideas for later; from 0.4.0 a first-use tester and an auditor join them (decided 24 and 25 December 2026).
- **Minor releases may break APIs until 1.0.0.** Each release's changelog says what changed for users.
- **nalgebra is the one crate below 1.0 in public functions.** A breaking nalgebra release means a breaking Thunderjaw release, before 1.0.0 and after it. Decided (22 December 2026).
- **Phase 2 work may start once 0.2.0 is done.** Dynamics and gait need only `core` and `sim`, so 0.5.0 to 0.8.0 can be built alongside 0.3.0 and 0.4.0, but releases still ship in number order: a finished release waits for the ones before it (decided 20 December 2026). Phase 3 depends on phase 1. 0.11.0 keeps the order too: work on link may start once 0.2.0 is done, but it ships after 0.10.0, because shared frontiers and Fleet need the Explorer (decided 21 December 2026).
- **Proposals are settled when their release starts.** Each milestone has a To settle list naming the proposals inside decided items that it touches: module layouts, algorithm variants, references, parameters and Python step contents. Each gets a decision when work on that release begins (decided 20 December 2026).

## Why the workflow looks like this

- **Write down only what an agent cannot find in the repository.**
  `AGENTS.md` holds the commands, the rules and the definition of done.
- **One home per rule.** A rule lives in one file, and other files link
  to it.
- **Enforce, do not remind.** Anything that must hold every time is a
  check in `just rules`, in CI or in a hook. Prose is kept for judgement.
- **Procedures load on demand.** A step done only sometimes is a skill,
  read when it is used, and each arrives with the release that first
  needs it.
- **Records are editable by hand.** No record needs a custom tool to stay
  consistent, so any editor or agent can follow the workflow.
- **Limits are checked.** `just rules` counts the words in every file
  below, leaving out a table's pipes and rules, and fails over the limit. Reaching a limit is a prompt to cut or
  split. Raising one is a decision, recorded in `decisions/workflow.md`.

## The records

| Record | Where | Written | Words |
| --- | --- | --- | --- |
| Milestone | `milestones/<release>.md`, from [its template](milestones/TEMPLATE.md) | One for each release, ahead of time. The start-milestone skill opens it, and the branch that meets a goal marks it *Done* | 1,000 |
| Roadmap | `roadmaps/<feature>.md`, from [its template](roadmaps/TEMPLATE.md) | When one goal needs more than one branch. Every roadmap belongs to a milestone | 800 |
| Branch plan | `plans/<branch>.md`, from [its template](plans/TEMPLATE.md) | First commit of a branch that may outlast a session. Deleted before its pull request opens | 800 agreed, 600 on where it stands |
| Decisions | `decisions/<area>.md` | When a choice constrains later work | 3,000 a file |
| Changelog | [`changelogs/<release>.md`](../changelogs/), from [its template](../changelogs/TEMPLATE.md) | One for each release, an entry with each change | 1,000 for users, 500 internal |

A milestone's status is *Planned*, *Open* or *Released* with its date, and
more than one can be open. A goal's is *To do*, *In progress*, *Done*,
*Deferred* or *Dropped*. A roadmap's and a phase's is *Planned*,
*In progress*, *Done* or *Dropped*. `just status` reads them, and
`just rules` refuses any other.

A decision is one entry in the file for its area: [project](decisions/project.md), [workflow](decisions/workflow.md), [core](decisions/core.md), [sim](decisions/sim.md), [scenarios](decisions/scenarios.md), [estimation](decisions/estimation.md), [planning-control](decisions/planning-control.md), [dynamics](decisions/dynamics.md), [perception](decisions/perception.md), [link](decisions/link.md), [lab](decisions/lab.md), [app](decisions/app.md) or [python](decisions/python.md). Each has its date, the choice, the reason, and whether the
developer made it or accepted a proposal. Entries are newest first. To
change one, add a new entry that says what it replaces and why. Do not
edit or argue an old one.

Bugs and follow-ups are
[GitHub issues](https://github.com/OllieKampo/thunderjaw/issues), not
files here. How to work on a milestone is in [`AGENTS.md`](../AGENTS.md).

## After 1.0.0

These are deferred on purpose, so that 1.0.0 stays reachable. Each is an addition that does not break a 1.0.0 API.

| Crate | Deferred |
| --- | --- |
| `filters` | Square-root and information forms, smoothers |
| `tracking` | Interacting multiple models, JPDA |
| `cloud` | Generalised ICP, NDT, PLY and PCD files |
| `mapping` | Elevation maps for legged robots, octree storage, graph-based maps (proposal) |
| `slam` | 3D lidar SLAM, lidar-inertial odometry, `faer` in place of the crate's own sparse solver if maps outgrow it, robots that work out from what they see where they stand to each other (decided 25 December 2026), and with that, robots that hand each other pieces of their graphs and join them (decided 1 January 2027) |
| `planning` | Hybrid A\*, state lattices, further local planners |
| `control` | Model predictive control |
| `dynamics` | Contact between robots and between a robot's own parts, closed kinematic loops, model-based leg control and hand-built gaits |
| `gym` | More robots and tasks; Thunderjaw's own PPO, on a borrowed neural-network crate (decided 19 December 2026) |
| `link` | Fleet-level commands |
| `sim`, `mapping`, `nav` | Buildings with several levels, joined by stairs or ramps, with a map and an Explorer for each level, and a radio that loses more through a floor (decided 1 January 2027) |
| `lab` | A process protocol so programs in any language can be scored: each trial's parameters and seed go in, its scores come out (decided 19 December 2026) |

The Python package continues after 1.0.0 as well. Its own 1.0.0 comes once it has had outside use, as decided on 14 December 2026. A Python client for `link` comes earlier, in 0.11.0, for the Fleet demo (decided 21 December 2026).
