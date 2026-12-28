# Decisions: Project

Choices that constrain later work, newest first. This file covers the project as a whole: scope, releases, versions, the repository, the workflow, CI and the demos. To change one, add a new entry that says what it replaces and why. Do not edit or argue an old one.

Entries up to 2026-12-26 were made while the design was written, before this repository held it. Each is the developer's own decision unless it says a proposal was accepted, and each keeps the wording it was recorded in, with its reason in its own sentences and any later change noted inside it. What an entry leaves as a proposal is settled when its release opens.

2026-12-27 · Thunderjaw uses no part of aloy, the developer's general-purpose library, so that the two projects stay distinct. Point clouds get an index and a disjoint set of their own ([perception](perception.md)), Python takes only Thunderjaw's own transforms, and the whole lab stays here. This replaces the entries of 23 and 24 December 2026 on another library. At the developer's word, older entries no longer name aloy, and one about it alone is gone. Their old wording is in the git history. The developer's own decision.

2026-12-27 · The developer publishes 0.1.0 by hand, since crates.io lets CI publish a crate only after a person has. From 0.2.0 CI does it, without a stored token. The tag follows the publish, so a fault found there can still be mended. Proposal accepted.

2026-12-27 · The app shell, its layout and the run-app skill move from 0.1.0 to 0.2.0. 0.1.0 is then the workspace, `thunderjaw-core` and the umbrella, its gate is core's transform and frame tests, and it no longer promises an app that opens. The two crates do not depend on the app, so they, and their names on crates.io, need not wait for it. The cost is a larger 0.2.0, and a first release with nothing to open. Keeping the shell in 0.1.0 was the alternative. This changes the entries of 26 December 2026 on what 0.1.0 promises and of 24 December 2026 on the ten skills, of which five now come at 0.1.0. Proposal accepted.

2026-12-27 · The project's logo is a hexagon that reads as a jaw closing on a lightning bolt: an indigo crown, a cyan T whose stem is the bolt, and a dark rose jaw with teeth. It takes the app's three accent colours, in their light and dark themes. The README shows it on a dark background of its own, because a version for each theme does not always follow GitHub's. The first concept, with a straight stem and no teeth, was the alternative. Proposal accepted.

2026-12-26 · The oldest Rust version that the published crates support is 1.89, and CI tests them on it. It is raised only in a new release, when nalgebra or something else that is needed asks for more, and the changelog says so. nalgebra 0.35 needs 1.89, so nothing lower is possible, and all the trial crates but the Python one compile on it. Supporting the latest six versions, which would leave out the Rust that Ubuntu 26.04 ships (1.93), and supporting only the version the project builds with were the alternatives. Proposal accepted.

2026-12-26 · `thunderjaw-core` and the umbrella `thunderjaw` are published on crates.io from 0.1.0, at the release's number like every crate, and again with each release after it. Until 0.4.0 the umbrella only passes on what core has. The other crates and the app's installers still wait for 0.4.0. It holds the two names that matter most, which crates.io allows once a crate has code, and publishing is practised on two small crates before nine go up at once. Their types will still change in 0.2.0 and 0.3.0, which versions below 1.0 allow and the READMEs say. The oldest Rust version they support is now settled for 0.1.0. Publishing core alone, and waiting for 0.4.0, were the alternatives. This changes the entry of 22 December 2026 on versions, which had both crates first published at 0.4.0. Publishing core was the developer's idea, and adding the umbrella a proposal, accepted.

2026-12-26 · 0.1.0 promises its users four things: the checks pass on Linux, macOS and Windows, the design can be read, the app opens on an empty world, and a Rust program can use `thunderjaw-core` for a robot's frames. The three drafts alone, which left the core crate to its own tests, and leaving out the line about the design, were the alternatives. Proposal accepted.

2026-12-26 · The wording of the workflow's skills, agents and templates is settled as written, with five fixes. The session hooks no longer need `just`, `finish-branch` opens a pull request in a way that a cloud session accepts, `AGENTS.md` covers a session without `just` and a branch that a session was given, frames and units are checked by the conventions page, and `plan-branch` says that a plan's commits stay in `main`'s history. A file that trips up real use is corrected in the branch where that happens. Going through each file first, and leaving the item open until the first crate had been built with them, were the alternatives. Proposal accepted.

2026-12-26 · The promise that the same source gives the same result on x86-64, aarch64 and wasm32 covers every crate that computes, which is all but `thunderjaw-link`. Covering only what the 0.4.0 demos use, and only core and the simulator, were the alternatives. The maths library is `libm`, through nalgebra's `libm-force`, as decided on 22 December 2026. nalgebra's fast matrix kernels, which its `std` feature brings, stay off in every build of ours, because they choose instructions by processor and change the last bits. Clippy refuses the platform's own maths functions on a plain f32 or f64. What this costs in speed is on the core page. A user's program that turns nalgebra's `std` on loses the promise for large matrices sized at run time. How the runs are compared is settled with 0.2.0. Proposal accepted.

2026-12-26 · Pull requests are merged with a merge commit and are not squashed, so the commits that were reviewed are the ones that land, and each pull request stays one unit in `main`'s history. Rebase and merge was the alternative. This replaces the squash merge that the workflow started with. The first pull request, which set the repository up, was the last to be squashed.

2026-12-26 · The project keeps the name Thunderjaw. The crate, Python package and npm names were free on 25 December 2026.

2026-12-25 · The headline demos as whole programs: they live in an unpublished demos crate that the app, the command line, CI, the lab and Python all play, a scenario file names its program and that program's settings under [program], a viewer's wall is put into the running simulation and kept in its log, RRT* and PRM take 10,000 samples in the Planner race, the handover between Navigator and gait stays in Errand until a second gait needs it, Errand does without the dynamic window planner and the error-state EKF, it learns its gyroscope's offset itself until 0.10.0 settles whether SLAM should, the yard is a fourth kind of generated place, a demo's thresholds count with sensor faults on as well as off, Fleet's robots are told where they were put down, three of them must be at least 1.5 times as fast as one in the middle of 16 offices, the Explorer looks for openings of 0.8 m in Fleet and 1 m elsewhere, a run that outside programs drive starts when all are there and ends when they have gone, and the Python type stubs are written from the Rust code.

2026-12-24 · When 0.1.0 starts, the whole design moves into the repository's `docs/` and the document it was written in is retired. Moving it a release at a time was the alternative.

2026-12-24 · Thunderjaw is developed in one repository, public from 0.1.0, with the quadruped's policy and robot loop in a small private one. This replaces the private repository with a public mirror, and the plan that 0.1.0 to 0.3.0 stay private. Going public at 0.4.0, which was the proposal, and keeping the mirror were the alternatives.

2026-12-24 · Every workflow file has a size limit that the check enforces: 500 words for a skill or an agent, but 1,200 for the reviewer, 900 for plan-branch and 700 for finish-branch, 10,000 for all standing rules (raised from 8,000 by the developer on 25 December 2026, for the release agents and the longer reviewer), 1,400 for a branch plan.

2026-12-24 · Planning lives in milestone files, feature roadmaps, branch plans and decisions split by area, with one changelog for each release that also holds its gate's measurements. Branch plans are detailed, so a branch that runs longer than expected can be stopped and resumed.

2026-12-24 · A finished branch is reviewed by one general reviewer with a correctness-only brief (chosen on 25 December 2026 in place of another project's branch reviewer). An architect joins when the branch crosses crates, a performance hawk when the branch changes a step loop, a solver, a planner or a benchmark (added on 25 December 2026), and a first-use tester runs before a publishing release. Three more agents run only at a release (added on 25 December 2026): a product owner that checks what was promised to users, an auditor that checks that scripts installed every crate and package on every promised version, and an enthusiast whose ideas are inspiration only. A clerk that checked a branch's records beside the reviewer was added on 24 December 2026 and dropped on 25 December 2026, because such a checker had made many false claims in another project.

2026-12-24 · The workflow has ten skills, each arriving with the release that first needs it, six of them at 0.1.0. plan-branch is a cut-down form of a longer skill, and finish-branch gains steps for the description and for review (both chosen on 25 December 2026).

2026-12-24 · Thunderjaw's point clouds take a nearest-point index, in place of kiddo, and a disjoint set from another library. Whether the general part of the lab moves there is decided later. Moving it now, and sharing nothing, were the alternatives. Changed on 27 December 2026: nothing is shared.

2026-12-22 · Each item of 0.4.0 is marked launch or may follow in 0.4.x, and nothing moves to another release. 0.4.0 ships when its launch items and its gate are done, so one slow item cannot hold the first public release. Leaving it as one release and splitting it in two were the alternatives. This is the one exception to the rule that a release ships when every goal is done. The marks themselves are proposals, which the developer confirmed on 22 December 2026: six may follow (the speed profile, the pendulum and cart-pole plants, video export, the MCAP export, CMA-ES and successive halving, whose place Bayesian optimisation took on 23 December 2026, and the Lab view) and fifteen are launch. On 23 December 2026 the developer made the speed profile a launch item, so five may follow and sixteen are launch.

2026-12-22 · Thunderjaw states what it exchanges with other tools: models in as MJCF and URDF; run logs in its own format, with an export to MCAP behind a feature; a training API that follows RSL-RL's; no ROS 2 before 1.0.0; and libraries that work inside a runtime, not a runtime. A live feed to Rerun or Foxglove was the option left out. That the export ships with 0.4.0 in thunderjaw-sim and the README's wording stay a proposal on 0.4.0's To settle list.

2026-12-22 · Demos and gates are checked in three ways: fixed-seed regression checks on every change, compared with stored values; statistical acceptance checks nightly or before a release, on fresh seeds against a stated rule such as at most 3 failures in 100; and thresholds that come from a requirement or from a baseline sweep plus a stated margin, never from the sweep's own extremes. This retires the two rules the Lab view proposed, the 5th percentile and the worst seed plus one. The rule's numbers, the margins and what a scenario stores beside each threshold stay a proposal, settled at 0.4.0.

2026-12-22 · Every published crate carries the workspace release number, the umbrella included. A crate is first published at the number of its release (0.4.0 for the first eight), and all are bumped together with every release, changed or not, so one number says which crates work together. This replaces the 20 December 2026 decision that only the umbrella carries the release number while the other crates keep their own versions. The Python package still keeps its own version.

2026-12-22 · At 1.0.0 every crate is 1.0.0 with nalgebra types in its public functions, though nalgebra is below 1.0. The written rule is that a breaking nalgebra release means a breaking Thunderjaw release. Staging 1.0.0 crate by crate and Thunderjaw's own maths types were the alternatives. This bends the Rust API guideline on stable public dependencies, and the README says so. Keeping parry3d, glam and the random number crates out of every public signature, and a sealed float trait of Thunderjaw's own, stay a proposal, settled before 0.4.0.

2026-12-22 · The same seed, scenario and commands give the same result in three tiers. The same binary on the same machine always repeats itself. The same source and pinned toolchain give the same result on x86-64, aarch64 and wasm32 for a named set of crates, checked in CI, so the browser demos and headless runs match the app. Across Rust versions, dependency versions or float types nothing is promised. Which crates are named, the one maths library they use, the random draws and the CI check are settled when 0.1.0 and 0.2.0 start.

2026-12-21 · Five small gaps found on 21 December 2026 are filled as proposed: the log format on 0.2.0's To settle list and lab's record format on 0.3.0's; RangeBearing (0.3.0) and FootContacts (0.6.0) types in core; GPS position and wheel odometry filter models in 0.3.0; control's no_std check in 0.4.0; a lidar detection's covariance on 0.9.0's To settle list.

2026-12-21 · Nothing beyond the quadruped's ONNX policy and Rust robot loop is proprietary: the development workflow is public, and the crates, apps, Python package and scenarios are all public. Since 24 December 2026 they are in one public repository.

2026-12-21 · The development workflow is one that the developer already used, expanded for Thunderjaw's scope: each release is a milestone that ships when all its goals are done, feature roadmaps are written ahead for large features or when a goal outgrows one branch and always belong to a milestone, each release has one changelog, and milestones can be changed or added.

2026-12-21 · The quadrotor, 3D grid search, the Planning app's 3D view and Drone slalom move from 0.4.0 to 0.5.0, so the first public release is smaller; the 0.4.0 gate adds H1 Planner race passing its scenario and the browser Planner race loading and running.

2026-12-21 · Thunderjaw uses current parry3d, which works in glam types, and mjcf-rs, which fits behind a strict check of our own (24 December 2026); one small module in sim and the MJCF loader in dynamics convert to and from nalgebra, which stays the type everywhere else.

2026-12-21 · CI runs in three tiers: fast gates on each change; MuJoCo, lab-sweep and private-loop gates nightly; policy training and headline video regeneration once per release.

2026-12-21 · The quadruped's MuJoCo model and fitted actuator parameters are public; its ONNX policy and Rust robot loop stay private, their gates run in the private CI from 0.7.0, and public demos that need them ship as videos.

2026-12-21 · Phases are not reordered: the roadmap and the Python track no longer say they can be, since releases ship in number order.

2026-12-20 · Each headline demo's pass thresholds are measured with lab sweeps when the demo is built, then written into its scenario script. They are on the To settle lists of 0.4.0, 0.7.0, 0.9.0, 0.10.0 and 0.11.0.

2026-12-20 · Proposals inside decided items (module layouts, algorithm variants, references, parameters, Python step contents) are settled when work on their release starts. Each milestone lists them under To settle.

2026-12-20 · The umbrella crate thunderjaw carries the workspace release number: first published as 0.4.0 and bumped with every release, so its version matches the tag, the apps and the docs. The other crates keep their own versions from 0.1.0. Changed on 22 December 2026: every crate now carries the release number (the entry of that date on versions).

2026-12-20 · Work on dynamics and gait (0.5.0 to 0.8.0) may start once 0.2.0 is done and run alongside 0.3.0 and 0.4.0, but releases ship in number order.

2026-12-20 · Every page gives timing as a release number (0.1.0 to 1.0.0), and the milestones are the source for timing. The overview's build order is a summary of the releases, and its crate table tags each part with its release.

2026-12-19 · Six headline demos, kept passing in CI and recorded each release: Planner race (0.4.0), Shove test (0.7.0), Crowd (0.9.0), Explorer (0.10.0), Errand as the capstone (0.10.0) and Fleet (0.11.0).

2026-12-19 · Eight small gaps accepted as proposed, each in a stated release: frame tree in core (0.1.0), collision stop for kinematic robots (0.2.0), beacon sensor (0.3.0), obstacle inflation and speed profiles in planning (0.4.0), cart-pole and pendulum gym tasks (0.7.0), scan and depth to cloud conversions (0.9.0), IMU-levelled scans for 2D SLAM (0.10.0).

2026-12-14 · All control and planning work stays in Thunderjaw, and Thunderjaw does not depend on the developer's other Rust crates. The second half was changed on 24 December 2026 and changed back on 27 December 2026.

2026-12-14 · Every feature in autonomy and robotics is Thunderjaw's own. Using other crates for fundamentals is fine, as `parry3d` and `mjcf-rs` are used now, and writing Thunderjaw's own version of any of them later is not ruled out.

2026-12-14 · Thunderjaw builds everything in robotics, autonomy and sensing from scratch, in one consistent way. Overlap with other crates and packages is not a reason to cut, defer or leave out an area.
