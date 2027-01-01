# Decisions: Workflow

Choices that constrain later work, newest first. This file covers how Thunderjaw is developed: the repository, the workflow with its records, skills, agents and limits, and CI. To change one, add a new entry that says what it replaces and why. Do not edit or argue an old one.

Entries up to 2026-12-26 were made while the design was written, before this repository held it. Each is the developer's own decision unless it says a proposal was accepted, and each keeps the wording it was recorded in, with its reason in its own sentences and any later change noted inside it. What an entry leaves as a proposal is settled when its release opens.

2027-01-01 · A branch's plan links the sections of the API sketches that it builds on, and lists what differs from them or is left out, names included. Twelve plans had built on a sketch so far. Four linked to it, each to the top of a page, and four differences in the simulator were written down nowhere. Proposal accepted.

2027-01-01 · The benchmarks of every crate use `criterion` (0.8.2), without its plots, and `just bench` runs them. It compares a run with the last one and says whether a change is more than noise. CI times nothing, because its machines differ from run to run. `divan`, without a release since April 2025, and `gungraun`, which needs Valgrind and so does not run on Windows, were the alternatives. Proposal accepted.

2026-12-31 · Every upload to crates.io from CI waits for the developer's approval on GitHub, in an environment that takes only `main`. An upload is permanent, and anyone who can write to the repository, an AI agent's session included, can start the workflow. Starting it as the only approval was the alternative. The environment is needed either way, because crates.io checks the repository, the workflow's file name and the environment, but not the branch. The workflow uploads only files with the checksums of those it tested, compiles nothing where a token can be had, refuses a release whose milestone is not *Released*, and tags the commit after the upload. It shows whether macOS has passed and does not wait for it, since GitHub is short of Macs. A rehearsal does all but the upload. Proposal accepted.

2026-12-28 · The add-algorithm skill arrives at 0.3.0 and not at 0.2.0, because 0.3.0 has the first algorithm crates and a skill is written with the work that first needs it. This changes the entry of 24 December 2026 on the ten skills. Proposal accepted, with the order of 0.2.0's branches.

2026-12-28 · CI checks macOS once a day on `main`, on demand and before a release, and no longer on each change. Each change is checked on Linux, on Intel and now also on ARM, and on Windows. GitHub is short of Macs: of 32 macOS jobs, 26 passed and six were dropped after 13 to 20 minutes in the queue. ARM is where a result was most likely to differ on a Mac, and Linux on ARM shows that. The cost is that a fault only macOS has is found up to a day late. Starting a dropped job again by itself, and leaving it as it was, were the alternatives. Proposal accepted.

2026-12-26 · The wording of the workflow's skills, agents and templates is settled as written, with five fixes. The session hooks no longer need `just`, `finish-branch` opens a pull request in a way that a cloud session accepts, `AGENTS.md` covers a session without `just` and a branch that a session was given, frames and units are checked by the conventions page, and `plan-branch` says that a plan's commits stay in `main`'s history. A file that trips up real use is corrected in the branch where that happens. Going through each file first, and leaving the item open until the first crate had been built with them, were the alternatives. Proposal accepted.

2026-12-26 · Pull requests are merged with a merge commit and are not squashed, so the commits that were reviewed are the ones that land, and each pull request stays one unit in `main`'s history. Rebase and merge was the alternative. This replaces the squash merge that the workflow started with. The first pull request, which set the repository up, was the last to be squashed.

2026-12-24 · When 0.1.0 starts, the whole design moves into the repository's `docs/` and the document it was written in is retired. Moving it a release at a time was the alternative.

2026-12-24 · Thunderjaw is developed in one repository, public from 0.1.0, with the quadruped's policy and robot loop in a small private one. This replaces the private repository with a public mirror, and the plan that 0.1.0 to 0.3.0 stay private. Going public at 0.4.0, which was the proposal, and keeping the mirror were the alternatives.

2026-12-24 · Every workflow file has a size limit that the check enforces: 500 words for a skill or an agent, but 1,200 for the reviewer, 900 for plan-branch and 700 for finish-branch, 10,000 for all standing rules (raised from 8,000 by the developer on 25 December 2026, for the release agents and the longer reviewer), 1,400 for a branch plan.

2026-12-24 · Planning lives in milestone files, feature roadmaps, branch plans and decisions split by area, with one changelog for each release that also holds its gate's measurements. Branch plans are detailed, so a branch that runs longer than expected can be stopped and resumed.

2026-12-24 · A finished branch is reviewed by one general reviewer with a correctness-only brief (chosen on 25 December 2026 in place of another project's branch reviewer). An architect joins when the branch crosses crates, a performance hawk when the branch changes a step loop, a solver, a planner or a benchmark (added on 25 December 2026), and a first-use tester runs before a publishing release. Three more agents run only at a release (added on 25 December 2026): a product owner that checks what was promised to users, an auditor that checks that scripts installed every crate and package on every promised version, and an enthusiast whose ideas are inspiration only. A clerk that checked a branch's records beside the reviewer was added on 24 December 2026 and dropped on 25 December 2026, because such a checker had made many false claims in another project.

2026-12-24 · The workflow has ten skills, each arriving with the release that first needs it, six of them at 0.1.0. plan-branch is a cut-down form of a longer skill, and finish-branch gains steps for the description and for review (both chosen on 25 December 2026).

2026-12-21 · The development workflow is one that the developer already used, expanded for Thunderjaw's scope: each release is a milestone that ships when all its goals are done, feature roadmaps are written ahead for large features or when a goal outgrows one branch and always belong to a milestone, each release has one changelog, and milestones can be changed or added.

2026-12-21 · CI runs in three tiers: fast gates on each change; MuJoCo, lab-sweep and private-loop gates nightly; policy training and headline video regeneration once per release.
