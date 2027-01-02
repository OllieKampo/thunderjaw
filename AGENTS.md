# Working in this repository

Thunderjaw is a robotics stack written from scratch in Rust: estimation,
point clouds, mapping, SLAM, planning, control and a simulator that feeds
them, on one set of types. A desktop app shows them, and a Python package
will offer them.

The design is in [`docs/`](docs/README.md), one page for each crate,
with its reasons in `planning/decisions/`. Read a crate's page
before changing the crate. A folder with rules of its own has its own
`AGENTS.md`: [`crates/`](crates/AGENTS.md) and [`apps/`](apps/AGENTS.md).

## Commands

| Command | Does |
| --- | --- |
| `just check` | Everything CI checks but the next four. Passes before a change is done |
| `just check-app` | The app, with Node and a web view |
| `just oldest` | Tests on the oldest supported Rust |
| `just wasm` | Tests in WebAssembly, with Node |
| `just package` | Packs the crates, publishes nothing |
| `just app` | Opens the app's window |
| `just test core` | One crate's tests |
| `just fmt` | Formats the Rust |
| `just rules` | Checks word limits, records, crates and links |
| `just status` | The branch, its plan and the open milestones |

Without `just`, as in cloud sessions: `uvx --from rust-just just check`.

## Where things live

- `crates/`: the published crates. `thunderjaw-core` holds every type that
  crosses a crate boundary, and `thunderjaw` passes on the others.
- `apps/`: the desktop app. The `run-app` skill opens it.
- `docs/`: the design.
- `planning/`: a milestone for each release, roadmaps, branch plans and
  decisions. [`planning/README.md`](planning/README.md) explains each
  record.
- `changelogs/`: one file for each release.
- `scenarios/`: files the simulator runs.
- `sketches/`: the frozen trial code behind the API sketches in
  `docs/sketches/`. Never change it or depend on it. What a crate takes
  from it goes through the branch's plan, tests and review.
- `tools/`: the scripts behind the `just` recipes.
- `.claude/`: the workflow's skills, agents and hooks.

Demos and the Python package get a folder and a line when built.

## Rules no tool checks

- Every robotics algorithm is written here. Other crates supply only
  fundamentals, such as linear algebra, serialisation and file formats.
- The same seed gives the same result. Nothing reads a clock, a global
  random generator or the order threads happen to finish in.
- Every behaviour change has a test, and tests are deterministic.
- A claim that something is faster or more accurate comes with its
  numbers, what it was compared with, the seed and the machine.
- Check a fact that can change, such as a dependency's latest version or
  what it supports, at its source, not from memory.
- Comments say why, not what.
- Nothing private is ever committed. The repository is public, and
  deleting a file later does not remove it from the history.
- Say plainly when you disagree with a request or see a risk in it,
  before doing the work.

## Workflow

- A release is a milestone. The `start-milestone` skill opens one: it
  settles what the design left open for that release, with the developer,
  one question at a time.
- Work on a milestone goal starts with the `plan-branch` skill. Write no
  code until the developer agrees the plan. A goal too big for one branch
  gets a roadmap first, with the `plan-roadmap` skill.
- A small fix needs no plan. Branch from an up-to-date `main`.
- Name branches `<type>/<short-name>`. A branch the session was given
  keeps its name.
- A commit is one logical change that passes `just check`. On a branch
  with a plan, each commit ticks its box and brings **Next step** and
  **In progress** up to date in the same commit, so a new session can
  resume from the repository alone.
- Commit subjects and pull request titles are Conventional Commits:
  `<type>(<crate>): <summary>`, with type `feat`, `fix`, `perf`,
  `refactor`, `docs`, `test`, `build`, `ci` or `chore`, the crate's short
  name such as `core`, a lowercase summary and no full stop.
- A change that users would notice gets an entry in the open release's
  file in `changelogs/`, in the same commit, starting with the crate's
  name. Any other change gets one line under **Internal changes**.
- Never commit to `main`. Pull requests are merged with a merge commit
  and never squashed, so each commit stays in `main`'s history.
- Finish a branch with the `finish-branch` skill. Open the pull request
  only when the developer asks.
- The `release` skill ships a release once every goal of its milestone is
  settled. Releases ship in number order.
- A decision that constrains later work is a dated entry in
  `planning/decisions/<area>.md`. Do not argue a recorded decision again:
  replace it with a new entry that says why.
- When a choice is the developer's, give the options, your pick and the
  reason, and wait for the answer before writing it down. Record whether
  they made the decision or accepted your proposal.
- Bugs and follow-ups are GitHub issues, not files. A bug found on the
  way becomes one, and the branch at hand carries on.

Follow a skill even if your tool does not load skills: each is
`.claude/skills/<name>/SKILL.md`.
