# Planning

What is being built, in order. This page is the public roadmap.

> **Being moved in.** The table of releases and a milestone file for each
> one arrive with the design, in a pull request of their own. Release
> 0.1.0, Foundations, is the one being built.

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
  split. Raising one is a decision, recorded in `decisions/project.md`.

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

A decision is one entry in the file for its area: project, core, sim,
estimation, planning-control, dynamics, perception, link, lab, app or
python. Each has its date, the choice, the reason, and whether the
developer made it or accepted a proposal. Entries are newest first. To
change one, add a new entry that says what it replaces and why. Do not
edit or argue an old one.

Bugs and follow-ups are
[GitHub issues](https://github.com/OllieKampo/thunderjaw/issues), not
files here. How to work on a milestone is in [`AGENTS.md`](../AGENTS.md).
