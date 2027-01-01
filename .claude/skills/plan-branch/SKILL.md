---
name: plan-branch
description: Write a branch's plan with the developer before any code is written, detailed enough to resume from cold, then stop for their agreement. Use when starting work on a milestone goal or roadmap phase, when work needs more than one commit or may outlast a session, when a branch's plan is still a Draft, or when asked to plan a branch or a task.
---

# Plan a branch

A plan has two parts. The first, up to 800 words, is what the developer
agrees. The second, up to 600 words, says where the work stands, so that
a session that has seen none of it can carry on. The plan is a *Draft*
until the developer agrees it. Until then, write no code.

## 1. Read the task and the code

- **The request,** as the developer put it. A later session will not see
  the conversation, so the plan holds everything the request settled.
- **The milestone goal,** and the roadmap phase if the work is one.
- **The design page** of each crate the work touches, and the decisions
  for its area in `planning/decisions/`, which are not argued again.
- **The API sketch,** if one covers it: its page in `docs/sketches/` and
  its code in `sketches/`.
- **The code** the work touches, enough to name the files each step
  changes. A plan written without it is a guess.
- **The reference** each formula follows. Open it now, and note the
  section.

## 2. Start the branch

From an up-to-date `main`, with a clean working tree:

```sh
git fetch origin
git switch -c <type>/<short-name> --no-track origin/main
```

## 3. Draft the plan

Copy `planning/plans/TEMPLATE.md` to `planning/plans/<branch>.md`,
slashes included. Fill in every section and delete the comments. Link
the goal, the design and the sketch's sections for the rest; do not
repeat them.

- **Objective:** what the branch adds and why, in two or three sentences.
- **Scope:** what is in, and what a reader might expect that is out.
- **Acceptance criteria:** numbered, each something a reviewer can check:
  a behaviour, a command's result, a figure with its tolerance and what
  it is compared with.
- **Approach:** numbered steps in the order the work is done. For each:
  what changes, in which files, how, and the reference a formula
  follows. A step can be carried out without the conversation.
- **Commit points:** one box for each planned commit, with its
  Conventional Commits subject and the steps it completes. Each passes
  `just check` on its own and fits one session.
- **Checks:** the frames and units to verify, by `docs/conventions.md`,
  the reference values and their sources, the tests for the success and
  failure paths, in `f32` and `f64`, and the benchmarks.
- **Next step:** "Refine the plan with the developer."
- **In progress**, **Tried and dropped:** "Nothing."
- **Decisions:** what the request and the reading settled, dated, each
  with its reason, and what differs from the sketch or is left out.
- **Open questions:** what the developer must decide, each with the
  option you recommend, and the assumptions they should check.

If the work is a roadmap phase, write the branch into its row and set
the phase, and a *Planned* roadmap, to *In progress*. A plan that will
not fit 800 words is more than one branch: split it with the
`plan-roadmap` skill.

## 4. Commit and push it

Run `just rules`. Commit the plan, with any roadmap change, as the
branch's first commit, `docs: plan <summary>`, and push it with
`git push -u origin <branch>`.

## 5. Refine it with the developer

Summarise the plan in a few lines: the objective, the criteria and the
commit points. Do not paste the file. Then:

- ask the open questions one at a time, each with your pick and its
  reason;
- point out the assumptions you made, the steps with the most risk, and
  any criterion that may be too loose or too strict;
- take each answer into the plan as a dated decision that says who made
  it, with whatever it changes.

Commit and push each round, `docs: revise the plan for <branch>`, so a
session that ends part way loses nothing.

## 6. Stop

Set **Next step** to say the plan waits for the developer's agreement,
push, and end the turn. Do not start the work, even if agreement seems a
formality. When they agree, set **Status** to `Agreed <date>` and
**Next step** to the first commit point, and commit
`docs: agree the plan for <branch>`.

## While the work runs

- Each commit ticks its own box and rewrites **Next step**.
- Before a long step or a long run, write under **In progress** which
  files are touched, what is left, and how to check on the run.
- An approach that failed goes under **Tried and dropped**, with why, so
  no later session repeats it.
- A change to the steps or the commit points is yours to make, with a
  dated decision saying why. A change to the objective, the scope or a
  criterion needs the developer's agreement again.
- The `finish-branch` skill moves the plan's content to the pull
  request's description and deletes the file. Its commits stay in
  `main`'s history, so it holds nothing private.

## Picking up a draft

A session that finds the plan still a *Draft* carries on from its
**Next step**: back to step 5 from the open questions, or to step 6 if it
waits for agreement. Never start the work on a draft: **Status** is the
record that the developer agreed.
