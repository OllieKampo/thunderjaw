---
name: plan-roadmap
description: Write or change a feature's roadmap, one phase for each branch, and keep its milestone goal in step. Use when a milestone goal clearly needs more than one branch, when a branch outgrows its plan, or when asked to split, reorder, add or drop the phases of a roadmap.
---

# Plan a feature's roadmap

A roadmap is a table of phases, at most 800 words. Each phase is one
branch, with a check for when it is done. Every roadmap belongs to a
milestone goal.

## Write one

1. **Read.** The milestone goal the feature serves, the design page of
   each crate it touches, the decisions for their areas, and the code
   that exists. A roadmap written without the code is a guess.

2. **Agree the scope** with the developer: what the roadmap covers, and
   what a reader might expect that it leaves out, with where that is
   planned.

3. **Cut the phases.** Each one:
   - is one branch, small enough to plan in 800 words;
   - leaves `just check` passing and the workspace usable;
   - has a "done when" that a reader can repeat: a test, a figure with
     its tolerance, a scenario;
   - comes after the phases it builds on.

   Put the least certain part early, so that a surprise changes the later
   phases and not finished work. Say in a sentence why the feature splits
   where it does. Agree the phases with the developer before planning
   one.

4. **Write it.** Copy `planning/roadmaps/TEMPLATE.md` to
   `planning/roadmaps/<feature>.md`. Link it from the goal's row in the
   milestone file.

5. **Commit** on the branch of its first phase, with that branch's plan,
   or on a branch of its own, as `docs: plan the <feature> roadmap`. Run
   `just rules` first.

## Change one

- **A phase starts:** the `plan-branch` skill writes its branch into the
  row and sets it to *In progress*, and a *Planned* roadmap to
  *In progress*.
- **A phase is done:** the `finish-branch` skill sets it to *Done* and
  writes the pull request's number.
- **A phase grows:** split it into two rows, and say why in the pull
  request that does it.
- **A phase is not needed:** set it to *Dropped* with the reason in its
  "done when" cell. Never delete a row.
- **The scope changes:** that is the developer's decision. Record it in
  `planning/decisions/<area>.md`.

## Keep the milestone in step

- The goal is *In progress* from the roadmap's first phase.
- The goal is *Done*, and the roadmap *Done*, when every phase is *Done*
  or *Dropped* and the goal's own "done when" holds.
- A phase that moves to a later release becomes a goal of that release's
  milestone, with the developer's agreement, and is *Dropped* here with a
  link to it.

There are no points, estimates or dates. A roadmap says what is built and
in what order, not when.
