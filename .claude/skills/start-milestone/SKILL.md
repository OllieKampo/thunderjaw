---
name: start-milestone
description: Open a release's milestone. Check its goals against the design, settle its To settle list with the developer one item at a time, record each decision, and draft what the release promises its users. Use when work on a release is about to start, when just status shows no open milestone, or when asked to open, start or settle a release.
---

# Open a release's milestone

A release's milestone is written ahead of time, as *Planned*. Opening it
turns the proposals it still holds into decisions, before any branch
builds on them.

1. **Find it.** Run `just status`. The milestone is
   `planning/milestones/<release>.md`. Releases ship in number order, so
   open the lowest *Planned* one, unless the developer names another:
   more than one may be open.

2. **Branch** from an up-to-date `main`, as `docs/open-<release>`.

3. **Check the goals against the design.** Read the design pages of the
   crates the release touches, and the decisions for their areas. Every
   item the design gives the release has a goal, each "done when" is a
   check a reader can repeat, and the gate is the last goal. Tell the
   developer what differs. Change the file only as they agree.

4. **Settle the list, one item at a time.** For each line under
   **To settle**:
   - Check the current state first: the code, and the latest version of
     any crate involved, looked up at its source.
   - Give the developer the question, the options, your pick and the
     reason. Say plainly where you see a risk.
   - Wait for the answer. Do not write a pick into the design as if it
     were decided, and do not batch the items unless they ask.
   - Record the answer in `planning/decisions/<area>.md`, change the
     design page to match, and tick the box, in one commit:
     `docs(<crate>): settle <what>`.

5. **Draft what the release promises.** Under **Promised to users**,
   write three to five lines in a user's words. Each is something the
   `product-owner` agent can try before the release ships: in the app,
   from Python or on the command line. Agree them with the developer.

6. **Plan the large goals.** A goal that clearly needs more than one
   branch gets a roadmap, with the `plan-roadmap` skill.

7. **Open it.** Set **Status** to `Open` and update the row in
   `planning/README.md`. Copy `changelogs/TEMPLATE.md` to
   `changelogs/<release>.md` if it is not there. Run `just check`, and
   commit `docs: open <release>`.

8. **Finish** with the `finish-branch` skill. Work on the release's goals
   starts once this branch has merged.

A proposal that turns up later, inside a goal, is settled the same way
when its branch is planned: the question, the options, your pick, the
developer's answer, then the record.
