"""Tests for tools/status.py: what it reads out of a plan and a milestone."""

from __future__ import annotations

import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import status  # noqa: E402

MILESTONE = """# 0.1.0 Foundations

**Status:** Open

## Goals

| Id | Goal | Done when | Status |
| --- | --- | --- | --- |
| G1 | One check command | `just check` passes | Done |
| G2 | The frame tree | Its tests pass | In progress |
| Gate | An empty world | The shell draws it | To do |

## To settle

- [x] The float trait
- [ ] The frame tree's interface

## Outcome

_Not released yet._
"""

PLAN = """# Plan: `feat/frame-tree`

**Status:** Agreed 2026-12-26

## Commit points

- [x] `feat(core): add frame ids`: step 1
- [ ] `feat(core): add the frame tree`: steps 2 and 3

## Checks

- A test.

## Next step

Write the lookup between two frames.

## In progress

`frame.rs` holds the tree without its lookup.
"""


class Milestone(unittest.TestCase):
    def test_it_lists_the_goals_that_are_not_settled(self) -> None:
        self.assertEqual(
            status.open_goals(MILESTONE),
            ["G2 The frame tree (In progress)", "Gate An empty world (To do)"],
        )

    def test_it_counts_what_is_left_to_settle(self) -> None:
        lines = status.milestone_report(MILESTONE)
        self.assertEqual(lines[0], "open milestone: 0.1.0 Foundations")
        self.assertTrue(any("to settle: 1 of 2 left" in line for line in lines))

    def test_it_says_when_a_release_is_ready(self) -> None:
        settled = MILESTONE.replace("In progress", "Done").replace("To do", "Dropped")
        settled = settled.replace("- [ ]", "- [x]")
        lines = status.milestone_report(settled)
        self.assertEqual(
            lines[1:], ["  every goal is settled: ready for the release skill"]
        )


class Plan(unittest.TestCase):
    def test_it_prints_where_the_work_stands(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            plan = root / "planning" / "plans" / "feat" / "frame-tree.md"
            plan.parent.mkdir(parents=True)
            plan.write_text(PLAN, encoding="utf-8")
            lines = status.plan_report(root, plan)
        self.assertEqual(lines[0], "plan: planning/plans/feat/frame-tree.md")
        self.assertIn("  status: Agreed 2026-12-26", lines)
        self.assertIn("  commit points: 1 of 2 done", lines)
        self.assertIn("  Write the lookup between two frames.", lines)
        self.assertIn("  `frame.rs` holds the tree without its lookup.", lines)
        self.assertNotIn("  - A test.", lines)


if __name__ == "__main__":
    unittest.main()
