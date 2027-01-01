"""Tests for tools/rules.py, each on a small repository made for it."""

from __future__ import annotations

import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import rules  # noqa: E402

MILESTONE = """# 0.1.0 Foundations

**Status:** Open

What the release is for.

## Promised to users

- Something a user can do.

## Goals

| Id | Goal | Done when | Status |
| --- | --- | --- | --- |
| G1 | A goal | A check | To do |
| Gate | The gate | It passes | Done |

## To settle

- [ ] A proposal

## Not in this release

- Something else

## Outcome

_Not released yet._
"""

PLAN = """# Plan: `feat/frame-tree`

**Status:** Draft

**Part of:** 0.1.0, G1

## Objective

Add it.

## Scope

- **In:** this

## Acceptance criteria

1. It works.

## Approach

1. Write it.

## Commit points

- [ ] `feat(core): add it`: step 1

## Checks

- A test.

## Next step

Refine the plan.

## In progress

Nothing.

## Decisions

- 2026-12-26: this, because that.

## Tried and dropped

Nothing.

## Open questions

None.
"""

CRATE = """[package]
name = "thunderjaw-core"
version.workspace = true
rust-version.workspace = true
publish = false

[lints]
workspace = true
"""


class Repository(unittest.TestCase):
    """Gives each test an empty folder to build a repository in."""

    def setUp(self) -> None:
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)

    def write(self, path: str, text: str) -> Path:
        file = self.root / path
        file.parent.mkdir(parents=True, exist_ok=True)
        file.write_text(text, encoding="utf-8")
        return file

    def assert_problem(self, problems: list[str], *parts: str) -> None:
        self.assertTrue(
            any(all(part in problem for part in parts) for problem in problems),
            f"no problem holds {parts}: {problems}",
        )


class StandingRules(Repository):
    def test_files_within_their_limits_pass(self) -> None:
        self.write("AGENTS.md", "word " * 800)
        self.write(".claude/skills/plan-branch/SKILL.md", "word " * 900)
        self.write(".claude/agents/reviewer.md", "word " * 1200)
        self.assertEqual(rules.check_standing_rules(self.root), [])

    def test_each_kind_of_file_has_its_own_limit(self) -> None:
        self.write("AGENTS.md", "word " * 801)
        self.write("crates/AGENTS.md", "word " * 401)
        self.write(".claude/skills/release/SKILL.md", "word " * 501)
        self.write(".claude/skills/finish-branch/SKILL.md", "word " * 701)
        self.write(".claude/agents/enthusiast.md", "word " * 301)
        self.write(".claude/agents/architect.md", "word " * 501)
        problems = rules.check_standing_rules(self.root)
        for file, limit in [
            ("AGENTS.md has 801", "800"),
            ("crates/AGENTS.md", "400"),
            ("release/SKILL.md", "500"),
            ("finish-branch/SKILL.md", "700"),
            ("enthusiast.md", "300"),
            ("architect.md", "500"),
        ]:
            self.assert_problem(problems, file, f"the limit is {limit}")

    def test_the_total_has_a_limit_of_its_own(self) -> None:
        for number in range(21):
            self.write(f".claude/skills/skill-{number}/SKILL.md", "word " * 500)
        problems = rules.check_standing_rules(self.root)
        self.assertEqual(len(problems), 1)
        self.assert_problem(problems, "total 10500 words")

    def test_a_table_s_pipes_and_rules_are_not_words(self) -> None:
        row = "| G1 | goal | check | To do |\n"
        self.assertEqual(rules.words("| --- | --- |\n" + row), 5)
        self.assertEqual(rules.words("- [ ] one · two"), 2)

    def test_a_file_a_skill_loads_on_demand_counts(self) -> None:
        self.write(".claude/skills/add-algorithm/references.md", "word " * 501)
        problems = rules.check_standing_rules(self.root)
        self.assert_problem(problems, "references.md", "the limit is 500")


class Milestones(Repository):
    def setUp(self) -> None:
        super().setUp()
        self.write(
            "planning/README.md", "| [0.1.0](milestones/0.1.md) | Foundations | Open |\n"
        )

    def test_a_milestone_from_the_template_passes(self) -> None:
        self.write("planning/milestones/0.1.md", MILESTONE)
        self.assertEqual(rules.check_milestones(self.root), [])

    def test_the_template_itself_is_not_a_record(self) -> None:
        self.write("planning/milestones/TEMPLATE.md", "# {version}\n")
        self.assertEqual(rules.check_milestones(self.root), [])

    def test_an_unknown_status_is_refused(self) -> None:
        self.write(
            "planning/milestones/0.1.md",
            MILESTONE.replace("**Status:** Open", "**Status:** Started"),
        )
        self.assert_problem(rules.check_milestones(self.root), "'Started'")

    def test_a_release_date_is_a_status(self) -> None:
        self.write(
            "planning/README.md",
            "| [0.1.0](milestones/0.1.md) | Foundations | Released 2027-01-31 |\n",
        )
        self.write(
            "planning/milestones/0.1.md",
            MILESTONE.replace("**Status:** Open", "**Status:** Released 2027-01-31"),
        )
        self.assertEqual(rules.check_milestones(self.root), [])

    def test_an_unknown_goal_status_is_refused(self) -> None:
        self.write(
            "planning/milestones/0.1.md", MILESTONE.replace("| To do |", "| Soon |")
        )
        self.assert_problem(rules.check_milestones(self.root), "goal G1", "'Soon'")

    def test_a_missing_section_is_named(self) -> None:
        self.write(
            "planning/milestones/0.1.md",
            MILESTONE.replace("## To settle\n\n- [ ] A proposal\n\n", ""),
        )
        self.assert_problem(rules.check_milestones(self.root), "lacks ## To settle")

    def test_the_roadmap_page_must_agree(self) -> None:
        self.write(
            "planning/README.md", "| [0.1.0](milestones/0.1.md) | Planned |\n"
        )
        self.write("planning/milestones/0.1.md", MILESTONE)
        self.assert_problem(
            rules.check_milestones(self.root), "planning/README.md", "'Open'"
        )

    def test_a_milestone_over_its_limit_is_refused(self) -> None:
        self.write("planning/milestones/0.1.md", MILESTONE + "word " * 1000)
        self.assert_problem(rules.check_milestones(self.root), "the limit is 1000")


class Plans(Repository):
    def test_a_plan_from_the_template_passes(self) -> None:
        self.write("planning/plans/feat/frame-tree.md", PLAN)
        self.assertEqual(rules.check_plans(self.root), [])

    def test_each_part_has_its_own_limit(self) -> None:
        agreed = PLAN.replace("Add it.", "word " * 800)
        self.write("planning/plans/feat/long-start.md", agreed)
        stands = PLAN.replace("Refine the plan.", "word " * 600)
        self.write("planning/plans/feat/long-end.md", stands)
        problems = rules.check_plans(self.root)
        self.assertEqual(len(problems), 2)
        self.assert_problem(problems, "long-start.md (what is agreed)", "800")
        self.assert_problem(problems, "long-end.md (where it stands)", "600")

    def test_an_agreed_plan_carries_its_date(self) -> None:
        self.write(
            "planning/plans/feat/frame-tree.md",
            PLAN.replace("**Status:** Draft", "**Status:** Agreed"),
        )
        self.assert_problem(rules.check_plans(self.root), "'Agreed'")

    def test_a_plan_left_behind_is_refused_in_ci(self) -> None:
        self.write("planning/plans/TEMPLATE.md", PLAN)
        self.assertEqual(rules.check_no_plans(self.root), [])
        self.write("planning/plans/feat/frame-tree.md", PLAN)
        self.assert_problem(
            rules.check_no_plans(self.root), "planning/plans/feat/frame-tree.md"
        )


class OtherRecords(Repository):
    def test_a_roadmap_and_its_phases_have_known_statuses(self) -> None:
        roadmap = (
            "# Roadmap: shell\n\n**Status:** Active\n\n## Phases\n\n"
            "| Phase | Done when | Branch | PR | Status |\n"
            "| --- | --- | --- | --- | --- |\n"
            "| 1. Window | It opens | `feat/window` | | Merged |\n"
        )
        self.write("planning/roadmaps/shell.md", roadmap)
        problems = rules.check_roadmaps(self.root)
        self.assert_problem(problems, "'Active'")
        self.assert_problem(problems, "'1. Window'", "'Merged'")

    def test_a_changelog_counts_its_two_parts_apart(self) -> None:
        changelog = (
            "# 0.1.0 Foundations\n\n**Released:** Not yet\n\n## New\n\n"
            + "word " * 980
            + "\n\n## Internal changes\n\n"
            + "word " * 501
        )
        self.write("changelogs/0.1.md", changelog)
        problems = rules.check_changelogs(self.root)
        self.assertEqual(len(problems), 1)
        self.assert_problem(problems, "(internal part)", "the limit is 500")

    def test_a_changelog_is_released_on_a_date(self) -> None:
        self.write("changelogs/0.1.md", "# 0.1.0\n\n**Released:** soon\n")
        self.assert_problem(rules.check_changelogs(self.root), "'soon'")

    def test_a_decisions_file_has_a_limit(self) -> None:
        self.write("planning/decisions/core.md", "word " * 3001)
        self.assert_problem(rules.check_decisions(self.root), "the limit is 3000")


class Crates(Repository):
    def crate(self, manifest: str, name: str = "thunderjaw-core") -> None:
        self.write(f"crates/{name}/Cargo.toml", manifest)
        self.write(f"crates/{name}/README.md", "# A crate\n")

    def test_a_crate_on_the_workspace_version_passes(self) -> None:
        self.crate(CRATE)
        self.assertEqual(rules.check_crates(self.root), [])

    def test_a_version_of_its_own_is_refused(self) -> None:
        self.crate(CRATE.replace("\nversion.workspace = true", '\nversion = "0.2.0"'))
        self.assert_problem(rules.check_crates(self.root), "(version.workspace = true)")

    def test_an_oldest_rust_version_of_its_own_is_refused(self) -> None:
        self.crate(CRATE.replace("rust-version.workspace = true\n", ""))
        self.assert_problem(rules.check_crates(self.root), "rust-version.workspace")

    def test_a_crate_needs_a_row_in_the_dependency_table(self) -> None:
        self.crate(CRATE.replace("thunderjaw-core", "thunderjaw-new"), "thunderjaw-new")
        self.assert_problem(
            rules.check_crates(self.root), "thunderjaw-new", "ALLOWED_CRATES"
        )

    def test_a_dependency_outside_its_row_is_refused(self) -> None:
        self.crate(CRATE + '\n[dependencies]\nthunderjaw-sim = { path = "../sim" }\n')
        self.assert_problem(
            rules.check_crates(self.root), "depends on thunderjaw-sim"
        )

    def test_the_simulator_is_allowed_in_tests_and_examples(self) -> None:
        self.crate(
            CRATE + '\n[dev-dependencies]\nthunderjaw-sim = { path = "../sim" }\n'
        )
        self.assertEqual(rules.check_crates(self.root), [])

    def test_a_part_of_the_app_goes_by_the_name_of_its_crate(self) -> None:
        shell = CRATE.replace("thunderjaw-core", "thunderjaw-shell")
        core = "\n[dependencies]\nthunderjaw-core.workspace = true\n"
        self.write("apps/shell/Cargo.toml", shell + core)
        self.assertEqual(rules.check_crates(self.root), [])
        self.write("apps/shell/Cargo.toml", shell + core.replace("core", "planning"))
        self.assert_problem(
            rules.check_crates(self.root),
            "apps/shell/Cargo.toml depends on thunderjaw-planning, which thunderjaw-shell",
        )
        self.write(
            "apps/shell/Cargo.toml", shell.replace("version.workspace", "v.workspace")
        )
        self.assert_problem(rules.check_crates(self.root), "apps/shell/Cargo.toml must")

    def test_only_the_app_may_ask_for_a_newer_rust(self) -> None:
        newer = CRATE.replace("rust-version.workspace = true", 'rust-version = "1.99"')
        self.write("apps/desktop/Cargo.toml", newer.replace("-core", "-app"))
        self.assertEqual(rules.check_crates(self.root), [])
        self.write("apps/desktop/Cargo.toml", newer.replace("-core", "-shell"))
        self.assert_problem(rules.check_crates(self.root), "rust-version.workspace")

    def test_a_version_of_our_own_crate_comes_from_the_workspace(self) -> None:
        unix = "target.'cfg(unix)'.dependencies"
        for table in ("dependencies", "dev-dependencies", unix):
            for core in ('"0.1.0"', '{ path = "../core", version = "0.1.0" }'):
                self.crate(CRATE + f"\n[{table}]\nthunderjaw-core = {core}\n")
                self.assert_problem(
                    rules.check_crates(self.root), "thunderjaw-core.workspace = true"
                )

    def test_a_published_crate_carries_both_licences(self) -> None:
        self.write("LICENSE-MIT", "MIT")
        self.write("LICENSE-APACHE", "Apache")
        self.crate(CRATE.replace("publish = false\n", ""))
        problems = rules.check_crates(self.root)
        self.assert_problem(problems, "exact copy of the root LICENSE-MIT")
        self.assert_problem(problems, "has no keywords")

    def shared(self, core: str) -> list[str]:
        self.write(
            "Cargo.toml",
            '[workspace.package]\nversion = "0.2.0"\n\n[workspace.dependencies]\n'
            f'nalgebra = "0.35"\nthunderjaw-core = {core}\n',
        )
        return rules.check_shared_version(self.root)

    def test_a_crate_shared_at_the_workspace_version_passes(self) -> None:
        self.assertEqual(self.shared('{ path = "core", version = "0.2.0" }'), [])
        self.assertEqual(self.shared('"0.2.0"'), [])

    def test_a_crate_shared_at_another_version_is_refused(self) -> None:
        for core in ('{ path = "core", version = "0.1.0" }', '"0.1.0"'):
            self.assert_problem(self.shared(core), "thunderjaw-core 0.1.0", "0.2.0")

    def test_a_crate_shared_without_a_version_is_refused(self) -> None:
        self.assert_problem(self.shared('{ path = "core" }'), "of any version")

    def passed_on(self, features: str) -> list[str]:
        self.crate('[features]\ndefault = ["std"]\nstd = []\nserde = []\n')
        self.crate(
            '[dependencies]\nnalgebra = "0.35"\nthunderjaw-core = "0.1.0"\n\n'
            f'[features]\ndefault = ["std"]\n{features}',
            "thunderjaw",
        )
        return rules.check_passed_on(self.root)

    def test_an_umbrella_that_passes_every_feature_on_passes(self) -> None:
        std = 'std = ["thunderjaw-core/std"]\n'
        serde = 'serde = ["thunderjaw-core?/serde"]\n'
        self.assertEqual(self.passed_on(std + serde), [])

    def test_a_feature_that_the_umbrella_keeps_is_refused(self) -> None:
        std = 'std = ["thunderjaw-core/std"]\n'
        self.assert_problem(self.passed_on(std + "serde = []\n"), "feature serde")
        self.assert_problem(self.passed_on(std), "feature serde")


class SameEverywhere(unittest.TestCase):
    def problems(self, *features: str, crate: str = "nalgebra") -> list[str]:
        """Check a build with one of ours beside a crate that has these."""
        return rules.check_same_everywhere(
            {
                "packages": [
                    {"id": "core", "name": "thunderjaw-core", "version": "0.1.0"},
                    {"id": "maths", "name": crate, "version": "0.35.0"},
                ],
                "resolve": {
                    "nodes": [
                        {"id": "core", "features": ["std"]},
                        {"id": "maths", "features": list(features)},
                    ]
                },
            }
        )

    def test_one_maths_library_and_no_kernels_pass(self) -> None:
        self.assertEqual(self.problems("alloc", "libm-force"), [])

    def test_the_kernels_are_refused(self) -> None:
        problems = self.problems("libm-force", "std")
        self.assertEqual(len(problems), 1)
        self.assertIn("feature std of nalgebra 0.35.0", problems[0])

    def test_the_platform_s_maths_is_refused(self) -> None:
        problems = self.problems("alloc")
        self.assertEqual(len(problems), 1)
        self.assertIn("without libm-force", problems[0])

    def test_parry_needs_its_own_switch(self) -> None:
        for crate in ("parry3d-f64", "parry3d"):
            self.assertEqual(self.problems("enhanced-determinism", crate=crate), [])
            problems = self.problems("alloc", "f64", crate=crate)
            self.assertEqual(len(problems), 1)
            self.assertIn(f"{crate} 0.35.0 is built without", problems[0])


class PinnedActions(Repository):
    PINNED = "actions/checkout@0123456789abcdef0123456789abcdef01234567"

    def workflow(self, permission: str, *steps: str) -> list[str]:
        """Check a workflow with a permission, a pinned action and more steps."""
        lines = ["permissions:", f"  {permission}", "jobs:", "  one:", "    steps:"]
        lines += [f"      - uses: {self.PINNED} # v6"]
        lines += [f"      {step}" for step in steps]
        self.write(".github/workflows/ci.yml", "\n".join(lines) + "\n")
        return rules.check_pinned_actions(self.root)

    def test_a_workflow_that_can_ask_for_a_token_names_commits(self) -> None:
        self.assertEqual(self.workflow("id-token: write"), [])
        for action in (
            "some/action@v1",
            "some/action@main",
            "some/action@0123456",
            "./.github/actions/own",
            "./.github/workflows/own.yml",
        ):
            problems = self.workflow("id-token: write", f"- uses: {action}")
            self.assertEqual(len(problems), 1)
            self.assert_problem(problems, "ci.yml", action)

    def test_no_way_to_write_it_gets_past(self) -> None:
        for permission in ("id-token: write", '"id-token": write', "id-token: 'write'"):
            for step in (
                "- uses: some/action@v1",
                "- 'uses': \"some/action@v1\"",
                "- { name: One, uses: some/action@v1 }",
                "- name: One\n        uses: some/action@v1",
            ):
                with self.subTest(permission=permission, step=step):
                    problems = self.workflow(permission, step)
                    self.assertEqual(len(problems), 1)
                    self.assert_problem(problems, "some/action@v1")

    def test_a_workflow_that_may_write_everything_can_ask(self) -> None:
        self.write(
            ".github/workflows/all.yaml",
            "permissions: write-all\njobs:\n  one:\n    steps:\n"
            "      - uses: some/action@v1\n",
        )
        problems = rules.check_pinned_actions(self.root)
        self.assert_problem(problems, "all.yaml", "some/action@v1")

    def test_another_workflow_may_name_a_version(self) -> None:
        self.assertEqual(self.workflow("contents: read", "- uses: some/action@v1"), [])
        commented = "contents: read # and not id-token"
        self.assertEqual(self.workflow(commented, "- uses: ./own"), [])


class Links(Repository):
    def test_a_link_to_a_file_that_exists_passes(self) -> None:
        self.write("docs/core.md", "# Core\n")
        self.write("README.md", "See [core](docs/core.md#types) and [docs](docs/).\n")
        self.assertEqual(rules.check_links(self.root), [])

    def test_a_link_to_a_missing_file_is_refused(self) -> None:
        self.write("README.md", "\n\nSee [core](docs/core.md).\n")
        self.assert_problem(rules.check_links(self.root), "README.md:3", "docs/core.md")

    def test_a_code_block_that_never_ends_is_refused(self) -> None:
        self.write("README.md", "```\nfine\n```\n\n```python\nimport this\n\n## Lost\n")
        self.assert_problem(rules.check_links(self.root), "README.md:5", "code block")

    def test_other_sites_anchors_and_code_are_left_alone(self) -> None:
        self.write(
            "README.md",
            "[site](https://example.com) [here](#licence) [you](<path>)\n"
            "```\n[example](missing.md)\n```\n",
        )
        self.assertEqual(rules.check_links(self.root), [])


class PrivateNames(Repository):
    def test_no_listing_means_no_check(self) -> None:
        self.write("README.md", "Anything at all.\n")
        self.assertEqual(rules.check_private_names(self.root), [])

    def test_a_listed_name_is_refused_without_being_printed(self) -> None:
        self.write(".private-names", "# kept out of git\nSecretRobot\n")
        self.write("docs/core.md", "First line.\nIt drives the secretrobot loop.\n")
        problems = rules.check_private_names(self.root)
        self.assert_problem(problems, "docs/core.md:2", "private name 1")
        self.assertNotIn("secretrobot", " ".join(problems).lower())


class PullRequests(unittest.TestCase):
    def test_a_conventional_title_passes(self) -> None:
        for title in [
            "feat(filters): add the unscented filter",
            "chore: release 0.1.0",
            "fix(core): keep `FrameTree` roots",
        ]:
            self.assertEqual(rules.check_title(title), [], title)

    def test_other_titles_are_refused(self) -> None:
        for title in [
            "Add the unscented filter",
            "feat(filters): Add the unscented filter",
            "feat(filters): add the unscented filter.",
            "feature(filters): add the unscented filter",
            "feat(filters): " + "a" * 60,
        ]:
            self.assertNotEqual(rules.check_title(title), [], title)

    def test_a_change_for_users_needs_a_changelog_entry(self) -> None:
        changed = {"crates/thunderjaw-core/src/lib.rs"}
        title = "feat(core): add the frame tree"
        self.assertNotEqual(rules.check_changelog_entry(title, changed), [])
        changed.add("changelogs/0.1.md")
        self.assertEqual(rules.check_changelog_entry(title, changed), [])

    def test_other_changes_need_none(self) -> None:
        source = {"crates/thunderjaw-core/src/lib.rs"}
        self.assertEqual(
            rules.check_changelog_entry("refactor(core): split a module", source), []
        )
        tests = {"crates/thunderjaw-core/tests/frames.rs", "tools/rules.py"}
        self.assertEqual(
            rules.check_changelog_entry("fix(core): steady a test", tests), []
        )


if __name__ == "__main__":
    unittest.main()
