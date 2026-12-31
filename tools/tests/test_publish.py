"""Tests for tools/publish.py, on stored answers: none reaches the network."""

from __future__ import annotations

import dataclasses
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import publish  # noqa: E402

COMMIT = "a" * 40
METADATA = {
    "target_directory": "/repository/target",
    "packages": [
        {
            "name": crate,
            "version": "1.2.0",
            "publish": published,
            "repository": "https://github.com/someone/thunderjaw",
        }
        for crate, published in [
            ("thunderjaw", None),
            ("thunderjaw-core", None),
            ("demos", []),
        ]
    ],
}
RELEASE = publish.release_of(METADATA, "refs/heads/main", COMMIT)
CORE, UMBRELLA = "thunderjaw-core", "thunderjaw"
MISSING = {UMBRELLA: publish.MISSING, CORE: publish.MISSING}


def entry(*versions: tuple[str, str]) -> str:
    """Write a crate's file in the index, as crates.io lays it out."""
    return "".join(
        json.dumps({"name": CORE, "vers": version, "cksum": packed}) + "\n"
        for version, packed in versions
    )


def stops(found: dict[str, str] = MISSING, **changed: object) -> list[str]:
    """Return what stops a release that is ready, but for what is changed."""
    release = changed.pop("release", RELEASE)
    ready = {"ci_passed": True, "status": "Released 2026-12-31", "tagged": ""}
    return publish.stops(release, found, **(ready | changed))


class WhatGoesUp(unittest.TestCase):
    def test_only_published_crates_are_in_a_release(self) -> None:
        self.assertEqual(RELEASE.crates, [UMBRELLA, CORE])
        self.assertEqual(RELEASE.version, "1.2.0")
        self.assertEqual(RELEASE.tag, "v1.2.0")
        self.assertEqual(RELEASE.repository, "someone/thunderjaw")

    def test_crates_with_two_versions_are_no_release(self) -> None:
        packages = [dict(crate) for crate in METADATA["packages"]]
        packages[0]["version"] = "1.1.0"
        with self.assertRaises(SystemExit):
            publish.release_of(METADATA | {"packages": packages}, "", COMMIT)

    def test_a_crate_is_compared_with_the_index(self) -> None:
        for held, expected in [
            (None, publish.NEW),
            (entry(("1.1.0", "sum")), publish.MISSING),
            (entry(("1.1.0", "other"), ("1.2.0", "sum")), publish.SAME),
            (entry(("1.1.0", "sum"), ("1.2.0", "other")), publish.DIFFERENT),
        ]:
            with self.subTest(expected):
                self.assertEqual(publish.state(held, "1.2.0", "sum"), expected)


class WhatStopsIt(unittest.TestCase):
    def one(self, reasons: list[str], says: str) -> None:
        self.assertEqual(len(reasons), 1, reasons)
        self.assertIn(says, reasons[0])

    def test_nothing_stops_a_release_that_is_ready(self) -> None:
        self.assertEqual(stops(), [])

    def test_another_branch(self) -> None:
        for branch in ("refs/heads/feat/main", "refs/tags/main", "HEAD"):
            release = dataclasses.replace(RELEASE, branch=branch)
            self.one(stops(release=release), "only main is published")

    def test_a_commit_that_ci_has_not_passed(self) -> None:
        self.one(stops(ci_passed=False), "CI has not passed")

    def test_a_milestone_that_is_not_released(self) -> None:
        for status in ("Open", "Planned", ""):
            self.one(stops(status=status), "not Released")

    def test_a_crate_that_is_new_to_crates_io(self) -> None:
        self.one(stops(MISSING | {CORE: publish.NEW}), "publish it by hand")

    def test_a_crate_from_another_commit(self) -> None:
        found = MISSING | {CORE: publish.DIFFERENT}
        self.one(stops(found), "thunderjaw-core 1.2.0 from another commit")

    def test_a_release_that_is_there_already(self) -> None:
        everywhere = dict.fromkeys(MISSING, publish.SAME)
        self.one(stops(everywhere), "has 1.2.0 already")

    def test_a_release_that_is_half_there_goes_on(self) -> None:
        self.assertEqual(stops(MISSING | {CORE: publish.SAME}), [])

    def test_a_tag_on_another_commit(self) -> None:
        self.one(stops(tagged="b" * 40), "v1.2.0 is on another commit, bbbbbbb")
        self.assertEqual(stops(tagged=COMMIT), [])


class Milestone(unittest.TestCase):
    def test_a_patch_belongs_to_its_minor_release(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "planning/milestones/1.2.md"
            path.parent.mkdir(parents=True)
            path.write_text("# 1.2.0 Two words\n\n**Status:** Released 2026-12-31\n")
            for version in ("1.2.0", "1.2.7"):
                self.assertEqual(
                    publish.milestone(Path(folder), version),
                    ("Two words", "Released 2026-12-31"),
                )

    def test_a_version_without_one_is_not_released(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            _, status = publish.milestone(Path(folder), "1.3.0")
            self.assertEqual(len(stops(status=status)), 1)


class Report(unittest.TestCase):
    def write(self, reasons: list[str], macos_passed: bool = True) -> str:
        sums = {UMBRELLA: "1" * 64, CORE: "2" * 64}
        return publish.report(RELEASE, "Name", sums, MISSING, reasons, macos_passed)

    def test_it_gives_the_commit_and_each_file(self) -> None:
        text = self.write([])
        for part in ("# 1.2.0 Name", COMMIT, "1" * 64, "2" * 64):
            self.assertIn(part, text)
        self.assertIn("Nothing stops an upload", text)

    def test_it_gives_each_reason(self) -> None:
        text = self.write(["one reason", "another"])
        self.assertIn("- one reason\n- another", text)
        self.assertNotIn("Nothing stops", text)

    def test_it_says_when_macos_has_not_passed(self) -> None:
        self.assertIn("macOS has not passed", self.write([], macos_passed=False))
        self.assertIn("macOS has passed", self.write([]))


if __name__ == "__main__":
    unittest.main()
