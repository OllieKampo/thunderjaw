"""Tests for tools/publish.py, on stored answers: none reaches the network."""

from __future__ import annotations

import contextlib
import dataclasses
import io
import json
import sys
import tempfile
import unittest
import urllib.error
from email.message import Message
from pathlib import Path
from unittest import mock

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
            text = "# 1.2.0 Two words\n\n**Status:** Released 2026-12-31\n"
            path.write_text(text, encoding="utf-8")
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


class Upload(unittest.TestCase):
    """Runs `upload` with cargo and crates.io played by the test."""

    def setUp(self) -> None:
        self.sums = {UMBRELLA: "1" * 64, CORE: "2" * 64}
        self.there: dict[str, str] = {}  # what crates.io has of the version
        self.ran: list[list[str]] = []
        self.takes = [CORE, UMBRELLA]  # what crates.io accepts, in cargo's order
        for name, stand_in in {
            "pack": lambda release: dict(self.sums),
            "index_entry": lambda crate: (
                entry(("1.1.0", "old"))
                + (entry(("1.2.0", self.there[crate])) if crate in self.there else "")
            ),
            "subprocess": mock.Mock(run=self.cargo),
            "time": mock.Mock(),
        }.items():
            patch = mock.patch.object(publish, name, stand_in)
            patch.start()
            self.addCleanup(patch.stop)

    def cargo(self, command: list[str], **_: object) -> mock.Mock:
        self.ran.append(command)
        if "--dry-run" in command:
            return mock.Mock(returncode=0)
        for crate in (CORE, UMBRELLA):
            if crate in command:
                if crate not in self.takes:
                    return mock.Mock(returncode=101)
                self.there[crate] = self.sums[crate]
        return mock.Mock(returncode=0)

    def run_it(self, rehearse: bool = False, **tested: str) -> None:
        with contextlib.redirect_stdout(io.StringIO()):
            publish.upload(RELEASE, tested or dict(self.sums), rehearse)

    def test_it_uploads_each_crate_without_building_it(self) -> None:
        self.run_it()
        self.assertEqual(self.there, self.sums)
        self.assertEqual(len(self.ran), 1)
        self.assertIn("--no-verify", self.ran[0])

    def test_a_rehearsal_uploads_nothing(self) -> None:
        self.run_it(rehearse=True)
        self.assertEqual(self.there, {})
        (command,) = self.ran
        self.assertIn("--dry-run", command)
        self.assertLessEqual({CORE, UMBRELLA}, set(command))

    def test_a_file_that_was_not_tested_is_refused(self) -> None:
        for rehearse in (False, True):
            with self.assertRaises(SystemExit):
                self.run_it(rehearse, **{UMBRELLA: "1" * 64, CORE: "3" * 64})
        self.assertEqual(self.ran, [])

    def test_a_crate_from_another_commit_is_refused(self) -> None:
        self.there[CORE] = "3" * 64
        with self.assertRaises(SystemExit):
            self.run_it()
        self.assertEqual(self.ran, [])

    def test_half_an_upload_goes_on_where_it_stopped(self) -> None:
        self.takes = [CORE]
        with self.assertRaises(SystemExit):
            self.run_it()
        self.assertEqual(set(self.there), {CORE})
        self.takes = [CORE, UMBRELLA]
        self.run_it()
        self.assertEqual(self.there, self.sums)
        self.assertNotIn(CORE, self.ran[-1])

    def test_a_finished_upload_can_run_again(self) -> None:
        self.there = dict(self.sums)
        self.run_it()
        self.assertEqual(self.ran, [])

    def test_it_fails_when_crates_io_has_another_file(self) -> None:
        def another(command: list[str], **_: object) -> mock.Mock:
            self.there = {UMBRELLA: "1" * 64, CORE: "3" * 64}
            return mock.Mock(returncode=0)

        with (
            mock.patch.object(publish.subprocess, "run", another),
            self.assertRaises(SystemExit),
        ):
            self.run_it()


class Commands(unittest.TestCase):
    """Runs the script as CI does, up to where it would leave this computer."""

    def setUp(self) -> None:
        self.ran: list[list[str]] = []
        self.sums = {UMBRELLA: "1" * 64, CORE: "2" * 64}
        self.found = dict(MISSING)
        self.status = "Released 2026-12-31"
        for name, stand_in in {
            "this_release": lambda: RELEASE,
            "pack": lambda release: dict(self.sums),
            "states": lambda release, packed: dict(self.found),
            "milestone": lambda root, version: ("Name", self.status),
            "has_passed": lambda release, workflow: True,
            "tagged_commit": lambda tag: "",
            "subprocess": mock.Mock(run=self.cargo),
            "tell_ci": mock.Mock(),
        }.items():
            patch = mock.patch.object(publish, name, stand_in)
            patch.start()
            self.addCleanup(patch.stop)

    def cargo(self, command: list[str], **_: object) -> mock.Mock:
        self.ran.append(command)
        self.found = dict.fromkeys(MISSING, publish.SAME)
        return mock.Mock(returncode=0)

    def script(self, *arguments: str) -> None:
        with (
            mock.patch.object(sys, "argv", ["publish.py", *arguments]),
            contextlib.redirect_stdout(io.StringIO()),
        ):
            publish.main()

    def test_strict_fails_when_something_stops_an_upload(self) -> None:
        self.script("--strict")
        self.status = "Open"
        self.script()
        with self.assertRaises(SystemExit) as stopped:
            self.script("--strict")
        self.assertEqual(stopped.exception.code, 1)

    def test_the_report_uploads_nothing(self) -> None:
        self.script()
        self.script("--strict")
        self.assertEqual(self.ran, [])

    def test_only_a_run_that_is_no_rehearsal_uploads(self) -> None:
        tested = ["upload", "--tested", json.dumps(self.sums)]
        self.script(*tested, "--rehearse")
        self.assertIn("--dry-run", self.ran.pop())
        self.found = dict(MISSING)
        self.script(*tested)
        self.assertNotIn("--dry-run", self.ran.pop())


class Answers(unittest.TestCase):
    """What the script makes of the answers of cargo, git and GitHub."""

    def test_packing_builds_nothing(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            release = dataclasses.replace(RELEASE, folder=Path(folder))
            for crate in release.crates:
                (Path(folder) / f"{crate}-1.2.0.crate").write_bytes(b"abc")
            with mock.patch.object(publish, "output") as cargo:
                sums = publish.pack(release)
        self.assertIn("--no-verify", cargo.call_args.args)
        # The SHA-256 of "abc", from FIPS 180-4's examples.
        known = "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
        self.assertEqual(sums, {UMBRELLA: known, CORE: known})

    def test_a_workflow_has_passed_when_github_has_such_a_run(self) -> None:
        for count, passed in [(0, False), (2, True)]:
            answer = json.dumps({"total_count": count})
            with mock.patch.object(publish, "fetch", return_value=answer) as asked:
                self.assertEqual(publish.has_passed(RELEASE, "ci.yml"), passed)
            url = asked.call_args.args[0]
            for part in ("someone/thunderjaw", "ci.yml", COMMIT, "status=success"):
                self.assertIn(part, url)

    def test_a_tag_leads_to_its_commit(self) -> None:
        light = f"{COMMIT}\trefs/tags/v1.2.0"
        annotated = f"{'c' * 40}\trefs/tags/v1.2.0\n{COMMIT}\trefs/tags/v1.2.0^{{}}"
        for answer, commit in [("", ""), (light, COMMIT), (annotated, COMMIT)]:
            with mock.patch.object(publish, "output", return_value=answer):
                self.assertEqual(publish.tagged_commit("v1.2.0"), commit)

    def test_a_crate_that_the_index_lacks_is_no_error(self) -> None:
        def answers(code: int) -> urllib.error.HTTPError:
            return urllib.error.HTTPError("", code, "", Message(), None)

        with mock.patch.object(publish, "fetch", side_effect=answers(404)):
            self.assertIsNone(publish.index_entry(CORE))
        with (
            mock.patch.object(publish, "fetch", side_effect=answers(503)),
            self.assertRaises(urllib.error.HTTPError),
        ):
            publish.index_entry(CORE)


if __name__ == "__main__":
    unittest.main()
