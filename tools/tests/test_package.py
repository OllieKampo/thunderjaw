"""Tests for tools/package.py: which crates it packs and what it would run."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import package  # noqa: E402

METADATA = {
    "target_directory": "/repository/target",
    "packages": [
        {"name": "thunderjaw", "version": "1.2.3", "publish": None},
        {"name": "thunderjaw-core", "version": "1.2.3", "publish": None},
        {"name": "demos", "version": "1.2.3", "publish": []},
    ],
}
UMBRELLA = "/repository/target/package/thunderjaw-1.2.3"
CORE = "/repository/target/package/thunderjaw-core-1.2.3"


class Package(unittest.TestCase):
    def test_only_published_crates_are_packed(self) -> None:
        self.assertEqual(
            package.packages(METADATA),
            {"thunderjaw": UMBRELLA, "thunderjaw-core": CORE},
        )

    def test_nothing_is_uploaded(self) -> None:
        for command in package.commands(METADATA):
            self.assertTrue("--dry-run" in command or command[1] == "test", command)

    def test_each_package_runs_its_tests_with_and_without_all_features(self) -> None:
        _, *tests = package.commands(METADATA)
        manifests = [test[test.index("--manifest-path") + 1] for test in tests]
        self.assertEqual(
            manifests, [f"{UMBRELLA}/Cargo.toml"] * 2 + [f"{CORE}/Cargo.toml"] * 2
        )
        every = ["--all-features" in test for test in tests]
        self.assertEqual(every, [False, True] * 2)

    def test_a_package_finds_the_others_in_their_packages(self) -> None:
        _, umbrella, _, core, _ = package.commands(METADATA)
        self.assertIn(f'patch.crates-io.thunderjaw-core.path="{CORE}"', umbrella)
        self.assertIn(f'patch.crates-io.thunderjaw.path="{UMBRELLA}"', core)
