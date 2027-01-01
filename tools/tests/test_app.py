"""Tests for tools/app.py."""

from __future__ import annotations

import os
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import app  # noqa: E402


class Node(unittest.TestCase):
    def test_one_that_is_new_enough_is_fine(self) -> None:
        for version in ("v22.18.0", "v22.24.1", "v26.0.0", "v100.1.0"):
            self.assertIsNone(app.node_problem(version, ">=22.18.0"))

    def test_one_that_is_missing_or_old_is_said_to_be(self) -> None:
        missing = app.node_problem(None, ">=22.18.0") or ""
        self.assertIn("Node 22.18.0 or newer", missing)
        self.assertIn("is not installed", missing)
        for version in ("v22.9.0", "v20.19.5", "v9.99.99"):
            old = app.node_problem(version, ">=22.18.0") or ""
            self.assertIn(f"is {version}", old)


class Packages(unittest.TestCase):
    def test_they_are_installed_when_the_list_is_newer(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            asked = Path(folder, "package-lock.json")
            done = Path(folder, "node_modules", ".package-lock.json")
            asked.write_text("{}")
            self.assertEqual(app.packages(Path(folder))[0][:2], ["npm", "ci"])
            done.parent.mkdir()
            done.write_text("{}")
            os.utime(asked, (1_000, 1_000))
            os.utime(done, (2_000, 2_000))
            self.assertEqual(app.packages(Path(folder)), [])
            os.utime(asked, (3_000, 3_000))
            self.assertEqual(len(app.packages(Path(folder))), 1)


if __name__ == "__main__":
    unittest.main()
