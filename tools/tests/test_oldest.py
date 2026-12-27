"""Tests for tools/oldest.py: which version it reads and what it would run."""

from __future__ import annotations

import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import oldest  # noqa: E402


class Oldest(unittest.TestCase):
    def test_the_version_is_the_workspace_s(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root / "Cargo.toml").write_text(
                '[workspace.package]\nrust-version = "1.42"\n', encoding="utf-8"
            )
            self.assertEqual(oldest.oldest(root), "1.42")

    def test_the_tests_run_on_that_version(self) -> None:
        install, test = oldest.commands("1.42")
        self.assertIn("1.42", install)
        self.assertEqual(test[:3], ["cargo", "+1.42", "test"])
