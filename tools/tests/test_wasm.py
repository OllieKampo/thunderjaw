"""Tests for tools/wasm.py: what it says about Node and what it would run."""

from __future__ import annotations

import sys
import tomllib
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import wasm  # noqa: E402


class Node(unittest.TestCase):
    def test_one_that_is_missing_or_old_is_said_to_be(self) -> None:
        missing = wasm.problem(None) or ""
        self.assertIn("the tests in WebAssembly run in Node ", missing)
        self.assertIn("is not installed", missing)
        self.assertIn("https://nodejs.org", missing)
        self.assertIn("is v18.20.8", wasm.problem("v18.20.8") or "")

    def test_one_that_is_new_enough_is_fine(self) -> None:
        self.assertIsNone(wasm.problem("v100.1.0"))


class Command(unittest.TestCase):
    def test_cargo_is_given_settings_that_it_can_read(self) -> None:
        words = wasm.command([])
        given = [words[at + 1] for at, word in enumerate(words) if word == "--config"]
        read = tomllib.loads("\n".join(given))
        release = {"debug-assertions": True, "overflow-checks": True}
        self.assertEqual(read["profile"]["release"], release)
        # Each word by itself, so a folder with a space in its name is fine.
        runner = read["target"][wasm.TARGET]["runner"]
        self.assertEqual(runner[0], "node")
        self.assertTrue(Path(runner[-1]).is_file())

    def test_only_the_app_is_left_out(self) -> None:
        apps = wasm.apps(wasm.ROOT)
        self.assertIn("thunderjaw-app", apps)
        words = wasm.command(apps)
        self.assertIn("--workspace", words)
        found = {word for word in words if word.startswith("--exclude")}
        self.assertEqual(found, {f"--exclude={name}" for name in apps})
