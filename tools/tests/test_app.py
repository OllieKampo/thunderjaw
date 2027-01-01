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


class WebView(unittest.TestCase):
    def test_one_that_is_missing_comes_with_how_to_get_it(self) -> None:
        self.assertIsNone(app.web_view_problem("2.52.6"))
        missing = app.web_view_problem(None) or ""
        self.assertIn("sudo apt install pkg-config libwebkit2gtk-4.1-dev", missing)


class Screen(unittest.TestCase):
    def test_only_linux_without_one_is_given_one(self) -> None:
        self.assertEqual(app.screen({}, "linux")[0], "xvfb-run")
        for shown in ({"DISPLAY": ":0"}, {"WAYLAND_DISPLAY": "wayland-0"}):
            self.assertEqual(app.screen(shown, "linux"), [])
        for platform in ("win32", "darwin"):
            self.assertEqual(app.screen({}, platform), [])


class TheDriver(unittest.TestCase):
    def test_it_is_not_in_the_app_that_people_start(self) -> None:
        self.assertIsNone(app.driver_problem("thunderjaw-app v0.2.0\ntauri v2.13.1"))
        for tree in ("tauri v2.13.1\ntauri-plugin-wdio-webdriver v2.0.0", "", None):
            self.assertIn("without the test's driver", app.driver_problem(tree) or "")


class Packages(unittest.TestCase):
    def test_they_are_installed_when_the_list_is_newer(self) -> None:
        with tempfile.TemporaryDirectory() as folder:
            asked = Path(folder, "package-lock.json")
            done = Path(folder, "node_modules", ".package-lock.json")
            asked.write_text("{}", encoding="utf-8")
            self.assertEqual(app.packages(Path(folder))[0][:2], ["npm", "ci"])
            done.parent.mkdir()
            done.write_text("{}", encoding="utf-8")
            os.utime(asked, (1_000, 1_000))
            os.utime(done, (2_000, 2_000))
            self.assertEqual(app.packages(Path(folder)), [])
            os.utime(asked, (3_000, 3_000))
            self.assertEqual(len(app.packages(Path(folder))), 1)


if __name__ == "__main__":
    unittest.main()
