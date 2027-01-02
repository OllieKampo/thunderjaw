"""Open the app's window, or check the app.

    just app                         # build it and open its window
    just app scenarios/route.toml    # the same, and play this file in it
    just check-app                   # everything CI checks of it

Both need Node, and on Linux the packages of a web view. The crates need
neither, so `just check` leaves the app out.
"""

from __future__ import annotations

import json
import os
import re
import shutil
import subprocess
import sys
from collections.abc import Mapping
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
FRONT_END = ROOT / "apps" / "ui"


def numbers(version: str) -> tuple[int, ...]:
    """Return the three numbers of a version such as v22.18.0 or >=22.18.0."""
    found = re.search(r"(\d+)\.(\d+)\.(\d+)", version)
    return tuple(int(number) for number in found.groups()) if found else (0, 0, 0)


def output(*command: str) -> str | None:
    """Return what a command prints, or None if it is not there or fails."""
    program = shutil.which(command[0])
    if program is None:
        return None
    command = (program, *command[1:])
    result = subprocess.run(command, capture_output=True, encoding="utf-8")
    return result.stdout.strip() if result.returncode == 0 else None


# What the app needs Node for. tools/wasm.py needs it for something else.
USE = "the app's front end is built with"


def node_problem(version: str | None, wanted: str, use: str = USE) -> str | None:
    """Say what is wrong with Node, whose version is None if it is missing."""
    if version is not None and numbers(version) >= numbers(wanted):
        return None
    oldest = ".".join(str(number) for number in numbers(wanted))
    found = "is not installed" if version is None else f"is {version}"
    return (
        f"{use} Node {oldest} or newer, and Node here "
        f"{found}. Install it from https://nodejs.org or with your package manager."
    )


def web_view_problem(version: str | None) -> str | None:
    """Say how to get the web view on Linux, whose version is None without it."""
    if version is not None:
        return None
    return (
        "the app's window is drawn by WebKitGTK, and its development files are "
        "not installed. Install them, which is one of these:\n"
        "  Debian, Ubuntu: sudo apt install pkg-config libwebkit2gtk-4.1-dev\n"
        "  Fedora:         sudo dnf install pkgconf webkit2gtk4.1-devel\n"
        "  Arch:           sudo pacman -S pkgconf webkit2gtk-4.1\n"
        "  others:         https://v2.tauri.app/start/prerequisites/"
    )


def screen(environment: Mapping[str, str], platform: str) -> list[str]:
    """Return what gives a window a screen, where there is none, as in CI."""
    shown = environment.get("DISPLAY") or environment.get("WAYLAND_DISPLAY")
    if platform != "linux" or shown:
        return []
    return ["xvfb-run", "--auto-servernum", "--server-args=-screen 0 1440x900x24"]


def problems() -> list[str]:
    """Say what is missing on this computer, and how to get it."""
    wanted = json.loads((FRONT_END / "package.json").read_text(encoding="utf-8"))
    found = [node_problem(output("node", "--version"), wanted["engines"]["node"])]
    # Windows and macOS have a web view of their own.
    if sys.platform == "linux":
        web_view = output("pkg-config", "--modversion", "webkit2gtk-4.1")
        found.append(web_view_problem(web_view))
    return [problem for problem in found if problem]


def packages(front_end: Path) -> list[list[str]]:
    """Return how to install the front end's packages, if they are not there yet."""
    asked = front_end / "package-lock.json"
    # npm notes here what it installed, last of all.
    done = front_end / "node_modules" / ".package-lock.json"
    if done.is_file() and done.stat().st_mtime >= asked.stat().st_mtime:
        return []
    return [["npm", "ci", "--no-audit", "--no-fund"]]


# What `just app` starts. It is optimised, because people use it.
STARTED = ["--release", "--package", "thunderjaw-app"]


def start(files: list[str]) -> list[list[str]]:
    """Return what builds the app and opens its window, with a file if given."""
    return [
        *packages(FRONT_END),
        ["npm", "run", "build"],
        ["cargo", "run", *STARTED, "--", *files],
    ]


def check() -> list[list[str]]:
    """Return what checks the app, in the order that fails fastest."""
    window = ["--package", "thunderjaw-app"]
    return [
        *packages(FRONT_END),
        ["npm", "run", "lint"],
        ["npm", "run", "types"],
        ["npm", "test"],
        # The window is built around the built front end.
        ["npm", "run", "build"],
        ["cargo", "clippy", *window, "--all-targets", "--all-features"]
        + ["--", "-D", "warnings"],
        ["cargo", "build", *window, "--features", "driver"],
        # The window's log is held to that of the runner.
        ["cargo", "build", "--package", "thunderjaw-sim", "--bin", "thunderjaw-run"],
        ["cargo", "build", *STARTED],
        [*screen(os.environ, sys.platform), "npm", "run", "window"],
    ]


def driver_problem(tree: str | None) -> str | None:
    """Say if the app that people start can be worked through a port.

    `tree` is what `cargo tree` lists for the app as `just app` builds it.
    """
    if tree is not None and "tauri " in tree and "webdriver" not in tree:
        return None
    return (
        "the app that people start must be built, and without the test's driver, "
        "which opens a port: its feature `driver` has to stay off by itself"
    )


def run(commands: list[list[str]]) -> None:
    """Run each command where it belongs, and stop at the first that fails."""
    for command in commands:
        print("+", *command, flush=True)
        # On Windows npm is a script, which only its full name starts.
        program = shutil.which(command[0])
        if program is None:
            sys.exit(f"app: {command[0]} is not installed, and this needs it")
        folder = FRONT_END if "npm" in command else ROOT
        result = subprocess.run([program, *command[1:]], cwd=folder)
        if result.returncode != 0:
            sys.exit(result.returncode)


def stop_for(found: list[str]) -> None:
    for problem in found:
        print(f"app: {problem}", file=sys.stderr)
    if found:
        sys.exit(1)


def main() -> None:
    stop_for(problems())
    if sys.argv[1:2] == ["run"] and len(sys.argv) <= 3:
        run(start(sys.argv[2:]))
    elif sys.argv[1:] == ["check"]:
        run(check())
        tree = ["tree", "--package", "thunderjaw-app", "--prefix", "none"]
        problem = driver_problem(output("cargo", *tree))
        stop_for([problem] if problem else [])
    else:
        sys.exit("write `just app` or `just check-app`")


if __name__ == "__main__":
    main()
