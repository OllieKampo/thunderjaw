"""Check the app.

    just check-app    # everything CI checks of it

It needs Node, which the crates do not, so `just check` leaves it out.
"""

from __future__ import annotations

import json
import re
import shutil
import subprocess
import sys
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
    result = subprocess.run([program, *command[1:]], capture_output=True, text=True)
    return result.stdout.strip() if result.returncode == 0 else None


def node_problem(version: str | None, wanted: str) -> str | None:
    """Say what is wrong with Node, whose version is None if it is missing."""
    if version is not None and numbers(version) >= numbers(wanted):
        return None
    oldest = ".".join(str(number) for number in numbers(wanted))
    found = "is not installed" if version is None else f"is {version}"
    return (
        f"the app's front end is built with Node {oldest} or newer, and Node here "
        f"{found}. Install it from https://nodejs.org or with your package manager."
    )


def problems() -> list[str]:
    """Say what is missing on this computer, and how to get it."""
    wanted = json.loads((FRONT_END / "package.json").read_text(encoding="utf-8"))
    found = [node_problem(output("node", "--version"), wanted["engines"]["node"])]
    return [problem for problem in found if problem]


def packages(front_end: Path) -> list[list[str]]:
    """Return how to install the front end's packages, if they are not there yet."""
    asked = front_end / "package-lock.json"
    # npm notes here what it installed, last of all.
    done = front_end / "node_modules" / ".package-lock.json"
    if done.is_file() and done.stat().st_mtime >= asked.stat().st_mtime:
        return []
    return [["npm", "ci", "--no-audit", "--no-fund"]]


def check() -> list[list[str]]:
    """Return what to run, in the order that fails fastest."""
    return [
        *packages(FRONT_END),
        ["npm", "run", "lint"],
        ["npm", "run", "types"],
        ["npm", "test"],
        ["npm", "run", "build"],
    ]


def run(commands: list[list[str]]) -> None:
    """Run each command where it belongs, and stop at the first that fails."""
    for command in commands:
        print("+", *command, flush=True)
        # On Windows npm is a script, which only its full name starts.
        program = shutil.which(command[0]) or command[0]
        folder = FRONT_END if command[0] == "npm" else ROOT
        result = subprocess.run([program, *command[1:]], cwd=folder)
        if result.returncode != 0:
            sys.exit(result.returncode)


def main() -> None:
    missing = problems()
    for problem in missing:
        print(f"app: {problem}", file=sys.stderr)
    if missing:
        sys.exit(1)
    run(check())


if __name__ == "__main__":
    main()
