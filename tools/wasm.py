"""Run the crates' tests in WebAssembly, where a browser runs them.

    just wasm

A run must be the same there as anywhere else, and a `usize` has 32 bits there.
The tests run in Node, started by wasi.mjs. Those that need threads, files or a
panic that is caught, which WebAssembly lacks here, are ignored by themselves.
"""

from __future__ import annotations

import json
import subprocess
import sys
import tomllib
from pathlib import Path

from app import FRONT_END, ROOT, node_problem, output

TARGET = "wasm32-wasip1"


def apps(root: Path) -> list[str]:
    """Return the app's crates, which run in its window and in no browser."""
    manifests = sorted((root / "apps").glob("*/Cargo.toml"))
    read = [tomllib.loads(file.read_text(encoding="utf-8")) for file in manifests]
    return [manifest["package"]["name"] for manifest in read]


def command(left_out: list[str]) -> list[str]:
    """Return what builds the tests of all crates but those and runs them."""
    runner = ["node", "--no-warnings", str(ROOT / "tools" / "wasi.mjs")]
    settings = {
        f"target.{TARGET}.runner": runner,
        # Optimised, for it takes longer otherwise, with the checks of a build
        # that is not.
        "profile.release.debug-assertions": True,
        "profile.release.overflow-checks": True,
    }
    command = ["cargo"]
    for name, value in settings.items():
        # A list of strings and a yes are written alike in JSON and in TOML.
        command += ["--config", f"{name}={json.dumps(value)}"]
    crates = ["--workspace", *(f"--exclude={name}" for name in left_out)]
    # It goes on after one that fails, for a run that differs leaves its log in
    # a later one.
    command += ["test", "--no-fail-fast", "--release", "--target", TARGET]
    # A panic ends the program there, and with it goes what the tests print,
    # unless it is shown at once.
    return [*command, *crates, "--all-features", "--", "--no-capture"]


def problem(version: str | None) -> str | None:
    """Say what is wrong with Node, whose version is None if it is missing."""
    # The one version of Node in this repository.
    package = json.loads((FRONT_END / "package.json").read_text(encoding="utf-8"))
    use = "the tests in WebAssembly run in"
    return node_problem(version, package["engines"]["node"], use)


def main() -> None:
    found = problem(output("node", "--version"))
    if found:
        sys.exit(f"wasm: {found}")
    tests = command(apps(ROOT))
    print("+", *tests, flush=True)
    sys.exit(subprocess.run(tests, cwd=ROOT).returncode)


if __name__ == "__main__":
    main()
