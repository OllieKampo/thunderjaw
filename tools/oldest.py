"""Test the workspace on the oldest Rust version its crates support.

    just oldest

The version is `rust-version` in the root Cargo.toml, so it is written down
once. rustup installs that toolchain the first time.
"""

from __future__ import annotations

import subprocess
import sys
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def oldest(root: Path) -> str:
    """Return the version that the root Cargo.toml promises."""
    manifest = tomllib.loads((root / "Cargo.toml").read_text(encoding="utf-8"))
    return manifest["workspace"]["package"]["rust-version"]


def commands(version: str) -> list[list[str]]:
    """Return what to run. The version named here wins over rust-toolchain.toml.

    The app is not published, and Tauri asks for a newer Rust than the crates.
    The tests go on after one that fails, for a run that differs leaves its log
    in a later one.
    """
    crates = ["--workspace", "--exclude", "thunderjaw-app"]
    return [
        ["rustup", "toolchain", "install", version, "--profile", "minimal"],
        ["cargo", f"+{version}", "test", "--no-fail-fast", *crates, "--all-features"],
    ]


def main() -> None:
    for command in commands(oldest(ROOT)):
        print("+", *command, flush=True)
        result = subprocess.run(command, cwd=ROOT)
        if result.returncode != 0:
            sys.exit(result.returncode)


if __name__ == "__main__":
    main()
