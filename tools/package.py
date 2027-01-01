"""Pack every published crate as crates.io would get it, and try each package.

    just package

The dry run packs the crates and builds each from its package, and uploads
nothing. Then each package runs its own tests, with the features a user gets
by default and with all of them. That finds a test that reads a file which
the package lacks, and an umbrella that only works inside the workspace.

It needs the network and a checkout with nothing uncommitted.
"""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def packages(metadata: dict) -> dict[str, str]:
    """Return where cargo unpacks each crate that is published."""
    folder = Path(metadata["target_directory"]) / "package"
    return {
        crate["name"]: (folder / f"{crate['name']}-{crate['version']}").as_posix()
        for crate in metadata["packages"]
        # An empty list is `publish = false`.
        if crate["publish"] != []
    }


def commands(metadata: dict) -> list[list[str]]:
    """Return what to run."""
    found = packages(metadata)
    run = [["cargo", "publish", "--workspace", "--dry-run", "--locked"]]
    for crate, folder in found.items():
        test = ["cargo", "test", "--manifest-path", f"{folder}/Cargo.toml"]
        test += ["--target-dir", f"{metadata['target_directory']}/packed"]
        # A version that is not on crates.io yet is found in its package.
        for other, path in found.items():
            if other != crate:
                test += ["--config", f'patch.crates-io.{other}.path="{path}"']
        run += [test, [*test, "--all-features"]]
    return run


def main() -> None:
    read = ["cargo", "metadata", "--format-version=1", "--no-deps", "--locked"]
    result = subprocess.run(read, cwd=ROOT, stdout=subprocess.PIPE, encoding="utf-8")
    if result.returncode != 0:
        sys.exit(result.returncode)
    for command in commands(json.loads(result.stdout)):
        print("+", *command, flush=True)
        result = subprocess.run(command, cwd=ROOT)
        if result.returncode != 0:
            sys.exit(result.returncode)


if __name__ == "__main__":
    main()
