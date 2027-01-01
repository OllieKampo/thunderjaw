"""Say what a release would put on crates.io, and upload it.

    just publishable

It packs each published crate, looks up what crates.io has of it, and lists
everything that would stop an upload. It changes nothing.

It needs the network and a checkout with nothing uncommitted. CI's publish
workflow, .github/workflows/publish.yml, runs it with --strict, which fails
if anything would stop an upload. Once the developer has approved, it runs

    python tools/publish.py upload --tested <the checksums of the first run>

which uploads the crates that crates.io lacks, or with --rehearse does all
but that.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import subprocess
import sys
import time
import urllib.error
import urllib.request
from dataclasses import dataclass
from pathlib import Path

from rules import field, read

ROOT = Path(__file__).resolve().parent.parent
INDEX = "https://index.crates.io"
# How the index says that it has no such crate (the Cargo book, "Registry
# Index", "Nonexistent Crates").
NO_CRATE = {404, 410, 451}

# What crates.io has of a crate at the release's version.
NEW = "is not on crates.io at all"
MISSING = "not there yet"
SAME = "there, the same file"
DIFFERENT = "there, another file"


@dataclass(frozen=True)
class Release:
    """The version every crate carries, and the commit it would be made from."""

    version: str
    crates: list[str]
    repository: str  # owner/name on GitHub
    folder: Path  # where cargo leaves the packed crates
    branch: str  # the full name of the ref, or nothing
    commit: str

    @property
    def tag(self) -> str:
        return f"v{self.version}"


def output(*command: str) -> str:
    result = subprocess.run(command, cwd=ROOT, stdout=subprocess.PIPE, encoding="utf-8")
    if result.returncode != 0:
        sys.exit(result.returncode)
    return result.stdout.strip()


def release_of(metadata: dict, branch: str, commit: str) -> Release:
    # An empty list is `publish = false`.
    published = [crate for crate in metadata["packages"] if crate["publish"] != []]
    versions = {crate["version"] for crate in published}
    if len(versions) != 1:
        sys.exit(f"the crates must carry one version, not {sorted(versions)}")
    return Release(
        version=versions.pop(),
        crates=sorted(crate["name"] for crate in published),
        repository=published[0]["repository"].removeprefix("https://github.com/"),
        folder=Path(metadata["target_directory"]) / "package",
        branch=branch,
        commit=commit,
    )


def this_release() -> Release:
    metadata = output(
        "cargo", "metadata", "--format-version=1", "--no-deps", "--locked"
    )
    # CI says what it was started on. Its checkout may be on no branch.
    branch = os.environ.get("GITHUB_REF") or output(
        "git", "rev-parse", "--symbolic-full-name", "HEAD"
    )
    return release_of(json.loads(metadata), branch, output("git", "rev-parse", "HEAD"))


def pack(release: Release) -> dict[str, str]:
    """Pack each crate, and return the SHA-256 of its file.

    The same commit gives the same bytes on any computer, so the sums say
    whether two files are one.
    """
    command = ["cargo", "package", "--locked", "--no-verify"]
    for crate in release.crates:
        command += ["--package", crate]
    output(*command)
    return {
        crate: hashlib.sha256(
            (release.folder / f"{crate}-{release.version}.crate").read_bytes()
        ).hexdigest()
        for crate in release.crates
    }


def fetch(url: str, headers: dict[str, str] | None = None) -> str:
    request = urllib.request.Request(url, headers=headers or {})
    with urllib.request.urlopen(request, timeout=30) as answer:
        return answer.read().decode()


def index_entry(crate: str) -> str | None:
    """Return what the index holds of a crate, a line for each version."""
    # Crates with a name of up to three letters have another place.
    try:
        return fetch(f"{INDEX}/{crate[:2]}/{crate[2:4]}/{crate}")
    except urllib.error.HTTPError as error:
        if error.code in NO_CRATE:
            return None
        raise


def state(entry: str | None, version: str, packed: str) -> str:
    """Compare a crate's packed file with what the index holds."""
    if entry is None:
        return NEW
    for line in entry.splitlines():
        found = json.loads(line)
        if found["vers"] == version:
            return SAME if found["cksum"] == packed else DIFFERENT
    return MISSING


def states(release: Release, packed: dict[str, str]) -> dict[str, str]:
    return {
        crate: state(index_entry(crate), release.version, packed[crate])
        for crate in release.crates
    }


def has_passed(release: Release, workflow: str) -> bool:
    """Say whether a workflow has passed on the commit, on `main` itself."""
    headers = {"Accept": "application/vnd.github+json"}
    if token := os.environ.get("GITHUB_TOKEN"):
        headers["Authorization"] = f"Bearer {token}"
    runs = fetch(
        f"https://api.github.com/repos/{release.repository}/actions/workflows/"
        f"{workflow}/runs?branch=main&status=success&head_sha={release.commit}",
        headers,
    )
    return json.loads(runs)["total_count"] > 0


def milestone(root: Path, version: str) -> tuple[str, str]:
    """Return the name and the status of the milestone a version belongs to."""
    path = root / f"planning/milestones/{version.rpartition('.')[0]}.md"
    if not path.is_file():
        return "", f"missing: there is no {path.relative_to(root).as_posix()}"
    text = read(path)
    _, _, name = text.splitlines()[0].removeprefix("# ").partition(" ")
    return name, field(text, "Status")


def tagged_commit(tag: str) -> str:
    """Return the commit a tag on GitHub leads to, or nothing."""
    found = output(
        "git", "ls-remote", "origin", f"refs/tags/{tag}", f"refs/tags/{tag}^{{}}"
    )
    # An annotated tag has two lines, and the second names the commit.
    return found.splitlines()[-1].split()[0] if found else ""


def stops(
    release: Release,
    found: dict[str, str],
    *,
    ci_passed: bool,
    status: str,
    tagged: str,
) -> list[str]:
    """Return everything that would stop an upload."""
    reasons = []
    if release.branch != "refs/heads/main":
        reasons.append(f"this is {release.branch}, and only main is published")
    if not ci_passed:
        reasons.append("CI has not passed on this commit on main")
    if not status.startswith("Released "):
        reasons.append(
            f"the milestone of {release.version} is {status}, not Released: "
            "the release skill closes it"
        )
    for crate, there in found.items():
        if there == NEW:
            reasons.append(
                f"{crate} {NEW}, which takes a crate's first version only from a "
                "person: publish it by hand"
            )
        elif there == DIFFERENT:
            reasons.append(
                f"crates.io has {crate} {release.version} from another commit"
            )
    if all(there == SAME for there in found.values()):
        reasons.append(f"every crate has {release.version} already")
    if tagged and tagged != release.commit:
        reasons.append(f"the tag {release.tag} is on another commit, {tagged[:7]}")
    return reasons


def report(
    release: Release,
    name: str,
    packed: dict[str, str],
    found: dict[str, str],
    reasons: list[str],
    macos_passed: bool,
) -> str:
    """Write what would go up, in Markdown, for the page of a CI run too."""
    lines = [f"# {release.version} {name}".rstrip(), ""]
    lines += [f"Commit {release.commit}.", ""]
    lines += [
        f"| Crate | {release.version} on crates.io | SHA-256 |",
        "| --- | --- | --- |",
    ]
    lines += [f"| {crate} | {found[crate]} | {packed[crate]} |" for crate in found]
    lines += ["", f"macOS has {'' if macos_passed else 'not '}passed on this commit."]
    if reasons:
        lines += [
            "",
            "This stops an upload:",
            "",
            *(f"- {reason}" for reason in reasons),
        ]
    else:
        lines += ["", "Nothing stops an upload."]
    return "\n".join(lines) + "\n"


def publish_command(crates: list[str], rehearse: bool) -> list[str]:
    """Return what uploads the crates. Cargo puts them in order and waits for each.

    They are named, because with --workspace cargo refuses to start once
    crates.io has one of them. Nothing is built: the files were built and
    tested before, and here a build script could reach the token.
    """
    command = ["cargo", "publish", "--locked", "--no-verify"]
    for crate in crates:
        command += ["--package", crate]
    return [*command, "--dry-run"] if rehearse else command


def to_upload(
    packed: dict[str, str],
    tested: dict[str, str],
    found: dict[str, str],
    rehearse: bool,
) -> list[str]:
    """Return the crates to upload: all in a rehearsal, or else those missing.

    A run that stopped half way is run again, so some may be there.
    """
    if packed != tested:
        sys.exit(f"packed {packed}, which is not what was tested: {tested}")
    if rehearse:
        return list(packed)
    for crate, there in found.items():
        if there not in {MISSING, SAME}:
            sys.exit(f"{crate} {there}: nothing was uploaded")
    return [crate for crate, there in found.items() if there == MISSING]


def upload(release: Release, tested: dict[str, str], rehearse: bool) -> None:
    packed = pack(release)
    crates = to_upload(packed, tested, states(release, packed), rehearse)
    if crates:
        command = publish_command(crates, rehearse)
        print("+", *command, flush=True)
        result = subprocess.run(command, cwd=ROOT)
        if result.returncode != 0:
            sys.exit(result.returncode)
    if rehearse:
        print("This was a rehearsal: nothing was uploaded.")
        return
    # Cargo has waited for the index, but not every copy of it is as new.
    for wait in (0, 5, 10, 20, 40, 80):
        time.sleep(wait)
        found = states(release, packed)
        if set(found.values()) == {SAME}:
            print(f"crates.io has {release.version} of each crate, as it was tested.")
            return
    sys.exit(f"crates.io does not have what was uploaded: {found}")


def tell_ci(variable: str, text: str) -> None:
    """Add text to one of the files that GitHub reads after a step."""
    if path := os.environ.get(variable):
        with open(path, "a", encoding="utf-8") as file:
            file.write(text)


def tell(release: Release, strict: bool) -> None:
    packed = pack(release)
    found = states(release, packed)
    name, status = milestone(ROOT, release.version)
    reasons = stops(
        release,
        found,
        ci_passed=has_passed(release, "ci.yml"),
        status=status,
        tagged=tagged_commit(release.tag),
    )
    text = report(
        release, name, packed, found, reasons, has_passed(release, "macos.yml")
    )
    print(text)
    tell_ci("GITHUB_STEP_SUMMARY", text)
    tell_ci(
        "GITHUB_OUTPUT",
        f"packed={json.dumps(packed)}\n"
        f"tag={release.tag}\n"
        f"title={release.version} {name}\n",
    )
    if strict and reasons:
        sys.exit(1)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--strict", action="store_true", help="fail if anything stops an upload"
    )
    actions = parser.add_subparsers(dest="action")
    sender = actions.add_parser("upload", help="upload what crates.io lacks")
    sender.add_argument(
        "--tested",
        type=json.loads,
        required=True,
        help="the checksum of each tested file, as JSON",
    )
    sender.add_argument("--rehearse", action="store_true", help="do all but the upload")
    arguments = parser.parse_args()

    if arguments.action == "upload":
        upload(this_release(), arguments.tested, arguments.rehearse)
    else:
        tell(this_release(), arguments.strict)


if __name__ == "__main__":
    main()
