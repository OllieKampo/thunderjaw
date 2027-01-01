"""Check the repository's own rules: the ones a tool can enforce.

    just rules                              # the checks that need no git base
    python tools/rules.py --ci --base origin/main --pr-title "feat(core): ..."

Each check is here because it must hold every time. Writing it in
AGENTS.md instead would spend words on something an agent can forget.
"""

from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

# Word limits. Raising one is a decision recorded in planning/decisions/.
ROOT_AGENTS_WORDS = 800
FOLDER_AGENTS_WORDS = 400
SKILL_WORDS = {"plan-branch": 900, "finish-branch": 700}
OTHER_SKILL_WORDS = 500
AGENT_WORDS = {
    "reviewer": 1200,
    "product-owner": 300,
    "auditor": 300,
    "enthusiast": 300,
}
OTHER_AGENT_WORDS = 500
# Every file an agent is told to follow: AGENTS.md files, skills and agents.
STANDING_WORDS = 10_000
PLAN_AGREED_WORDS = 800
PLAN_STANDS_WORDS = 600
MILESTONE_WORDS = 1000
ROADMAP_WORDS = 800
DECISIONS_WORDS = 3000
CHANGELOG_USER_WORDS = 1000
CHANGELOG_INTERNAL_WORDS = 500

# Which Thunderjaw crates each crate may use, outside its tests and
# examples, the parts of the app included. A crate's row is added in the
# branch that adds the crate, from the dependency table in the design.
ALLOWED_CRATES: dict[str, set[str]] = {
    "thunderjaw": {"thunderjaw-core"},
    "thunderjaw-core": set(),
    "thunderjaw-sim": {"thunderjaw-core"},
    "thunderjaw-shell": {"thunderjaw-core", "thunderjaw-sim"},
    "thunderjaw-app": {"thunderjaw-core", "thunderjaw-shell"},
}
# The app is not published, and Tauri asks for a newer Rust than the crates
# promise to work with. `just oldest` leaves out what is named here.
NEWER_RUST = {"thunderjaw-app"}

DATE = r"\d{4}-\d{2}-\d{2}"
MILESTONE_STATUS = re.compile(rf"Planned|Open|Released {DATE}")
GOAL_STATUSES = {"To do", "In progress", "Done", "Deferred", "Dropped"}
MILESTONE_SECTIONS = [
    "## Promised to users",
    "## Goals",
    "## To settle",
    "## Not in this release",
    "## Outcome",
]
ROADMAP_STATUSES = {"Planned", "In progress", "Done", "Dropped"}
PLAN_STATUS = re.compile(rf"Draft|Agreed {DATE}")
# The first six are what the developer agrees. The rest say where the work
# stands, and the status shown at the start of a session prints them.
PLAN_SECTIONS = [
    "## Objective",
    "## Scope",
    "## Acceptance criteria",
    "## Approach",
    "## Commit points",
    "## Checks",
    "## Next step",
    "## In progress",
    "## Decisions",
    "## Tried and dropped",
    "## Open questions",
]
PLAN_STANDS_FROM = "## Next step"
CHANGELOG_RELEASED = re.compile(rf"Not yet|{DATE}")
CHANGELOG_INTERNAL = "## Internal changes"

TITLE = re.compile(
    r"(feat|fix|perf|refactor|docs|test|build|ci|chore)"
    r"(\([a-z0-9-]+\))?: [a-z0-9`].*[^.]"
)
TITLE_LENGTH = 72
# A pull request of one of these types changes what users get.
USER_FACING_TYPES = ("feat", "fix", "perf")
USER_FACING_PATHS = re.compile(r"(crates/[^/]+/src|apps|python)/")

# A workflow that can ask for a token of another site, such as crates.io's.
# YAML takes a key with or without quotes, on its own line or inside braces.
ASKS_FOR_TOKENS = re.compile(
    r"""\bid-token["']?\s*:\s*["']?write|\bpermissions["']?\s*:\s*["']?write-all"""
)
ACTION = re.compile(r"""\buses["']?\s*:\s*["']?([^\s"'#,}]+)""")
PINNED = re.compile(r"[^.].*@[0-9a-f]{40}")

LINK = re.compile(r"\[[^\]]*\]\(([^)\s]+)\)")
PRIVATE_NAMES = ".private-names"


def words(text: str) -> int:
    """Count the words: a table's pipes and rules, bullets and boxes are not words."""
    return sum(1 for token in text.split() if any(c.isalnum() for c in token))


def read(path: Path) -> str:
    return path.read_text(encoding="utf-8")


def name(path: Path, root: Path) -> str:
    return path.relative_to(root).as_posix()


def repository_files(root: Path) -> list[Path]:
    """List the files git tracks or would track, so build output is skipped."""
    result = subprocess.run(
        ["git", "ls-files", "--cached", "--others", "--exclude-standard"],
        cwd=root,
        capture_output=True,
        encoding="utf-8",
    )
    if result.returncode == 0:
        paths = [root / line for line in result.stdout.splitlines() if line]
    else:  # not a git checkout, as in the tools' own tests
        paths = [path for path in root.rglob("*") if "target" not in path.parts]
    return sorted(path for path in paths if path.is_file())


def records(root: Path, folder: str) -> list[Path]:
    """List a planning folder's records, without its template."""
    return sorted(
        path
        for path in (root / folder).glob("**/*.md")
        if path.name not in {"TEMPLATE.md", "README.md"}
    )


def field(text: str, label: str) -> str:
    match = re.search(rf"^\*\*{re.escape(label)}:\*\*\s*(.+)$", text, re.MULTILINE)
    return match[1].strip() if match else ""


def section(text: str, heading: str) -> str:
    """Return the text under a `## ` heading, up to the next one."""
    match = re.search(
        rf"^{re.escape(heading)}[^\n]*\n(.*?)(?=^## |\Z)",
        text,
        re.MULTILINE | re.DOTALL,
    )
    return match[1] if match else ""


def table_rows(text: str) -> list[list[str]]:
    """Return the cells of each table row, without header and divider rows."""
    rows = []
    for line in text.splitlines():
        if not line.strip().startswith("|"):
            continue
        cells = [cell.strip() for cell in line.strip().strip("|").split("|")]
        if all(re.fullmatch(r":?-+:?", cell) for cell in cells):
            if rows:
                rows.pop()  # the row above a divider is the header
            continue
        rows.append(cells)
    return rows


def over(path: Path, root: Path, count: int, limit: int, what: str = "") -> list[str]:
    if count <= limit:
        return []
    return [f"{name(path, root)}{what} has {count} words; the limit is {limit}"]


def check_standing_rules(root: Path) -> list[str]:
    """Hold AGENTS.md, the skills and the agents to their word limits."""
    problems = []
    total = 0
    limits: list[tuple[Path, int]] = []
    for path in repository_files(root):
        parts = path.relative_to(root).parts
        if path.name == "AGENTS.md":
            limit = ROOT_AGENTS_WORDS if len(parts) == 1 else FOLDER_AGENTS_WORDS
        elif parts[:2] == (".claude", "skills") and path.suffix == ".md":
            # A file a skill loads on demand counts as a skill of its own.
            limit = (
                SKILL_WORDS.get(parts[2], OTHER_SKILL_WORDS)
                if path.name == "SKILL.md"
                else OTHER_SKILL_WORDS
            )
        elif parts[:2] == (".claude", "agents") and path.suffix == ".md":
            limit = AGENT_WORDS.get(path.stem, OTHER_AGENT_WORDS)
        else:
            continue
        limits.append((path, limit))
    for path, limit in limits:
        count = words(read(path))
        total += count
        problems += over(path, root, count, limit)
    if total > STANDING_WORDS:
        problems.append(
            f"the AGENTS.md files, the skills and the agents total {total} "
            f"words; the limit is {STANDING_WORDS}"
        )
    return problems


def check_sections(path: Path, root: Path, text: str, wanted: list[str]) -> list[str]:
    """Check that a record has its template's sections, in order."""
    found = [line.strip() for line in text.splitlines() if line.startswith("## ")]
    kept = [heading for heading in found if heading in wanted]
    if kept != wanted:
        missing = [heading for heading in wanted if heading not in found]
        detail = f"lacks {', '.join(missing)}" if missing else "has them out of order"
        return [f"{name(path, root)} must have its template's sections; it {detail}"]
    return []


def check_milestones(root: Path) -> list[str]:
    problems = []
    index = root / "planning" / "README.md"
    index_text = read(index) if index.is_file() else ""
    for path in records(root, "planning/milestones"):
        text = read(path)
        problems += over(path, root, words(text), MILESTONE_WORDS)
        problems += check_sections(path, root, text, MILESTONE_SECTIONS)
        status = field(text, "Status")
        if not MILESTONE_STATUS.fullmatch(status):
            problems.append(
                f"{name(path, root)} has the status {status!r}; it must be "
                "Planned, Open or 'Released <YYYY-MM-DD>'"
            )
        for cells in table_rows(section(text, "## Goals")):
            if cells[-1] not in GOAL_STATUSES:
                problems.append(
                    f"{name(path, root)}: goal {cells[0]} has the status "
                    f"{cells[-1]!r}; it must be one of {sorted(GOAL_STATUSES)}"
                )
        link = f"milestones/{path.name}"
        row = next((line for line in index_text.splitlines() if link in line), None)
        if row is None:
            problems.append(f"planning/README.md has no row for {link}")
        elif status and status not in row:
            problems.append(
                f"planning/README.md must give {link} the status {status!r}, "
                "as the milestone's file does"
            )
    return problems


def check_roadmaps(root: Path) -> list[str]:
    problems = []
    for path in records(root, "planning/roadmaps"):
        text = read(path)
        problems += over(path, root, words(text), ROADMAP_WORDS)
        status = field(text, "Status")
        if status not in ROADMAP_STATUSES:
            problems.append(
                f"{name(path, root)} has the status {status!r}; it must be "
                f"one of {sorted(ROADMAP_STATUSES)}"
            )
        for cells in table_rows(section(text, "## Phases")):
            if cells[-1] not in ROADMAP_STATUSES:
                problems.append(
                    f"{name(path, root)}: phase {cells[0]!r} has the status "
                    f"{cells[-1]!r}; it must be one of {sorted(ROADMAP_STATUSES)}"
                )
    return problems


def check_plans(root: Path) -> list[str]:
    problems = []
    for path in records(root, "planning/plans"):
        text = read(path)
        problems += check_sections(path, root, text, PLAN_SECTIONS)
        agreed, heading, stands = text.partition(f"\n{PLAN_STANDS_FROM}")
        problems += over(
            path, root, words(agreed), PLAN_AGREED_WORDS, " (what is agreed)"
        )
        problems += over(
            path,
            root,
            words(heading + stands),
            PLAN_STANDS_WORDS,
            " (where it stands)",
        )
        status = field(text, "Status")
        if not PLAN_STATUS.fullmatch(status):
            problems.append(
                f"{name(path, root)} has the status {status!r}; it must be "
                "Draft or 'Agreed <YYYY-MM-DD>'"
            )
    return problems


def check_decisions(root: Path) -> list[str]:
    problems = []
    for path in records(root, "planning/decisions"):
        problems += over(path, root, words(read(path)), DECISIONS_WORDS)
    return problems


def check_changelogs(root: Path) -> list[str]:
    problems = []
    for path in records(root, "changelogs"):
        text = read(path)
        internal = section(text, CHANGELOG_INTERNAL)
        problems += over(
            path, root, words(internal), CHANGELOG_INTERNAL_WORDS, " (internal part)"
        )
        problems += over(
            path,
            root,
            words(text) - words(internal),
            CHANGELOG_USER_WORDS,
            " (user's part)",
        )
        released = field(text, "Released")
        if not CHANGELOG_RELEASED.fullmatch(released):
            problems.append(
                f"{name(path, root)} has Released {released!r}; it must be "
                "'Not yet' or a date as YYYY-MM-DD"
            )
    return problems


def dependency_tables(manifest: dict, tests: bool = False) -> list[dict]:
    """Return the tables of what a crate uses outside tests and examples.

    With `tests`, those of what it uses there join them.
    """
    kinds = ["dependencies", "build-dependencies"]
    kinds += ["dev-dependencies"] if tests else []
    places = [manifest, *manifest.get("target", {}).values()]
    return [place.get(kind, {}) for place in places for kind in kinds]


def check_crates(root: Path) -> list[str]:
    """Check each crate's version, its Thunderjaw dependencies and its files."""
    problems = []
    licences = {
        licence: (root / licence).read_bytes()
        for licence in ("LICENSE-MIT", "LICENSE-APACHE")
        if (root / licence).is_file()
    }
    manifests = [*root.glob("crates/*/Cargo.toml"), *root.glob("apps/*/Cargo.toml")]
    for manifest_path in sorted(manifests):
        crate = manifest_path.parent
        manifest = tomllib.loads(read(manifest_path))
        package = manifest.get("package", {})
        # The app's folders are named for their part, and not for their crate.
        in_app = crate.parent.name == "apps"
        crate_name = package.get("name", crate.name) if in_app else crate.name
        where = name(manifest_path, root)
        if package.get("version") != {"workspace": True}:
            problems.append(
                f"{where} must take its version from the workspace "
                "(version.workspace = true): every crate carries the release's"
            )
        oldest = package.get("rust-version") == {"workspace": True}
        if not oldest and crate_name not in NEWER_RUST:
            problems.append(
                f"{where} must take its oldest Rust version from the workspace "
                "(rust-version.workspace = true), which `just oldest` tests"
            )
        for table in dependency_tables(manifest, tests=True):
            for dependency, wanted in table.items():
                own = isinstance(wanted, str) or "version" in wanted
                if dependency.startswith("thunderjaw") and own:
                    problems.append(
                        f"{where} asks for a version of {dependency} of its own; "
                        f"write {dependency}.workspace = true, so that the number "
                        "is the release's"
                    )
        if manifest.get("lints") != {"workspace": True}:
            problems.append(f"{where} must take its lints from the workspace")
        if not in_app and not (crate / "README.md").is_file():
            problems.append(f"{name(crate, root)} has no README.md")

        allowed = ALLOWED_CRATES.get(crate_name)
        if allowed is None:
            problems.append(
                f"{crate_name} has no row in ALLOWED_CRATES in tools/rules.py; "
                "add the Thunderjaw crates the design lets it use"
            )
        else:
            used = {
                dependency
                for table in dependency_tables(manifest)
                for dependency in table
                if dependency.startswith("thunderjaw")
            }
            for dependency in sorted(used - allowed):
                problems.append(
                    f"{where} depends on {dependency}, which {crate_name} may "
                    "use only in tests and examples"
                )

        if package.get("publish", True) is False:
            continue
        # cargo leaves a missing licence out of the package without a word.
        for licence, text in licences.items():
            copy = crate / licence
            if not copy.is_file() or copy.read_bytes() != text:
                problems.append(
                    f"{name(crate, root)} goes to crates.io, so it needs an "
                    f"exact copy of the root {licence}; copy it there"
                )
        for key in ("description", "readme", "keywords", "categories"):
            if key not in package:
                problems.append(f"{where} goes to crates.io and has no {key}")
    return problems


def check_shared_version(root: Path) -> list[str]:
    """Hold our own crates in the root manifest to the workspace's version.

    Without a path, as on crates.io, that number is all that picks the crate.
    """
    path = root / "Cargo.toml"
    if not path.is_file():
        return []
    workspace = tomllib.loads(read(path)).get("workspace", {})
    version = workspace.get("package", {}).get("version")
    problems = []
    for crate, wanted in workspace.get("dependencies", {}).items():
        if not crate.startswith("thunderjaw"):
            continue
        asked = wanted.get("version") if isinstance(wanted, dict) else wanted
        if asked != version:
            problems.append(
                f"Cargo.toml asks for {crate} {asked or 'of any version'}, and the "
                f"workspace is at {version}; write version = \"{version}\" there too"
            )
    return problems


def check_passed_on(root: Path) -> list[str]:
    """Hold the umbrella to turning each feature on in the crates it passes on.

    No build of the workspace shows a missing one, because there each crate
    also turns its features on for the others.
    """
    path = root / "crates/thunderjaw/Cargo.toml"
    if not path.is_file():
        return []
    umbrella = tomllib.loads(read(path))
    problems = []
    for crate in umbrella.get("dependencies", {}):
        manifest = root / "crates" / crate / "Cargo.toml"
        if not crate.startswith("thunderjaw-") or not manifest.is_file():
            continue
        for feature in tomllib.loads(read(manifest)).get("features", {}):
            turns_on = umbrella.get("features", {}).get(feature, [])
            ways = {f"{crate}/{feature}", f"{crate}?/{feature}"}
            if feature != "default" and not ways & set(turns_on):
                problems.append(
                    f"{name(path, root)} does not pass on the feature {feature} "
                    f"of {crate}; add {crate}/{feature} to its own {feature}"
                )
    return problems


def cargo_metadata(root: Path) -> dict:
    """Return what cargo would build, with every feature of the workspace on."""
    command = ["cargo", "metadata", "--format-version=1", "--all-features", "--locked"]
    result = subprocess.run(command, cwd=root, capture_output=True, encoding="utf-8")
    if result.returncode != 0:
        sys.exit(f"cannot read the crates' features: {result.stderr.strip()}")
    return json.loads(result.stdout)


def check_same_everywhere(metadata: dict) -> list[str]:
    """Hold nalgebra and parry to what gives the same result everywhere.

    Any crate in the build can turn a feature on for all the others, so
    this reads what cargo settled on and not what our manifests ask for.
    """
    problems = []
    versions = {package["id"]: package for package in metadata["packages"]}
    for node in metadata["resolve"]["nodes"]:
        package = versions[node["id"]]
        what = f"{package['name']} {package['version']}"
        if package["name"].startswith("parry"):
            if "enhanced-determinism" not in node["features"]:
                problems.append(
                    f"{what} is built without enhanced-determinism, so what a "
                    "ray meets differs between platforms"
                )
            continue
        if package["name"] != "nalgebra":
            continue
        if "std" in node["features"]:
            problems.append(
                f"a crate turns on the feature std of {what}, whose matrix "
                "products differ between processors; "
                "`cargo tree --all-features -e features -i nalgebra` says which"
            )
        if "libm-force" not in node["features"]:
            problems.append(
                f"{what} is built without libm-force, so its maths functions "
                "differ between platforms"
            )
    return problems


def check_pinned_actions(root: Path) -> list[str]:
    """Hold a workflow that can ask for a token to actions named by a commit.

    Whoever owns an action can move its tag to other code, and that code
    could then ask for the token. An action or a workflow of this repository
    is refused there too, since what it uses in turn is not looked at.
    """
    problems = []
    for path in sorted((root / ".github/workflows").glob("*.y*ml")):
        lines = read(path).splitlines()
        text = "\n".join(line for line in lines if not line.lstrip().startswith("#"))
        if not ASKS_FOR_TOKENS.search(text):
            continue
        for action in ACTION.findall(text):
            if not PINNED.fullmatch(action):
                problems.append(
                    f"{name(path, root)} can ask for a token, so it may use only "
                    "actions of other repositories, by their full commit with the "
                    f"version in a comment, and not {action}"
                )
    return problems


def check_links(root: Path) -> list[str]:
    """Check that each relative link leads to a file, and each code block ends.

    A page is code from a block that never ends to its last line, and the
    links in it are not seen here either.
    """
    problems = []
    for path in repository_files(root):
        if path.suffix != ".md" or path.name == "TEMPLATE.md":
            continue
        fenced = 0  # the line on which an open code block starts
        for number, line in enumerate(read(path).splitlines(), start=1):
            if line.lstrip().startswith("```"):
                fenced = 0 if fenced else number
            if fenced:
                continue
            for target in LINK.findall(line):
                if re.match(r"[a-z][a-z0-9+.-]*:|#", target) or "<" in target:
                    continue  # another site, an anchor on this page, a placeholder
                file = target.split("#")[0]
                base = root if file.startswith("/") else path.parent
                if not (base / file.lstrip("/")).exists():
                    problems.append(
                        f"{name(path, root)}:{number} links to {target}, "
                        "which does not exist"
                    )
        if fenced:
            problems.append(
                f"{name(path, root)}:{fenced} opens a code block that never ends"
            )
    return problems


def check_private_names(root: Path) -> list[str]:
    """Refuse a name from a private repository, read from an ignored file.

    The names cannot be listed here, in a public repository. Whoever has
    them keeps one on each line of `.private-names`, which git ignores.
    """
    listing = root / PRIVATE_NAMES
    if not listing.is_file():
        return []
    names = [
        line.strip().lower()
        for line in read(listing).splitlines()
        if line.strip() and not line.startswith("#")
    ]
    problems = []
    for path in repository_files(root):
        if path.name == PRIVATE_NAMES:
            continue
        try:
            lines = read(path).lower().splitlines()
        except UnicodeDecodeError:
            continue  # not text
        for number, line in enumerate(lines, start=1):
            for index, private in enumerate(names, start=1):
                if private in line:
                    # The name itself stays out of the output, which may be pasted.
                    problems.append(
                        f"{name(path, root)}:{number} holds private name "
                        f"{index} of {PRIVATE_NAMES}; nothing private is "
                        "ever committed"
                    )
    return problems


def check_no_plans(root: Path) -> list[str]:
    return [
        f"{name(path, root)} must be deleted before the pull request opens "
        "(its content moves to the description)"
        for path in records(root, "planning/plans")
    ]


def changed_files(root: Path, base: str) -> set[str]:
    result = subprocess.run(
        ["git", "diff", "--name-only", f"{base}...HEAD"],
        cwd=root,
        capture_output=True,
        encoding="utf-8",
    )
    if result.returncode != 0:
        sys.exit(f"cannot compare with {base}: {result.stderr.strip()}")
    return set(result.stdout.splitlines())


def check_changelog_entry(title: str, changed: set[str]) -> list[str]:
    """Ask for a changelog entry when a pull request changes what users get."""
    if not title.startswith(USER_FACING_TYPES):
        return []
    if not any(USER_FACING_PATHS.match(path) for path in changed):
        return []
    if any(path.startswith("changelogs/") for path in changed):
        return []
    return [
        f"a {title.split(':')[0]} pull request changes what users get, so "
        "the open release's file in changelogs/ needs an entry that starts "
        "with the crate's name"
    ]


def check_title(title: str) -> list[str]:
    if not TITLE.fullmatch(title):
        return [
            f"pull request title {title!r} must read '<type>(<crate>): <summary>', "
            "with a lowercase summary and no full stop, such as "
            "'feat(filters): add the unscented filter'"
        ]
    if len(title) > TITLE_LENGTH:
        return [f"pull request title is over {TITLE_LENGTH} characters"]
    return []


def check_repository(root: Path) -> list[str]:
    """Run every check that needs neither a git base nor a pull request."""
    return (
        check_standing_rules(root)
        + check_milestones(root)
        + check_roadmaps(root)
        + check_plans(root)
        + check_decisions(root)
        + check_changelogs(root)
        + check_crates(root)
        + check_shared_version(root)
        + check_passed_on(root)
        + check_pinned_actions(root)
        + check_links(root)
        + check_private_names(root)
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--ci", action="store_true", help="also refuse leftover plans")
    parser.add_argument("--base", help="git revision the pull request merges into")
    parser.add_argument("--pr-title", help="pull request title to check")
    arguments = parser.parse_args()

    problems = check_repository(ROOT) + check_same_everywhere(cargo_metadata(ROOT))
    if arguments.ci:
        problems += check_no_plans(ROOT)
    if arguments.pr_title is not None:
        problems += check_title(arguments.pr_title)
        if arguments.base:
            problems += check_changelog_entry(
                arguments.pr_title, changed_files(ROOT, arguments.base)
            )

    for problem in problems:
        print(f"rules: {problem}")
    if problems:
        sys.exit(1)
    print("rules: all checks pass")


if __name__ == "__main__":
    main()
