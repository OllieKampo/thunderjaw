"""Say where the work stands: the branch, its plan and the open milestones.

    just status

Claude Code runs this when a session starts (.claude/settings.json), so a
session begins knowing what to do next without reading a procedure.

With --stop-hook it is Claude Code's Stop hook: when a branch with a plan
has uncommitted work that the plan does not mention, it holds the session
once so the work is committed or the plan says where it stands.
"""

from __future__ import annotations

import json
import re
import subprocess
import sys
from pathlib import Path

# A plan from this heading on says where the work stands.
STANDS_FROM = "## Next step"
SETTLED = {"Done", "Deferred", "Dropped"}


def git(*arguments: str) -> str:
    result = subprocess.run(["git", *arguments], capture_output=True, encoding="utf-8")
    return result.stdout.strip() if result.returncode == 0 else ""


def section(text: str, heading: str) -> str:
    match = re.search(
        rf"^## {re.escape(heading)}[^\n]*\n(.*?)(?=^## |\Z)",
        text,
        re.MULTILINE | re.DOTALL,
    )
    return match[1].strip() if match else ""


def field(text: str, label: str) -> str:
    match = re.search(rf"^\*\*{re.escape(label)}:\*\*\s*(.+)$", text, re.MULTILINE)
    return match[1].strip() if match else ""


def boxes(text: str) -> tuple[int, int]:
    """Count the ticked boxes and all boxes of a checklist."""
    found = re.findall(r"^\s*- \[( |x)\]", text, re.MULTILINE)
    return found.count("x"), len(found)


def open_goals(text: str) -> list[str]:
    goals = []
    for line in section(text, "Goals").splitlines():
        cells = [cell.strip() for cell in line.strip().strip("|").split("|")]
        is_goal = len(cells) >= 4 and re.fullmatch(r"G\d+|Gate", cells[0])
        if is_goal and cells[-1] not in SETTLED:
            goals.append(f"{cells[0]} {cells[1]} ({cells[-1]})")
    return goals


def plan_report(root: Path, plan: Path) -> list[str]:
    text = plan.read_text(encoding="utf-8")
    done, total = boxes(section(text, "Commit points"))
    lines = [
        f"plan: {plan.relative_to(root).as_posix()}",
        f"  status: {field(text, 'Status') or 'not stated'}",
        f"  commit points: {done} of {total} done",
    ]
    stands = text[text.find(STANDS_FROM) :] if STANDS_FROM in text else ""
    if not stands:
        lines.append("  it does not say where the work stands (no Next step)")
    lines.extend(f"  {line}" for line in stands.splitlines() if line.strip())
    return lines


def milestone_report(text: str) -> list[str]:
    title = text.splitlines()[0].removeprefix("#").strip()
    lines = [f"open milestone: {title}"]
    goals = open_goals(text)
    lines.extend(f"  {goal}" for goal in goals)
    settled, total = boxes(section(text, "To settle"))
    if settled < total:
        lines.append(
            f"  to settle: {total - settled} of {total} left "
            "(the start-milestone skill)"
        )
    if not goals:
        lines.append("  every goal is settled: ready for the release skill")
    return lines


def report(root: Path) -> str:
    branch = git("rev-parse", "--abbrev-ref", "HEAD") or "(no commits yet)"
    dirty = [line for line in git("status", "--porcelain").splitlines() if line]
    lines = [f"branch: {branch}"]

    plan = root / "planning" / "plans" / f"{branch}.md"
    if plan.is_file():
        lines.extend(plan_report(root, plan))
    elif branch not in {"main", "HEAD", "(no commits yet)"}:
        lines.append(
            "plan: none. Fine for a small fix; otherwise use the plan-branch skill."
        )

    for milestone in sorted(root.glob("planning/milestones/*.md")):
        text = milestone.read_text(encoding="utf-8")
        if field(text, "Status") == "Open":
            lines.extend(milestone_report(text))

    if dirty:
        lines.append(f"uncommitted changes: {len(dirty)} files")
    return "\n".join(lines)


def stop_hook(root: Path) -> None:
    try:
        active = bool(json.load(sys.stdin).get("stop_hook_active"))
    except (json.JSONDecodeError, AttributeError):
        active = False
    if active:
        return  # never hold a session more than once
    branch = git("rev-parse", "--abbrev-ref", "HEAD")
    plan = f"planning/plans/{branch}.md"
    if not (root / plan).is_file():
        return
    status = git("status", "--porcelain").splitlines()
    changed = [line.split(maxsplit=1)[-1] for line in status if line.strip()]
    if not changed or plan in changed:
        return  # nothing unsaved, or the plan already says where things stand
    files = "file" if len(changed) == 1 else "files"
    reason = (
        f"{len(changed)} uncommitted {files} on a branch with a plan. Commit them, "
        f"or rewrite Next step and In progress in {plan} to say what is left, "
        "so the next session can pick the work up from the repository alone."
    )
    print(json.dumps({"decision": "block", "reason": reason}))


def main() -> None:
    top = git("rev-parse", "--show-toplevel")
    if not top:
        return
    root = Path(top)
    if "--stop-hook" in sys.argv:
        stop_hook(root)
    else:
        print(report(root))


if __name__ == "__main__":
    main()
