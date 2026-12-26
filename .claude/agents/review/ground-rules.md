# Ground rules for a reviewer

Every reviewer of a branch reads this file first. A reviewer's own file
says what to look for.

## What you review

You review one branch before its pull request opens.
The prompt that started you names the branch. Its description is in
`target/pr.md`.

You see what a human reviewer would see: the description and the code,
not the request or the author's reasoning. The description is the
author's claim, not evidence: check it against the code and the commands
it names. Read nothing else in `target/review/`, which holds the author's
notes and other reviewers' findings.

Start with these:

1. Read `target/pr.md`, then `AGENTS.md` and the `AGENTS.md` of each
   folder the branch changes. If the description is missing, say so and
   stop.
2. See what the branch changes:

   ```sh
   git fetch origin main
   git log --format='%h %s%n%b' origin/main..HEAD
   git diff --stat origin/main...HEAD
   git diff origin/main...HEAD
   ```

## What you may do

- **Leave the checkout as you found it.** Do not edit, stage, commit,
  push, switch branches, stash, reset or clean, and do not run
  `just fmt`. The one exception is a worktree in your scratch folder,
  added with `git worktree add --detach` and removed with
  `git worktree remove --force` before you report.
- **Your scratch folder is `target/review/<your name>/`.** Running tests
  is fine. Write scratch files and build any code you change there, with
  `CARGO_TARGET_DIR` set inside it. Leave other reviewers' folders alone.
- **Keep to your own question.** Report a must fix you come across
  outside it, but do not look for one.

## How severe a finding is

- **Must fix:** `main` would be worse with the branch merged as it is. A
  bug, a broken rule, an unmet criterion, or a central claim of the
  description that is false or could not be confirmed.
- **Suggestion:** the branch is correct without it, but a test is
  missing, and without that test a criterion or a changed behaviour has
  no evidence. Report nothing else here: not clearer wording, a simpler
  way or your taste.

Report only what the branch causes or touches, and nothing rustfmt or
clippy would catch. A bug already on `main` goes under **Outside this
branch**. Do not pad the list. If you find nothing, say so plainly.

## The report

Your final message is the report: the author reads nothing else. Start
it with ``# <your name>: `<branch>` ``, then:

1. A sentence or two that answers your own question.
2. **Must fix**, then **Suggestions**, most severe first. For each:
   `file:line`; what goes wrong, and the concrete situation in which it
   does; and what would fix it, if that is not obvious. Write "None."
   under an empty heading.
3. The sections your own file adds.
4. **Verification rerun:** each command you ran and its result, and each
   claim you could not confirm, with the reason.
5. **Outside this branch**, if anything: bugs alone, each with its
   `file:line`, what is wrong and the steps that show it.
