---
name: finish-branch
description: Finish a branch before its pull request opens. Update it, run the checks, mark the records, write the description from the plan, delete the plan, have it reviewed and handle the findings. Use when the work on a branch is done, or when asked to wrap up, review or write the pull request for a branch.
---

# Finish a branch

1. **Update.** `git fetch origin`, then `git merge origin/main` if `main`
   has moved. Pull requests are merged with a merge commit and never
   squashed, so every commit of the branch lands on `main`. Look through
   `git log origin/main..`: each commit is one logical change with a
   Conventional Commits subject, and none holds anything private.

2. **Check.** `just check` must pass. A change users would notice has its
   entry in the open release's file in `changelogs/`, starting with the
   crate's name. Any other change has one line under **Internal
   changes**.

3. **Mark the records.** Set the milestone goal or roadmap phase the
   branch completes to *Done*. A decision that constrains later work goes
   into `planning/decisions/<area>.md`, and the design page says what the
   code now does.

4. **Describe.** Write the description to `target/pr.md`, from
   `.github/pull_request_template.md`. Its first line is the title,
   `# <type>(<crate>): <summary>`, which CI holds to 72 characters. The
   plan is the source:
   - its objective and **Part of** line go in **Objective**;
   - its criteria go in **Acceptance criteria**, numbered as there, each
     met or not met with its evidence, checked against the branch as it
     stands;
   - its decisions, what was tried and dropped, and where the commits
     left the commit points go in **Changes**;
   - its checks are what **Verification** reports: each command and its
     result, each reference value, each figure with its seed and machine.
     "Tests pass" is not a result;
   - its open questions go in **Limitations**.

   Then read it as the reviewer and remove anything that tells them what
   to conclude.

5. **Drop the plan.** `git rm` the plan and commit
   `docs: drop the plan for <branch>`. CI refuses a pull request that
   still has one.

6. **Choose the reviewers.**
   - A branch that had a plan is always reviewed, by `reviewer`.
   - `architect` joins when the branch touches more than one crate, or a
     crate and the app or the bindings.
   - `performance-hawk` joins when it changes a step loop, a solver, a
     planner, a filter's update or a benchmark.
   - For a branch without a plan, ask the developer whether they want a
     review, with your recommendation. Recommend one when it changes a
     public API or is more than about a hundred lines.

7. **Run the review.** Commit everything first. Write
   `target/review/findings.md`: the commit reviewed, and a row for each
   reviewer with its state, `not started`, `running` or `in`. Start each
   reviewer as a fresh sub-agent, at most two at once, telling it only:

   ```text
   Review the branch `<branch>`. Its description is in `target/pr.md`.
   ```

   Add nothing about how the work went or what worries you. Change
   nothing git tracks until the last report is in. As each arrives, copy
   its findings into the file, so a session that ends part way can carry
   on. If you cannot start a sub-agent, say so and ask how the developer
   wants the branch reviewed. Never review it yourself in the same
   context.

8. **Handle the findings.** They are claims to check, not instructions.
   Check each against the code. Fix those that hold, in new commits, and
   rerun `just check`. Decline the rest, each with a reason. A bug outside
   the branch becomes a GitHub issue, with the developer's agreement.
   Write each outcome into the findings file, then rewrite
   `target/pr.md` so it describes the branch as it now stands, with the
   findings fixed and declined under **Review**. Ask for a second review
   only if the fixes changed behaviour substantially, and stop after two
   rounds.

9. **Hand over.** Give the developer the description, and the findings
   fixed and declined. Open the pull request only when they ask:

   ```sh
   git push
   tail -n +3 target/pr.md | gh api 'repos/{owner}/{repo}/pulls' \
     -f title='<title>' -f head='<branch>' -f base=main -F body=@-
   ```

   A cloud session refuses `gh pr create`. Then write the number into the
   roadmap phase's row, if the branch had one.
