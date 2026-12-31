# Plan: `claude/project-thread-c8jzru`

**Status:** Agreed 2026-12-31

**Part of:** [0.2.0](../../milestones/0.2.md), goal G17

## Objective

Publish `thunderjaw-core` and `thunderjaw` from CI, so that 0.2.0 goes to crates.io from the commit that CI tested and no token is ever made or stored. The upload waits for the developer's approval. A rehearsal does everything but the upload.

## Scope

- **In:** a workflow started by hand, the script behind it, the tag on the published commit, and the release skill's publishing steps. `SECURITY.md` stops saying that nothing is published.
- **Out:**
  - Publishing 0.2.0, which is the release's own work.
  - A crate's first version. crates.io takes that only from a person, so 0.4.0's seven new crates still go up by hand.
  - The app's installers, PyPI, and signed proof of where a package came from.

## Acceptance criteria

1. Started by hand on `main` without the upload, the workflow waits for approval, gets a token from crates.io, and stops before the upload. crates.io still has only what it had. This can run only after the merge, since GitHub starts only workflows that `main` has.
2. Only the upload job can ask for a token. It runs in the environment `crates-io`, which takes only `main`, and compiles nothing. The repository holds no crates.io secret, and `just rules` refuses a workflow that can ask for a token and has an action not pinned to a full commit.
3. With the upload on, the workflow stops before it asks for approval, and says why, when:
   - it does not run on `main`, or CI has not passed on the commit;
   - the version's milestone is not *Released*;
   - a crate is new to crates.io;
   - every crate already has the version, or one has it from another commit;
   - the tag exists on another commit.
4. The files uploaded have the checksums of the files tested, and crates.io then gives the same ones.
5. After an upload that stopped half way, running the failed job again uploads only the crates that are missing.
6. A finished upload tags its commit `v<version>`. A rehearsal tags nothing.
7. The release skill says how to publish from CI, how the developer sets it up once, and how to publish by hand when CI cannot.

## Approach

1. **What would go up.** `tools/publish.py`, standard library only, like the other tools. It reads the crates and the version from `cargo metadata`, and what crates.io has from its index (the Cargo book, *Registry index*, *Index files*). It takes each package's SHA-256 and gives each crate a state: missing, the same, different or new. It prints them with everything in criterion 3 that would stop an upload, and `just publishable` runs it. It only reports, and with `--strict` it also fails.
2. **The upload.** `tools/publish.py upload` packs again, refuses a file whose checksum is not the tested one, runs `cargo publish --locked --no-verify` with `-p` for each missing crate, and compares the checksums that crates.io then gives. `--rehearse` adds `--dry-run`.
3. **The workflow.** `.github/workflows/publish.yml`, started by hand with one switch, `upload`, off by default. Three jobs, one run at a time, no cache:
   - `pack`, which can only read: `just package`, then step 1's report into the run's summary, with whether macOS has passed.
   - `upload`, in `crates-io`: `rust-lang/crates-io-auth-action`, then step 2. The action revokes the token when the job ends.
   - `tag`, only after an upload, and the only job that can write: an annotated tag, `<version> <name>`.

   `tools/rules.py` gains the check on pinned actions.
4. **The records.** `publishing.md` and step 8 of the release skill, the crate releases row in `docs/repository.md`, an entry in `planning/decisions/workflow.md`, a line in 0.4.0's *To settle* on its new crates, `SECURITY.md`, and the changelog's internal changes.
5. **After the merge.** The developer makes the environment on GitHub and names the workflow on both crates' pages on crates.io. Then the rehearsal runs, and a small branch marks G17 *Done* with its result.

## Commit points

- [x] `build: say what a release would publish`: step 1
- [x] `build: upload only what was tested`: step 2
- [x] `ci: publish the crates from CI`: step 3
- [x] `docs: publish a release from CI`: step 4

## Checks

- `tools/tests/test_publish.py`: each stop in criterion 3 and each state of a crate, on stored index answers; a wrong checksum; half an upload; and that a rehearsal never runs `cargo publish` without `--dry-run`.
- The commit of 0.1.0 packs to the two checksums that crates.io holds.
- `actionlint` on the workflow, once, and `just check`.
- No frames, units, algorithms or benchmarks.

## Next step

The `finish-branch` skill, from its second step. The scripts were tried for real where they can be: on 0.1.0's commit the report finds both files of crates.io and stops only because they are there, a rehearsal without a token runs to its end, and each script of the workflow was run with stand-ins for what it calls. `actionlint`, with `shellcheck`, finds nothing.

## In progress

Nothing.

## Decisions

- 2026-12-27: No stored token, and the tag follows the upload. The developer's, from [the project's decisions](../../decisions/project.md).
- 2026-12-31: The developer agreed the plan, the tag made by the workflow included, and chose that every upload waits for their approval on GitHub. An upload is permanent, and anyone who can write to the repository, a session included, can start the workflow. GitHub takes what a session does for the developer's own doing, so the release skill also says that a session never approves. A run waits up to 30 days. Starting the workflow as the only approval was the alternative.
- 2026-12-31: The environment would be there without an approval too. crates.io checks the repository, the workflow's file name and the environment, and never the branch. Without an environment that takes only `main`, a changed copy of the workflow on any branch could publish.
- 2026-12-31: An upload needs its milestone to be *Released*. `main` carries the next version as soon as a release is out, so an early start would publish an unfinished one for good.
- 2026-12-31: macOS is shown and does not stop an upload. Its run on 0.1.0's commit failed after one on the release branch had passed, and GitHub is short of Macs.
- 2026-12-31: The upload job compiles nothing, so no dependency's build script runs where a token can be had. The job before it has built and tested the same files.
- 2026-12-31: Checksums can be compared, because packing is repeatable: 0.1.0's commit, packed on another computer than the one it was published from, gave both of crates.io's checksums.
- 2026-12-31: The script picks the crates, because `cargo publish --workspace` refuses to run once one of them is up.

## Tried and dropped

Nothing.

## Open questions

None. Two things for the release steps:

- Once 0.2.0 is up, the developer turns on *Require trusted publishing for all new versions* for both crates, so that no token can publish them. It can be turned off again.
- A rehearsal does not prove that both crates are set up: crates.io gives a token when one is. If the second is not, its upload fails after the first is up, and it is mended by setting it up and running the job again.
