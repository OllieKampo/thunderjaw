---
name: release
description: Ship a release once its milestone's goals are settled. Check the gate, run the release agents, close the changelog and the milestone, and confirm the one version every crate carries. Use when asked to release, cut, ship or tag a version, or when just status says a milestone is ready.
---

# Ship a release

A release is a tag on `main`. From 0.1.0 it also publishes
`thunderjaw-core` and `thunderjaw` on crates.io, and from 0.4.0 the other
crates. The publishing steps join this skill before 0.1.0 ships. A
published version is permanent: publish only when the developer asks.

1. **Check it is ready.** Every goal of the milestone is *Done*,
   *Deferred* or *Dropped*, each of the last two with a reason, and every
   box under **To settle** is ticked. Every earlier release is
   *Released*. `main` is green. Work on a branch named
   `chore/release-<version>`.

2. **Run the gate afresh** on that branch, with the command the gate's
   goal names. Write its figures under **Measured** in
   `changelogs/<release>.md`, with the machine and the seed. A gate that
   fails stops the release.

3. **Run the release agents,** each as a fresh sub-agent told only the
   release's number. If you cannot start a sub-agent, say so and ask the
   developer how they want it done. Never play an agent yourself in the
   same context.
   - `product-owner` tries each line of **Promised to users**. The
     developer decides each finding: fix it, say so in the changelog, or
     move it to a later release.
   - `enthusiast` offers ideas. Show them to the developer. An idea goes
     further only if they pick it. Give each idea not picked one line in
     the milestone's **Outcome**, so it is not offered again.

4. **Confirm the version.** `version` under `[workspace.package]` in the
   root `Cargo.toml` is the release's number, and `just rules` shows that
   every crate takes it from there. Run `cargo check` so that
   `Cargo.lock` agrees.

5. **Close the changelog.** Set **Released** to today's date. Each entry
   starts with its crate. Delete the sections with nothing in them. A
   released changelog is changed again only to add a patch release below
   it.

6. **Close the milestone.** Fill in its **Outcome**: what shipped, what
   was deferred and where to, and the ideas not picked. Set **Status** to
   `Released <date>` and update its row in `planning/README.md`.

7. **Open the pull request** with the `finish-branch` skill, titled
   `chore: release <version>`.

8. **Tag it,** only when the developer asks, once the pull request has
   merged:

   ```sh
   git fetch origin
   git tag -a v<version> -m "<version> <name>" origin/main
   git push origin v<version>
   ```

9. **Start the next version.** On a branch `chore/start-<next>`, set the
   workspace version to the next release's number, run `cargo check`,
   and open a pull request of its own.
