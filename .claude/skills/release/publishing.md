# Publish a release

This is step 8 of the `release` skill. The release's pull request has
merged, and the developer has asked for it. A version on crates.io can
never be replaced, and hardly ever deleted.

CI publishes, with the workflow `.github/workflows/publish.yml`. It packs
and tests the crates, waits for the developer's approval, uploads those
same files and tags the commit. No token is stored.

**Only the developer approves.** GitHub takes what a session does for the
developer's own doing, so a session never approves a run, and never asks
for a token or lets one into a file or a message.

1. **Look.** On an up-to-date `main`, `just publishable` says what would
   go up and what stops it. Each crate's `cargo package --list -p <crate>`
   holds its README and both licences, and nothing private.

2. **Rehearse,** if the workflow or the crates have changed since the last
   release. Start **Publish** on `main` without the upload:

   ```sh
   gh api repos/{owner}/{repo}/actions/workflows/publish.yml/dispatches \
     -f ref=main -f 'inputs[upload]=false'
   ```

3. **Publish.** Start it with `true`. Give the developer the link to the
   run: its page lists the files, and **Review deployments** approves.

4. **If it stops half way,** what is up stays up. Mend the cause and run
   the failed jobs again: they upload only what is missing. If that takes
   a change to a crate, the version is spent. Release the next patch
   version of them all.

5. **Look at it as a user would.** In a folder outside the repository, run
   `cargo new`, then `cargo add thunderjaw`, and run the example of its
   README. Open each crate's page on crates.io and on docs.rs, which takes
   some minutes to build, and follow the links.

If a release turns out broken, the developer yanks it with
`cargo yank --version <version> <crate>`: new programs no longer get it, and
those that have it still build. Release the next patch version of every
crate, with an entry below the release's in its changelog. A yank hides
nothing: a secret that was published has to be revoked.

## Set up once, by the developer

- **GitHub,** *Settings*, *Environments*: `crates-io`, with the developer
  as required reviewer, *Prevent self-review* off, and `main` as the only
  branch.
- **crates.io,** each crate's *Settings*, *Trusted Publishing*: this
  repository, `publish.yml`, `crates-io`. A rehearsal passes when one
  crate has it, so look at each. After the first upload from CI, turn on
  *Require trusted publishing for all new versions*.

## By hand

For a crate's first version, or when CI cannot. The developer turns off
*Require trusted publishing*, and makes a token on crates.io that expires
soon, with the scopes `publish-new` and `publish-update`. Then, on their
own computer and the commit that CI passed on: `cargo login`,
`cargo publish -p <crate> --locked` for each crate after those it uses,
and `cargo logout`. They revoke the token, and push the tag that
`git tag -a v<version> -m "<version> <name>" <commit>` makes.
