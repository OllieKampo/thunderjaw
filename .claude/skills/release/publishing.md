# Publish a release

This is step 8 of the `release` skill. The release's pull request has
merged, `main` is green, and the developer has asked for it. A version on
crates.io can never be replaced, and hardly ever deleted.

**The developer publishes, from their own computer.** crates.io lets CI
publish a crate only after a person has published it once, and 0.2.0 sets
that up. Give the developer the commands and wait. Never ask for the token,
and never let one into a session, a file or a message.

1. **Pack it.** From the merged commit, with nothing uncommitted:

   ```sh
   git fetch origin
   git switch --detach origin/main
   just package
   cargo package --workspace --list
   ```

   Read the list. Each crate has its README and both licences, and holds
   nothing that is private or that users have no use for.

2. **Sign in, before the first release.** The developer signs in to
   [crates.io](https://crates.io) with GitHub, confirms an email address
   under *Account Settings*, and makes a token under *API Tokens*: scopes
   `publish-new` and `publish-update`, crates `thunderjaw*`, and the
   shortest time until it expires. `cargo login` asks for it.

3. **Publish it,** from the same commit:

   ```sh
   cargo publish --workspace --locked
   ```

   Cargo starts with `thunderjaw-core` and waits until crates.io has it.

4. **If it stops half way,** what is up stays up. Publish each crate that is
   missing with `cargo publish -p <crate> --locked`. If that takes a change
   to a crate, the version is spent: release the next patch version of
   them all.

5. **Look at it as a user would.** In a folder outside the repository, run
   `cargo new`, then `cargo add thunderjaw`, and run the example of its
   README. Open each crate's page on crates.io and on docs.rs, which takes
   some minutes to build, and follow the links.

6. **Tag the commit that was published:**

   ```sh
   git tag -a v<version> -m "<version> <name>" <commit>
   git push origin v<version>
   ```

7. **Sign out.** `cargo logout`, and the developer revokes the token on
   crates.io.

If a release turns out broken, the developer yanks it with
`cargo yank --version <version> <crate>`. New programs then no longer get it, and
those that have it still build. Mend it on a branch, and release the next
patch version of every crate, with an entry below the release's in its
changelog. A yank hides nothing: a secret that was published has to be
revoked.
