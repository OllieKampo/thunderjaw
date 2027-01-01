# One entry point for every check. Run `just` to list the recipes.
# Needs: Rust (rustup, which reads rust-toolchain.toml), uv and just.

set windows-shell := ["powershell.exe", "-NoLogo", "-NoProfile", "-Command"]

# rustdoc fails on a warning, such as a broken link between items.
export RUSTDOCFLAGS := "-D warnings"

python := "uv run --no-project python"

# List the recipes.
default:
    @just --list

# Everything CI checks but `oldest` and `package`, in the order that fails
# fastest.
check: rules test-tools fmt-check lint test docs targets

# Format the Rust in place.
fmt:
    cargo fmt --all

# Fail if anything is not formatted.
fmt-check:
    cargo fmt --all --check

# Lint every crate, with every feature and its tests, examples and benchmarks.
lint:
    cargo clippy --workspace --all-targets --all-features -- -D warnings

# Run the tests: `just test`, `just test core` or `just test umbrella`.
test crate="":
    cargo test {{ if crate == "" { "--workspace" } else if crate == "umbrella" { "-p thunderjaw" } else { "-p thunderjaw-" + crate } }} --all-features

# Time the hot paths: `just bench`, `just bench sim`, or those with a word in
# their names, `just bench sim "in the open"`. Each is compared with its last run.
bench crate="" name="":
    cargo bench {{ if crate == "" { "--workspace" } else { "-p thunderjaw-" + crate } }} --all-features --bench "*" -- "{{ name }}"

# Run the tests on the oldest Rust version the crates support. It builds
# everything again, so `check` leaves it out and CI gives it a job.
oldest:
    {{ python }} tools/oldest.py

# Pack every published crate as crates.io would get it, then build and test
# each from its package. It publishes nothing. It needs the network and a
# checkout with nothing uncommitted, so `check` leaves it out and CI gives it
# a job.
package:
    {{ python }} tools/package.py

# Say what a release would put on crates.io, and what would stop it. It
# uploads nothing, and needs what `package` needs.
publishable:
    {{ python }} tools/publish.py

# Build the API docs, which fails on a warning.
docs:
    cargo doc --workspace --no-deps --all-features

# Build for a Cortex-M4F without the standard library, and for the browser.
targets:
    cargo build -p thunderjaw-core --no-default-features --target thumbv7em-none-eabihf
    cargo build -p thunderjaw-core --no-default-features --features serde --target thumbv7em-none-eabihf
    cargo build -p thunderjaw --no-default-features --target thumbv7em-none-eabihf
    cargo build -p thunderjaw --target wasm32-unknown-unknown
    cargo build -p thunderjaw-sim --target wasm32-unknown-unknown

# Check the repository's own rules: word limits, records, crates, links.
rules:
    {{ python }} tools/rules.py

# Test the scripts in tools/.
test-tools:
    {{ python }} -m unittest discover --start-directory tools/tests

# Say where the work stands: branch, plan, open milestones.
@status:
    {{ python }} tools/status.py

# Claude Code's Stop hook (.claude/settings.json). Not for use by hand.
@stop-hook:
    {{ python }} tools/status.py --stop-hook
