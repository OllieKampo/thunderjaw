# One entry point for every check. Run `just` to list the recipes.
# Needs: Rust (rustup, which reads rust-toolchain.toml), uv and just.

set windows-shell := ["powershell.exe", "-NoLogo", "-NoProfile", "-Command"]

# rustdoc fails on a warning, such as a broken link between items.
export RUSTDOCFLAGS := "-D warnings"

# A script that leaves out the encoding of what it reads works here and fails on
# Windows, so that is an error everywhere.
python := "uv run --no-project python -X warn_default_encoding -W error::EncodingWarning"

# List the recipes.
default:
    @just --list

# Everything CI checks but `check-app`, `oldest`, `wasm` and `package`, in the
# order that fails fastest.
check: rules test-tools fmt-check lint test docs targets

# Format the Rust in place.
fmt:
    cargo fmt --all

# Fail if anything is not formatted.
fmt-check:
    cargo fmt --all --check

# Lint every crate, with every feature and its tests, examples and benchmarks.
# The app's window needs a web view to be built, so `check-app` has it.
lint:
    cargo clippy --workspace --exclude thunderjaw-app --all-targets --all-features -- -D warnings

# Run the tests: `just test`, `just test core` or `just test umbrella`. It goes
# on after one that fails, for a run that differs leaves its log in a later one.
test crate="":
    cargo test {{ if crate == "" { "--workspace --exclude thunderjaw-app" } else if crate == "umbrella" { "-p thunderjaw" } else { "-p thunderjaw-" + crate } }} --all-features --no-fail-fast

# Time the hot paths: `just bench`, `just bench sim`, or those with a word in
# their names, `just bench sim "in the open"`. Each is compared with its last run.
bench crate="" name="":
    cargo bench {{ if crate == "" { "--workspace --exclude thunderjaw-app" } else { "-p thunderjaw-" + crate } }} --all-features --bench "*" -- "{{ name }}"

# Play a scenario without a window, `just run scenarios/route.toml`, and say
# whether it passed. `just run --help` lists what else it can do.
[no-exit-message]
run *words:
    @cargo run --quiet --release -p thunderjaw-sim --bin thunderjaw-run -- {{ words }}

# Run the tests on the oldest Rust version the crates support. It builds
# everything again, so `check` leaves it out and CI gives it a job.
oldest:
    {{ python }} tools/oldest.py

# Run the tests in WebAssembly, as in a browser, where a run must be the same.
# It needs Node, so `check` leaves it out and CI gives it a job.
wasm:
    {{ python }} tools/wasm.py

# Pack every published crate as crates.io would get it, then build and test
# each from its package. It publishes nothing. It needs the network and a
# checkout with nothing uncommitted, so `check` leaves it out and CI gives it
# a job.
package:
    {{ python }} tools/package.py

# Build the app and open its window, which lists what it can open: `just app`.
# `just app scenarios/route.toml` plays that. It says if anything is missing.
app file="":
    {{ python }} tools/app.py run {{ if file == "" { "" } else { quote(file) } }}

# Check the app. It needs Node and a web view, so `check` leaves it out.
check-app:
    {{ python }} tools/app.py check

# Say what a release would put on crates.io, and what would stop it. It
# uploads nothing, and needs what `package` needs.
publishable:
    {{ python }} tools/publish.py

# Build the API docs, which fails on a warning.
docs:
    cargo doc --workspace --exclude thunderjaw-app --no-deps --all-features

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
