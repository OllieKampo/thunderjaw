#!/bin/sh
# Writes the type stubs anew from the compiled module, and tests them against it. In CI a difference fails the build.
set -e
cd "$(dirname "$0")"
maturin develop --release
maturin generate-stubs --out target-stubs
cp target-stubs/thunderjaw/_core/*.pyi thunderjaw/_core/
stubtest thunderjaw --mypy-config-file mypy.ini --allowlist stubs.allow
