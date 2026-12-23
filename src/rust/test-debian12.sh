#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# Offline only. No HAL, system installation or hardware access.
set -eu
cd "$(dirname "$0")/../.."
. ./src/rust/toolchain.sh
for tool in python3 gcc ar; do
    command -v "$tool" >/dev/null || {
        echo "Missing $tool. Install build-essential python3." >&2
        exit 1
    }
done
if command -v git >/dev/null && git rev-parse --verify HEAD >/dev/null 2>&1; then
    git rev-parse HEAD
fi
rustc --version
cargo --version
python3 --version
gcc -dumpfullversion
export LC_ALL=C.UTF-8
export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-$PWD/src/target}"
mkdir -p "$CARGO_TARGET_DIR"
cargo test --locked --offline --manifest-path src/Cargo.toml
python3 src/rust/motion/compare.py
archive="$CARGO_TARGET_DIR/liblinuxcnc_planner_sim.a"
python3 src/rust/planner/compare.py --archive "$archive"
echo "PASS - offline motion and planner tests. Simulation archive: $archive"
