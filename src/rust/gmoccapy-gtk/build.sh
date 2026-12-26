#!/usr/bin/env bash
# Build the gtk-rs GMOCCAPY entry point (independent Cargo workspace).
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/../../.." && pwd)
export GMOCCAPY_ROOT="$root"
export PATH="$HOME/.cargo/bin:$PATH"
cargo build --locked --manifest-path "$here/Cargo.toml" --release --target-dir "$here/target"
echo "Run $here/target/release/gmoccapy-rs --check from the source root"
