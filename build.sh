#!/bin/bash
# SPDX-License-Identifier: GPL-2.0-only
set -euo pipefail
cd "$(dirname "$0")"
case "${1:-build}" in
    deps)
        sudo apt-get update
        sudo apt-get install --no-install-recommends build-essential git ca-certificates curl \
            python3 dpkg-dev lsb-release fakeroot dh-python debhelper devscripts
        ./debian/configure no-docs
        sudo apt-get build-dep --no-install-recommends ./
        if [ -x "${CARGO_HOME:-$HOME/.cargo}/bin/rustup" ]; then
            export PATH="${CARGO_HOME:-$HOME/.cargo}/bin:$PATH"
        fi
        if command -v rustup >/dev/null; then
            rustup toolchain install "$(cat rust-toolchain)" --profile minimal
        else
            installer=$(mktemp)
            trap 'rm -f "$installer"' EXIT
            curl -fsSL https://sh.rustup.rs -o "$installer"
            sh "$installer" -y --no-modify-path --profile minimal --default-toolchain "$(cat rust-toolchain)"
        fi
        ;;
    build)
        exec bash packaging/linuxcnc-rs/package.sh
        ;;
    *)
        echo "Usage: $0 [deps|build]" >&2
        exit 2
        ;;
esac
