# SPDX-License-Identifier: GPL-2.0-only
# Source from the repository root or src/ in non-interactive shells.
if [ -f rust-toolchain ]; then
    version=$(cat rust-toolchain)
else
    version=$(cat ../rust-toolchain)
fi
if [ -x "${CARGO_HOME:-$HOME/.cargo}/bin/rustup" ]; then
    export PATH="${CARGO_HOME:-$HOME/.cargo}/bin:$PATH"
fi
if command -v rustup >/dev/null; then
    # Resolve an installed toolchain without triggering downloads in offline tests.
    compiler=$(rustup which --toolchain "$version" rustc) || {
        echo "Run: rustup toolchain install $version --profile minimal" >&2
        exit 1
    }
    export PATH="${compiler%/*}:$PATH"
fi
for tool in rustc cargo; do
    case "$("$tool" --version)" in
        "$tool $version "*) ;;
        *) echo "Expected $tool $version. Run: rustup toolchain install $version --profile minimal" >&2
           exit 1 ;;
    esac
done
export RUSTC="$(command -v rustc)"
