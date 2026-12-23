#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# From src/: exercise the actual pair of modules before loading either into HAL.
set -eu
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
for variant in c rust; do
    module=$1
    shift
    dir=$(dirname "$module")
    nm -D --defined-only "$module" > "$work/$variant.symbols"
    awk '{print $3}' "$work/$variant.symbols" | sort > "$work/$variant.exports"
    "${CC:-gcc}" -O2 -ffp-contract=off -DUSPACE -DRTAPI -D_GNU_SOURCE -Drealtime -D__MODULE__ \
        -DSIM -Iemc/tp -Iemc/motion -Iemc/nml_intf -Iemc/kinematics -Ilibnml/posemath \
        -Irtapi -Ihal "$(dirname "$0")/trace.c" -L"$dir" "-l:$(basename "$module")" \
        -lm -o "$work/$variant"
    echo "Tracing $variant queue and blend calculations"
    LD_LIBRARY_PATH="$dir" "$work/$variant" > "$work/$variant.trace"
done
diff -u "$work/c.exports" "$work/rust.exports"
cmp "$work/c.trace" "$work/rust.trace"
echo "PASS - tpmod C/Rust queue and blend traces matched ($(wc -l < "$work/c.trace") records)"
