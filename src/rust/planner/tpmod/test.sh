#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# Standalone USPACE simulation only. Never install modules or start HAL.
set -eu
cd "$(dirname "$0")/../../.."
export LC_ALL=C
. ./rust/toolchain.sh
[ "$(cat ../VERSION)" = 2.9.10 ] || { echo "Expected LinuxCNC 2.9.10 sources" >&2; exit 1; }
echo "LinuxCNC $(cat ../VERSION) - $(rustc --version)"
sim=rust/planner/tpmod
out="${CARGO_TARGET_DIR:-$PWD/target}/tpmod-sim"
mkdir -p "$out"
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
cc=${CC:-gcc}
set -- -O2 -ffp-contract=off -fPIC -DUSPACE -DRTAPI -D_GNU_SOURCE -Drealtime \
    -D__MODULE__ -DSIM -Iemc/tp -Iemc/motion -Iemc/nml_intf -Iemc/kinematics \
    -Ilibnml/posemath -Irtapi -Ihal
ref=${LINUXCNC_REFERENCE_SRC:?Set to the reference LinuxCNC src directory}
for src in tpmod tc tp tcq; do
    "$cc" "$@" -c "$ref/emc/tp/$src.c" -o "$work/$src.o"
done
for src in emc/tp/spherical_arc.c \
    emc/tp/blendmath.c emc/nml_intf/emcpose.c libnml/posemath/_posemath.c \
    libnml/posemath/sincos.c; do
    "$cc" "$@" -c "$src" -o "$work/$(basename "$src" .c).o"
done
ld -r "$work/spherical_arc.o" "$work/emcpose.o" "$work/_posemath.o" \
    "$work/sincos.o" -o "$work/common.o"
ld -r "$work/tp.o" "$work/tc.o" "$work/blendmath.o" -o "$work/stock.o"
"$cc" "$@" -c emc/tp/tpmod.c -o "$work/tpmod_rust.o"
"$cc" "$@" -c emc/tp/tp.c -o "$work/tp_rust.o"
"$cc" "$@" -c emc/tp/tc.c -o "$work/tc_rust.o"
sh "$sim/wrap-blends.sh" "$work/calls.o" "$work/tp_rust.o" "$work/tc_rust.o" "$work/blendmath.o"
# Same export records as LinuxCNC's USPACE module linker.
objdump -w -j .rtapi_export -t "$work/tpmod.o" "$work/common.o" "$work/stock.o" > "$work/symbols"
awk 'BEGIN {print "{ global:"} /rtapi_exported_/ {print substr($6,16) ";"} END {print "local: *; };"}' \
    "$work/symbols" > "$work/exports.ver"
ld -r "$work/tpmod.o" "$work/stock.o" "$work/tcq.o" -o "$work/c.o"
"$cc" "$@" -DTPMOD_RUST_BLEND -c rust/planner/blend_adapter.c -o "$work/blend.o"
"$cc" "$@" -c rust/planner/queue_adapter.c -o "$work/adapter.o"
sh "$sim/build-core.sh" "$work/core.o"
ld -r "$work/tpmod_rust.o" "$work/calls.o" "$work/blend.o" "$work/adapter.o" "$work/core.o" -o "$work/rust.o"
for variant in c rust; do
    dir="$work/$variant"
    mkdir "$dir"
    "$cc" -shared -Bsymbolic -Wl,--version-script,"$work/exports.ver" \
        "$work/common.o" "$work/$variant.o" -lm -o "$dir/tpmod.so"
done
sh "$sim/compare-modules.sh" "$work/c/tpmod.so" "$work/rust/tpmod.so"
for variant in c rust; do
    mkdir -p "$out/$variant"
    cp "$work/$variant/tpmod.so" "$out/$variant/"
done
echo "Modules in $out"
