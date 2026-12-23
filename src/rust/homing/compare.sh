#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
set -eu
cd "$(dirname "$0")/../.."
. ./rust/toolchain.sh
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
ref=${LINUXCNC_REFERENCE_SRC:?Set to the reference LinuxCNC src directory}
set -- -O2 -DUSPACE -DRTAPI -D_GNU_SOURCE -Drealtime -D__MODULE__ -DSIM \
    -Iemc/tp -Iemc/motion -Iemc/nml_intf -Iemc/kinematics -Ilibnml/posemath -Irtapi -Ihal
rustc --edition=2021 --crate-type lib --emit=obj -Cpanic=abort -O rust/homing/src/lib.rs -o "$work/home.o"
"${CC:-gcc}" "$@" rust/homing/trace.c "$ref/emc/motion/homing.c" -lm -o "$work/old"
"${CC:-gcc}" "$@" rust/homing/trace.c emc/motion/homing.c "$work/home.o" -lm -o "$work/new"
for scenario in $(seq 0 14); do
    "$work/old" "$scenario" > "$work/before"
    "$work/new" "$scenario" > "$work/after"
    cmp "$work/before" "$work/after" || { echo "Homing scenario $scenario failed"; exit 1; }
done
echo 'PASS - 15 homing scenarios, 620 cycles each'
