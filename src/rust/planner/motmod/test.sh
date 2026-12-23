#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# Run only in the private, unprivileged 2.9.10 USPACE build created by prepare.sh.
set -eu
rip=$(realpath "${1:?Pass the private SIM directory}")
cd "$(dirname "$0")/../../.."
. ./rust/toolchain.sh
sim=$PWD/rust/planner/motmod
case ${2:-motion} in
    motion|gcode) mode=${2:-motion} ;;
    *) echo "Usage: sh test.sh SIM_DIRECTORY [motion|gcode]" >&2; exit 1 ;;
esac
test "$(cat ../VERSION)" = 2.9.10
test "$(cat "$rip/VERSION")" = 2.9.10
test -f "$rip/.private-motmod-sim"
grep -q '^#define HAL_KEY *0x53494D72' "$rip/src/hal/hal_priv.h"
grep -Fxq "#define EMC2_RTLIB_DIR \"$rip/rtlib\"" "$rip/src/config.h"
test "$(id -u)" != 0 && test ! -u "$rip/bin/rtapi_app" || exit 1
test -r /proc/sysvipc/shm
grep -Fxq "#define EMC2_BIN_DIR \"$rip/bin\"" "$rip/src/config.h"
test ! -e "$rip/sim.sock"
if [ "$mode" = gcode ]; then
    test -x "$rip/bin/io" && test -x "$rip/bin/milltask" && test -f "$rip/lib/python/linuxcnc.so" || {
        echo "Build the private io, milltask and Python module first." >&2
        exit 1
    }
fi
exec 9>"$rip/.sim-lock"
flock -n 9 || exit 1
export LD_LIBRARY_PATH="$rip/lib"
export RTAPI_FIFO_PATH="$rip/sim.sock"
hal="$rip/bin/halcmd"
planner="$rip/rtlib/tpmod.so"
motion="$rip/rtlib/motmod.so"
if ps -e -o comm= | grep -Exq 'rtapi_app|linuxcnc|milltask|linuxcncsvr' ||
   grep -Eq '^ *(1212238898|1397312882|1397312883|139731289[1-5]) ' /proc/sysvipc/shm /proc/sysvipc/sem; then
    echo "Controller or shared memory in use. Refusing to start." >&2
    exit 1
fi
make -s -C "$rip/src" -f Makefile -f "$sim/queue.mk" \
    RUST_PLANNER_DIR="$PWD/rust/planner" RUST_MOTION_DIR="$PWD/rust/motion" \
    rust-planner ../rtlib/motmod.so ../rtlib/motmod_c.so
cd "$rip/src"
if [ "$mode" = gcode ]; then
    make -s ../rtlib/sim_encoder.so ../rtlib/encoder.so ../rtlib/limit2.so
fi
sh "$sim/../tpmod/compare-modules.sh" "$planner" "$rip/rtlib/tpmod_rust.so"
exports() {
    nm -D --defined-only "$1" | awk '{print $3}' | sort
}
test "$(exports "$motion")" = "$(exports "$rip/rtlib/motmod_c.so")"
gcc -O2 -DULAPI -DUSPACE -Iemc/tp -Iemc/motion -Iemc/nml_intf -Iemc/kinematics \
    -Ilibnml/posemath -Irtapi -Ihal "$sim/drive.c" -lm -o "$rip/drive"
test ! -e "$motion.original"
cleanup() {
    if [ -e "$RTAPI_FIFO_PATH" ]; then
        timeout 5 "$hal" stop || :
        timeout 5 "$hal" unload all || :
    fi
    if [ -f "$motion.original" ]; then
        mv -f "$motion.original" "$motion"
    fi
    rm -f "$motion.next" "$rip/loopback.hal"
}
trap cleanup EXIT
trap 'exit 1' HUP INT TERM
cp -p "$motion" "$motion.next"
mv -f "$motion.next" "$motion.original"
for variant in c rust; do
    echo "LinuxCNC 2.9.10 SIM with $variant planner, cubic interpolation and SimpleTp"
    load_planner=$planner
    if [ "$variant" = c ]; then
        cp -p "$rip/rtlib/motmod_c.so" "$motion.next"
    else
        load_planner="$rip/rtlib/tpmod_rust.so"
        cp -p "$motion.original" "$motion.next"
    fi
    mv -f "$motion.next" "$motion"
    for module in "$load_planner" "$motion"; do
        echo "Loading $(basename "$module") $(sha256sum "$module" | cut -c1-16)"
    done
    sed "s/^loadrt tpmod$/loadrt $(basename "$load_planner" .so)/"         "$sim/loopback.hal" > "$rip/loopback.hal"
    timeout 15 "$hal" -f "$rip/loopback.hal"
    if [ "$mode" = gcode ]; then
        python3 -I -u "$sim/gcode.py" "$rip"
    else
        "$rip/drive" "$hal"
    fi
    "$hal" stop
    "$hal" unload all
    for i in $(seq 1 50); do
        [ ! -e "$RTAPI_FIFO_PATH" ] && break
        sleep .1
    done
    test ! -e "$RTAPI_FIFO_PATH"
    if grep -Eq '^ *(139731288[23]|139731289[1-5]) ' /proc/sysvipc/shm /proc/sysvipc/sem; then
        echo "Private SIM resources remain after shutdown" >&2
        exit 1
    fi
done
echo "PASS - motmod $mode XYZ loopback with C and Rust planner, cubic interpolation and SimpleTp"
