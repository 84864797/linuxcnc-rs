#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# Keep only the planner entry points used by the private LinuxCNC module.
set -eu
out=$1
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
rustc --edition=2021 --crate-type=lib --emit=obj -Cpanic=abort -Crelocation-model=pic \
    -O "$(dirname "$0")/../src/lib.rs" -o "$work/all.o"
# Other posemath exports in the offline crate must not collide with upstream C.
ld -r --gc-sections -u tcqCreate -u tcqDelete -u tcqInit -u tcqPopBack -u tcqPop \
    -u tcqRemove -u tcqBackStep -u tcqLen -u tcqFull \
    -u planner_put -u planner_item -u planner_last \
    -u planner_blend -u planner_consume -u planner_tolerance -u planner_trim \
    -u pmCartLineStretch -u pmCircleStretch -u pmCartLinePoint \
    -u planner_pose -u findSpiralArcLengthFit -u planner_circle_length -u planner_circle_angle -u planner_circle_point \
    -u planner_io_clear -u planner_io_set_digital -u planner_io_set_analog -u planner_io_emit \
    -u planner_run_cycle -u planner_tap_layout -u planner_enqueue_live \
    -u planner_clear_live -u planner_init_live -u planner_pause_live -u planner_abort_live \
    -u planner_set_direction_live -u planner_set_termination_live -u planner_set_spindle_sync_live \
    -u arcPoint -u arcTangent -u arcLength "$work/all.o" -o "$work/selected.o"
objcopy --redefine-sym pmCartLineStretch=__wrap_pmCartLineStretch \
    --redefine-sym pmCircleStretch=__wrap_pmCircleStretch \
    --redefine-sym pmCartLinePoint=__wrap_pmCartLinePoint \
    --redefine-sym findSpiralArcLengthFit=planner_spiral_fit \
    --redefine-sym arcPoint=__wrap_arcPoint \
    --redefine-sym arcTangent=__wrap_arcTangent \
    --redefine-sym arcLength=__wrap_arcLength "$work/selected.o" "$out"
