#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# Redirect calls before partial linking resolves them to the stock definitions.
set -eu
output=$1
shift
names="tcFindBlendTolerance
arcPoint arcTangent findSpiralArcLengthFit pmCircleAngleFromProgress pmCirclePoint"
for name in $names; do
    set -- "--wrap=$name" "$@"
done
ld -r -o "$output" "$@"
refs=$(nm -u "$output")
for name in $names; do
    echo "$refs" | grep -q " U __wrap_${name}$" || {
        echo "Missing Rust planner call site: $name" >&2
        exit 1
    }
done
for name in planner_io_clear planner_io_set_digital planner_io_set_analog planner_io_emit \
    planner_run_cycle planner_tap_layout planner_enqueue_live \
    planner_clear_live planner_init_live planner_pause_live planner_abort_live \
    planner_set_direction_live planner_set_termination_live planner_set_spindle_sync_live \
    planner_pose planner_circle_length; do
    echo "$refs" | grep -q " U ${name}$" || {
        echo "Missing Rust planner call site: $name" >&2
        exit 1
    }
done
