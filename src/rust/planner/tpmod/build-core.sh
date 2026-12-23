#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# Keep only the planner entry points used by the private LinuxCNC module.
set -eu
out=$1
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
rustc --edition=2021 --crate-type=lib --emit=obj -Cpanic=abort -Crelocation-model=pic \
    -O "$(dirname "$0")/../src/lib.rs" -o "$work/all.o"
ld -r --gc-sections -u tcqCreate -u tcqFull \
    -u planner_limits -u planner_position -u planner_set_id -u planner_moving \
    -u planner_io_clear -u planner_io_set_digital -u planner_io_set_analog -u planner_io_emit \
    -u planner_run_cycle -u planner_tap_layout -u planner_enqueue_live \
    -u planner_clear_live -u planner_init_live -u planner_pause_live -u planner_abort_live \
    -u planner_set_direction_live -u planner_set_termination_live -u planner_set_spindle_sync_live \
    "$work/all.o" -o "$out"
