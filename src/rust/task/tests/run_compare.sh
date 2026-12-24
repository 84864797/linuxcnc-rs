#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# Differential test for P2-04 A (pre/post conditions, argvize, system cmd).
# Run from a configured build's src directory via `make check-task`.
set -eu
: "${TASK_REFERENCE_SRC:?set TASK_REFERENCE_SRC to a baseline source tree}"
CXX="${CXX:-g++}"
W=rust/task/tests/diag_task.cc
ref="$TASK_REFERENCE_SRC/emc/task/emctaskmain.cc"
test -f "$ref" || { echo "missing baseline $ref" >&2; exit 1; }
mkdir -p objects
python3 rust/task/tests/gen_bridge_stubs.py objects/diag_task_bridge_stubs.inc
LIBS="../lib/libtooldata.so.0 ../lib/libnml.so.0 ../lib/liblinuxcnchal.so.0 ../lib/liblinuxcncini.so.0 ../lib/liblinuxcnc.a ../lib/libposemath.so.0 ../lib/librs274.so.0 ../lib/libpyplugin.so.0"
# shellcheck disable=SC2086
$CXX $CXXFLAGS -Iemc/task -O1 -w -ffunction-sections -fdata-sections \
    -DBASELINE -DIO_BASELINE_TASK="\"$ref\"" \
    -o objects/diag-task-base "$W" $LIBS \
    -Wl,--gc-sections -lpthread -lrt -ldl -lm
# shellcheck disable=SC2086
$CXX $CXXFLAGS -Iemc/task -Iobjects -O1 -w -o objects/diag-task-new "$W" \
    objects/task_rust.o $LIBS -lpthread -lrt -ldl -lm
LD_LIBRARY_PATH="../lib" sh -eu -c '
./objects/diag-task-base > objects/diag-task-base.txt
./objects/diag-task-new > objects/diag-task-new.txt
cmp objects/diag-task-base.txt objects/diag-task-new.txt
echo "task A: identical ($(wc -l < objects/diag-task-new.txt) lines)"
'

# P2-04 B: mode/state determination
ctlref="$TASK_REFERENCE_SRC/emc/task/emctask.cc"
test -f "$ctlref" || { echo "missing baseline $ctlref" >&2; exit 1; }
# shellcheck disable=SC2086
$CXX $CXXFLAGS -Iemc/task -O1 -w -ffunction-sections -fdata-sections \
    -DBASELINE -DIO_BASELINE_TASK_CTL="\"$ctlref\"" \
    -o objects/diag-task-ctl-base rust/task/tests/diag_task_ctl.cc \
    ../lib/libnml.so.0 ../lib/liblinuxcnc.a ../lib/liblinuxcncini.so.0 \
    ../lib/liblinuxcnchal.so.0 ../lib/libtooldata.so.0 ../lib/libposemath.so.0 \
    -Wl,--gc-sections -lpthread -lrt -ldl -lm
# shellcheck disable=SC2086
$CXX $CXXFLAGS -Iemc/task -Iobjects -O1 -w -o objects/diag-task-ctl-new \
    rust/task/tests/diag_task_ctl.cc objects/task_rust.o \
    ../lib/libnml.so.0 ../lib/liblinuxcnc.a ../lib/liblinuxcncini.so.0 \
    ../lib/liblinuxcnchal.so.0 ../lib/libtooldata.so.0 ../lib/libposemath.so.0 \
    -lpthread -lrt -ldl -lm
LD_LIBRARY_PATH="../lib" sh -eu -c '
./objects/diag-task-ctl-base > objects/diag-task-ctl-base.txt
./objects/diag-task-ctl-new > objects/diag-task-ctl-new.txt
cmp objects/diag-task-ctl-base.txt objects/diag-task-ctl-new.txt
echo "task B determine: identical ($(wc -l < objects/diag-task-ctl-new.txt) lines)"
'

# P2-04 C/D: baseline emcTaskPlan/readahead/MDI functions
planref="$TASK_REFERENCE_SRC/emc/task/emctaskmain.cc"
test -f "$planref" || { echo "missing baseline $planref" >&2; exit 1; }
python3 rust/task/tests/extract_baseline_task.py "$planref" objects/baseline_task_funcs.inc
mkdir -p objects
LIBS="../lib/libnml.so.0 ../lib/liblinuxcnchal.so.0 ../lib/liblinuxcncini.so.0 ../lib/liblinuxcnc.a ../lib/libtooldata.so.0 ../lib/libposemath.so.0 ../lib/librs274.so.0 ../lib/libpyplugin.so.0"
# shellcheck disable=SC2086
$CXX $CXXFLAGS -Iemc/task -Iobjects -O1 -w -ffunction-sections -fdata-sections \
    -DBASELINE -o objects/diag-task-plan-base rust/task/tests/diag_task_plan.cc $LIBS \
    -Wl,--gc-sections -lpthread -lrt -ldl -lm
# shellcheck disable=SC2086
$CXX $CXXFLAGS -Iemc/task -Iobjects -O1 -w -o objects/diag-task-plan-new \
    rust/task/tests/diag_task_plan.cc objects/task_rust.o $LIBS \
    -lpthread -lrt -ldl -lm
LD_LIBRARY_PATH="../lib" sh -eu -c '
./objects/diag-task-plan-base > objects/diag-task-plan-base.txt 2>&1
./objects/diag-task-plan-new > objects/diag-task-plan-new.txt 2>&1
cmp objects/diag-task-plan-base.txt objects/diag-task-plan-new.txt
echo "task C/D plan: identical ($(wc -l < objects/diag-task-plan-new.txt) lines)"
'

# P2-04 E: baseline emcTaskIssueCommand vs Rust dispatch over shared stubs
python3 rust/task/tests/extract_baseline_task.py "$planref" objects/baseline_task_issue.inc issue
python3 rust/task/tests/gen_issue_stubs.py "$planref" objects/diag_task_issue_stubs.inc
# shellcheck disable=SC2086
$CXX $CXXFLAGS -Iemc/task -Iobjects -O1 -w -ffunction-sections -fdata-sections \
    -DBASELINE -o objects/diag-task-issue-base rust/task/tests/diag_task_issue.cc $LIBS \
    -Wl,--gc-sections -lpthread -lrt -ldl -lm
# shellcheck disable=SC2086
$CXX $CXXFLAGS -Iemc/task -Iobjects -O1 -w -o objects/diag-task-issue-new \
    rust/task/tests/diag_task_issue.cc objects/task_rust.o \
    objects/emc/task/task_rust_bridge.o $LIBS -lpthread -lrt -ldl -lm
LD_LIBRARY_PATH="../lib" sh -eu -c '
./objects/diag-task-issue-base > objects/diag-task-issue-base.txt 2>&1
./objects/diag-task-issue-new > objects/diag-task-issue-new.txt 2>&1
cmp objects/diag-task-issue-base.txt objects/diag-task-issue-new.txt
echo "task E issue: identical ($(wc -l < objects/diag-task-issue-new.txt) lines)"
'
