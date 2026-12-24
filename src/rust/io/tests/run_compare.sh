#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# State-machine differential test for io/ioV2.
# Run from a configured build's src directory with make (check-io), which
# provides CXXFLAGS/CXX. IO_REFERENCE_SRC must be a baseline source tree
# containing emc/iotask/ioControl.cc and emc/iotask/ioControl_v2.cc.
set -eu
: "${IO_REFERENCE_SRC:?set IO_REFERENCE_SRC to a baseline source tree}"
CXX="${CXX:-g++}"
W=rust/io/tests/diag_io.cc
BASE=objects/io-baseline

mkdir -p "$BASE"
for v in 1 2; do
    if [ "$v" = 1 ]; then
        define=IO_BASELINE_V1
        ref="$IO_REFERENCE_SRC/emc/iotask/ioControl.cc"
    else
        define=IO_BASELINE_V2
        ref="$IO_REFERENCE_SRC/emc/iotask/ioControl_v2.cc"
    fi
    test -f "$ref" || { echo "missing baseline $ref" >&2; exit 1; }
    # shellcheck disable=SC2086
    $CXX $CXXFLAGS -Iemc/iotask -O1 -w -ffunction-sections -fdata-sections \
        -DBASELINE -DVERSION=$v -D$define="\"$ref\"" \
        -o objects/diag-base-v$v "$W" \
        ../lib/libtooldata.so.0 ../lib/libnml.so.0 \
        ../lib/liblinuxcnchal.so.0 ../lib/liblinuxcncini.so.0 \
        ../lib/liblinuxcnc.a -Wl,--gc-sections -lpthread -lrt -ldl -lm
    # shellcheck disable=SC2086
    $CXX $CXXFLAGS -Iemc/iotask -O1 -w -DVERSION=$v \
        -o objects/diag-new-v$v "$W" \
        objects/io_rust.o objects/emc/iotask/io_rust_bridge.o \
        ../lib/libtooldata.so.0 -lpthread -lrt -ldl -lm
done

LD_LIBRARY_PATH="../lib" sh -eu -c '
for v in 1 2; do
    for mode in 0 1; do
        ./objects/diag-base-v$v $mode > objects/diag-base-v$v-$mode.txt
        ./objects/diag-new-v$v $mode > objects/diag-new-v$v-$mode.txt
        cmp objects/diag-base-v$v-$mode.txt objects/diag-new-v$v-$mode.txt
        echo "io v$v random=$mode: identical ($(wc -l < objects/diag-new-v$v-$mode.txt) lines)"
    done
done
'
