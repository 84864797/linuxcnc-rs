# SPDX-License-Identifier: GPL-2.0-only
# Task execution state machine (milltask).
TASK_RUST_SRC := $(wildcard rust/task/src/*.rs)

objects/task_rust.o: $(TASK_RUST_SRC) rust/task/module.mk rust/toolchain.sh ../rust-toolchain
	@mkdir -p $(dir $@)
	$(Q)unset MAKEFLAGS MFLAGS CARGO_MAKEFLAGS; . ./rust/toolchain.sh && \
	    rustc --edition=2021 --crate-type=lib --emit=obj -Cpanic=abort \
	        -Crelocation-model=pic -O rust/task/src/lib.rs -o $@

../bin/milltask: objects/task_rust.o

# Differential test for the migrated task execution parts (P2-04 A).
.PHONY: check-task
check-task: ../bin/milltask
	@test -n "$(TASK_REFERENCE_SRC)" || { echo "Set TASK_REFERENCE_SRC to a baseline source tree"; exit 1; }
	@CXX="$(CXX)" CXXFLAGS="$(CXXFLAGS)" TASK_REFERENCE_SRC="$(TASK_REFERENCE_SRC)" sh rust/task/tests/run_compare.sh
