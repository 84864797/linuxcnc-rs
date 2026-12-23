# SPDX-License-Identifier: GPL-2.0-only
# Use the regular USPACE linker and export rules for the Rust planner.
RUST_PLANNER_DIR ?= rust/planner
rust_planner_sources := $(shell find "$(RUST_PLANNER_DIR)/src" -name '*.rs')

.PHONY: rust-planner
rust-planner: ../rtlib/tpmod_rust.so

../rtlib/tpmod_rust.so: $(call TORTOBJS,tpmod_rust.o) objects/tpmod_rust_core.o

objects/tpmod_rust_core.o: $(rust_planner_sources) $(RUST_PLANNER_DIR)/tpmod/build-core.sh \
    rust/planner/tpmod/module.mk $(RUST_PLANNER_DIR)/../toolchain.sh ../rust-toolchain
	@mkdir -p $(dir $@)
	$(Q)unset MAKEFLAGS MFLAGS CARGO_MAKEFLAGS; . "$(RUST_PLANNER_DIR)/../toolchain.sh" && sh "$(RUST_PLANNER_DIR)/tpmod/build-core.sh" $@
