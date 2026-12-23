# SPDX-License-Identifier: GPL-2.0-only
# Use the regular USPACE linker and export rules for the optional Rust planner.
RUST_PLANNER_DIR ?= rust/planner
rust_planner_stock := $(filter-out emc/tp/tcq.o emc/tp/tp.o emc/tp/tc.o emc/tp/tpmod.o emc/tp/blendmath.o,$(tpmod-objs))
rust_planner_sources := $(shell find "$(RUST_PLANNER_DIR)/src" -name '*.rs')

.PHONY: rust-planner
rust-planner: ../rtlib/tpmod_rust.so

../rtlib/tpmod_rust.so: $(addprefix objects/rt,$(rust_planner_stock)) \
    objects/tpmod_rust_calls.o objects/tpmod_rust_entry.o objects/tpmod_rust_core.o \
    objects/tpmod_rust_queue_adapter.o objects/tpmod_rust_blend_adapter.o

# Stock objects retain the generated dependency files for the shared headers.
objects/tpmod_rust_tp.o objects/tpmod_rust_tc.o: objects/tpmod_rust_%.o: emc/tp/%.c objects/rtemc/tp/%.o
	$(Q)$(CC) -c $(OPT) $(DEBUG) $(EXTRA_DEBUG) -DRTAPI $(EXTRA_CFLAGS) -DTPMOD_RUST_PROFILE $< -o $@

objects/tpmod_rust_entry.o: emc/tp/tpmod.c objects/rtemc/tp/tpmod.o
	$(Q)$(CC) -c $(OPT) $(DEBUG) $(EXTRA_DEBUG) -DRTAPI $(EXTRA_CFLAGS) -DTPMOD_RUST_PROFILE $< -o $@

objects/tpmod_rust_calls.o: objects/tpmod_rust_tp.o objects/tpmod_rust_tc.o \
    objects/rtemc/tp/blendmath.o $(RUST_PLANNER_DIR)/tpmod/wrap-blends.sh
	$(Q)sh "$(RUST_PLANNER_DIR)/tpmod/wrap-blends.sh" $@ $(filter %.o,$^)

objects/tpmod_rust_core.o: $(rust_planner_sources) $(RUST_PLANNER_DIR)/tpmod/build-core.sh \
    rust/planner/tpmod/module.mk $(RUST_PLANNER_DIR)/../toolchain.sh ../rust-toolchain
	@mkdir -p $(dir $@)
	$(Q)unset MAKEFLAGS MFLAGS CARGO_MAKEFLAGS; . "$(RUST_PLANNER_DIR)/../toolchain.sh" && sh "$(RUST_PLANNER_DIR)/tpmod/build-core.sh" $@

objects/tpmod_rust_queue_adapter.o objects/tpmod_rust_blend_adapter.o: objects/tpmod_rust_%_adapter.o: \
    $(RUST_PLANNER_DIR)/%_adapter.c $(RUST_PLANNER_DIR)/blend_adapter.h objects/rtemc/tp/tp.o
	$(Q)$(CC) -c -DRTAPI $(EXTRA_CFLAGS) -DTPMOD_RUST_BLEND $< -o $@
