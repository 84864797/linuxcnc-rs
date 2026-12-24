# SPDX-License-Identifier: GPL-2.0-only
KINEMATICS_RUST = rust/kinematics/src/lib.rs rust/kinematics/src/math.rs \
    rust/kinematics/src/trt.rs rust/kinematics/src/corexy.rs \
    rust/kinematics/src/rotate.rs rust/kinematics/src/bridge5.rs \
    rust/kinematics/module.mk rust/toolchain.sh ../rust-toolchain

objects/kinematics_rust.o: $(KINEMATICS_RUST)
	@mkdir -p $(dir $@)
	$(Q)unset MAKEFLAGS MFLAGS CARGO_MAKEFLAGS; . ./rust/toolchain.sh && \
	    rustc --edition=2021 --crate-type=lib --emit=obj -Cpanic=abort -Crelocation-model=pic -O $< -o $@

# Compile once. Only retain transforms referenced by each USPACE plugin.
KINEMATICS_PLUGINS := ../rtlib/xyzac-trt-kins.so ../rtlib/xyzbc-trt-kins.so \
    ../rtlib/corexykins.so ../rtlib/rotatekins.so ../rtlib/5axiskins.so
$(KINEMATICS_PLUGINS): objects/kinematics_rust.o
$(KINEMATICS_PLUGINS): private LDFLAGS += -Wl,--gc-sections
# Split the two C adapters so the linker can drop the unused tilt axis.
objects/rtemc/kinematics/trtfuncs.o: private EXTRA_CFLAGS += -ffunction-sections
objects/rtemc/kinematics/trtfuncs.o: rust/kinematics/module.mk

.PHONY: check-trt
check-trt: ../rtlib/xyzac-trt-kins.so ../rtlib/xyzbc-trt-kins.so
	@test -n "$(TRT_REFERENCE)" || { echo "Set TRT_REFERENCE to baseline rtlib directory"; exit 1; }
	$(CC) -DRTAPI $(EXTRA_CFLAGS) -UNDEBUG -rdynamic rust/kinematics/tests/compare.c -ldl -lm -o objects/check-trt
	@set -e; for tilt in a b; do \
	    module=xyz$$tilt'c-trt-kins.so'; \
	    for coords in xyz$$tilt'c' ZYXc$$tilt XXYZABCUVW; do \
	        objects/check-trt "$(TRT_REFERENCE)/$$module" "../rtlib/$$module" "$$coords"; \
	    done; \
	done

.PHONY: check-axes
check-axes: ../rtlib/corexykins.so ../rtlib/rotatekins.so
	@test -n "$(KINS_REFERENCE)" || { echo "Set KINS_REFERENCE to baseline rtlib directory"; exit 1; }
	$(CC) -DRTAPI $(EXTRA_CFLAGS) -UNDEBUG -rdynamic rust/kinematics/tests/compare_axes.c -ldl -lm -o objects/check-axes
	@set -e; for module in corexykins rotatekins; do \
	    objects/check-axes "$(KINS_REFERENCE)/$$module.so" "../rtlib/$$module.so"; \
	done

.PHONY: check-bridge5
check-bridge5: ../rtlib/5axiskins.so
	@test -n "$(KINS_REFERENCE)" || { echo "Set KINS_REFERENCE to baseline rtlib directory"; exit 1; }
	$(CC) -DRTAPI $(EXTRA_CFLAGS) -UNDEBUG -rdynamic rust/kinematics/tests/compare_bridge5.c -ldl -lm -o objects/check-bridge5
	@objects/check-bridge5 "../rtlib/5axiskins.so" --fail-pin
	@set -e; \
	objects/check-bridge5 "$(KINS_REFERENCE)/5axiskins.so" "../rtlib/5axiskins.so" xyzbcw ""; \
	objects/check-bridge5 "$(KINS_REFERENCE)/5axiskins.so" "../rtlib/5axiskins.so" ZYXBCW ""; \
	objects/check-bridge5 "$(KINS_REFERENCE)/5axiskins.so" "../rtlib/5axiskins.so" xyzbcwy ""; \
	objects/check-bridge5 "$(KINS_REFERENCE)/5axiskins.so" "../rtlib/5axiskins.so" xyzabcuvw ""; \
	objects/check-bridge5 "$(KINS_REFERENCE)/5axiskins.so" "../rtlib/5axiskins.so" xyzbcw "identityfirst"
