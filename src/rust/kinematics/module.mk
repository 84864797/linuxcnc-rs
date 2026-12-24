# SPDX-License-Identifier: GPL-2.0-only
KINEMATICS_RUST = rust/kinematics/src/lib.rs rust/kinematics/src/math.rs \
    rust/kinematics/src/trt.rs rust/kinematics/src/corexy.rs \
    rust/kinematics/src/rotate.rs rust/kinematics/src/bridge5.rs \
    rust/kinematics/src/mapping.rs rust/kinematics/module.mk \
    rust/toolchain.sh ../rust-toolchain

objects/kinematics_rust.o: $(KINEMATICS_RUST)
	@mkdir -p $(dir $@)
	$(Q)unset MAKEFLAGS MFLAGS CARGO_MAKEFLAGS; . ./rust/toolchain.sh && \
	    rustc --edition=2021 --crate-type=lib --emit=obj -Cpanic=abort -Crelocation-model=pic -O $< -o $@

# Compile once. Only retain transforms referenced by each USPACE plugin.
# kins_util.c calls the mapping entry points, so every plugin that links it
# needs the common object as well.
KINEMATICS_PLUGINS := ../rtlib/xyzac-trt-kins.so ../rtlib/xyzbc-trt-kins.so \
    ../rtlib/corexykins.so ../rtlib/rotatekins.so ../rtlib/5axiskins.so \
    ../rtlib/trivkins.so ../rtlib/genhexkins.so ../rtlib/genserkins.so \
    ../rtlib/scarakins.so ../rtlib/pumakins.so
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

# trivkins and the shared coordinate/joint mapping. compare_trivkins links the
# old and new trivkins.so into one process; kins_util_test checks the C
# wrappers directly against the built kins_util.o and kinematics_rust.o.
.PHONY: check-mapping
check-mapping: ../rtlib/trivkins.so objects/rtemc/kinematics/kins_util.o
	@test -n "$(KINS_REFERENCE)" || { echo "Set KINS_REFERENCE to baseline rtlib directory"; exit 1; }
	$(CC) -DRTAPI $(EXTRA_CFLAGS) -UNDEBUG -rdynamic rust/kinematics/tests/compare_trivkins.c -ldl -lm -o objects/check-trivkins
	$(CC) -DRTAPI $(EXTRA_CFLAGS) -UNDEBUG -rdynamic rust/kinematics/tests/kins_util_test.c objects/rtemc/kinematics/kins_util.o objects/kinematics_rust.o -lm -o objects/check-kins-util
	@set -e; \
	for coords in XYZ xyz XyZ XZ XYZAC XYZBC XYZBCW ZYX ZXY XYYZ XXYZ XYZY XYYZZ XYZABCUVW - "X Y Z"; do \
	    objects/check-trivkins "$(KINS_REFERENCE)/trivkins.so" "../rtlib/trivkins.so" "$$coords" "1"; \
	done; \
	objects/check-trivkins "$(KINS_REFERENCE)/trivkins.so" "../rtlib/trivkins.so" "$$(printf 'x\tY z')" "1"; \
	for kinstype in - b B f F i I 1 9; do \
	    objects/check-trivkins "$(KINS_REFERENCE)/trivkins.so" "../rtlib/trivkins.so" "-" "$$kinstype"; \
	done; \
	for t in uninit basic reinit error-state \
	    err-bad-char err-trailing-space err-spaces err-empty err-too-long \
	    err-max-zero err-max-high err-max-negative err-too-many err-overflow \
	    err-null dup-disallowed dup-case identity identity-spaces identity-setup-fails; do \
	    objects/check-kins-util "$$t"; \
	done
