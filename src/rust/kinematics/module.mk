# SPDX-License-Identifier: GPL-2.0-only
objects/trt_rust.o: rust/kinematics/src/lib.rs rust/kinematics/src/trt.rs rust/kinematics/src/math.rs rust/kinematics/module.mk rust/toolchain.sh ../rust-toolchain
	@mkdir -p $(dir $@)
	$(Q)unset MAKEFLAGS MFLAGS CARGO_MAKEFLAGS; . ./rust/toolchain.sh && \
	    rustc --edition=2021 --crate-type=lib --emit=obj -Cpanic=abort -Crelocation-model=pic -O $< -o $@

../rtlib/xyzac-trt-kins.so ../rtlib/xyzbc-trt-kins.so: objects/trt_rust.o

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
