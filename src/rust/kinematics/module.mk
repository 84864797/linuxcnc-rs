# SPDX-License-Identifier: GPL-2.0-only
# A single Rust object is linked once into either switchkin module.
trt_rust_sources := $(wildcard rust/kinematics/src/*.rs)
objects/trt_kins_rust.o: $(trt_rust_sources) rust/kinematics/module.mk rust/kinematics/build-core.sh rust/toolchain.sh ../rust-toolchain
	@mkdir -p $(dir $@)
	$(Q)unset MAKEFLAGS MFLAGS CARGO_MAKEFLAGS; . ./rust/toolchain.sh && sh rust/kinematics/build-core.sh $@
