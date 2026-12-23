# SPDX-License-Identifier: GPL-2.0-only
objects/homemod_rust.o: rust/homing/src/lib.rs rust/homing/module.mk rust/toolchain.sh ../rust-toolchain
	@mkdir -p $(dir $@)
	$(Q)unset MAKEFLAGS MFLAGS CARGO_MAKEFLAGS; . ./rust/toolchain.sh && \
	    rustc --edition=2021 --crate-type=lib --emit=obj -Cpanic=abort -Crelocation-model=pic -O $< -o $@

../rtlib/homemod.so: objects/homemod_rust.o
