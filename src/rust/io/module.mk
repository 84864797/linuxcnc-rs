# SPDX-License-Identifier: GPL-2.0-only
# iocontrol / iocontrolv2 state machine.
IO_RUST_SRC := $(wildcard rust/io/src/*.rs)

objects/io_rust.o: $(IO_RUST_SRC) rust/io/module.mk rust/toolchain.sh ../rust-toolchain
	@mkdir -p $(dir $@)
	$(Q)unset MAKEFLAGS MFLAGS CARGO_MAKEFLAGS; . ./rust/toolchain.sh && \
	    rustc --edition=2021 --crate-type=lib --emit=obj -Cpanic=abort \
	        -Crelocation-model=pic -O rust/io/src/lib.rs -o $@

../bin/io: objects/io_rust.o
../bin/iov2: objects/io_rust.o

# State-machine differential test (reads, prepare/change handshake, abort
# handshake, load_tool, reload_tool_number, init) against a baseline source
# tree. Set IO_REFERENCE_SRC to a checkout/directory of the base source.
.PHONY: check-io
check-io: ../bin/io ../bin/iov2
	@test -n "$(IO_REFERENCE_SRC)" || { echo "Set IO_REFERENCE_SRC to a baseline source tree"; exit 1; }
	@CXX="$(CXX)" CXXFLAGS="$(CXXFLAGS)" IO_REFERENCE_SRC="$(IO_REFERENCE_SRC)" sh rust/io/tests/run_compare.sh
