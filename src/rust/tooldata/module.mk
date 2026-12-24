# SPDX-License-Identifier: GPL-2.0-only
# Tool table algorithms shared by the mmap and NML tooldata backends.
TOOLDATA_RUST_SRC := $(wildcard rust/tooldata/src/*.rs)

objects/tooldata_rust.o: $(TOOLDATA_RUST_SRC) rust/tooldata/module.mk \
    rust/toolchain.sh ../rust-toolchain
	@mkdir -p $(dir $@)
	$(Q)unset MAKEFLAGS MFLAGS CARGO_MAKEFLAGS; . ./rust/toolchain.sh && \
	    rustc --edition=2021 --crate-type=lib --emit=obj -Cpanic=abort \
	        -Crelocation-model=pic -O rust/tooldata/src/lib.rs -o $@

../lib/libtooldata.so.0: objects/tooldata_rust.o

# Offline comparison against a baseline libtooldata.so.0 directory. The same
# binary is run twice; LD_LIBRARY_PATH selects the baseline or the new library.
.PHONY: check-tooldata
check-tooldata: ../lib/libtooldata.so.0
	@test -n "$(TOOLDATA_REFERENCE)" || { echo "Set TOOLDATA_REFERENCE to baseline lib directory"; exit 1; }
	$(CXX) $(CXXFLAGS) -O1 -w -o objects/check-tooldata rust/tooldata/tests/compare.cc ../lib/libtooldata.so.0
	@set -e; \
	for mode in random nonrandom; do \
	    LD_LIBRARY_PATH="$(TOOLDATA_REFERENCE)" objects/check-tooldata $$mode > objects/check-tooldata-old-$$mode.txt; \
	    LD_LIBRARY_PATH="../lib" objects/check-tooldata $$mode > objects/check-tooldata-new-$$mode.txt; \
	    cmp objects/check-tooldata-old-$$mode.txt objects/check-tooldata-new-$$mode.txt; \
	    echo "tooldata $$mode: identical"; \
	done
