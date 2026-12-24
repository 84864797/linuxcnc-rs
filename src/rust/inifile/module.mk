# SPDX-License-Identifier: GPL-2.0-only
# INI scanner core for liblinuxcncini.
INIFILE_RUST_SRC := $(wildcard rust/inifile/src/*.rs)

objects/inifile_rust.o: $(INIFILE_RUST_SRC) rust/inifile/module.mk \
    rust/toolchain.sh ../rust-toolchain
	@mkdir -p $(dir $@)
	$(Q)unset MAKEFLAGS MFLAGS CARGO_MAKEFLAGS; . ./rust/toolchain.sh && \
	    rustc --edition=2021 --crate-type=lib --emit=obj -Cpanic=abort \
	        -Crelocation-model=pic -O rust/inifile/src/lib.rs -o $@

../lib/liblinuxcncini.so.0: objects/inifile_rust.o

# Offline comparison against a baseline liblinuxcncini.so.0 directory.
.PHONY: check-inifile
check-inifile: ../lib/liblinuxcncini.so.0
	@test -n "$(INIFILE_REFERENCE)" || { echo "Set INIFILE_REFERENCE to baseline lib directory"; exit 1; }
	$(CXX) $(CXXFLAGS) -O1 -w -o objects/check-inifile rust/inifile/tests/compare.cc ../lib/liblinuxcncini.so.0
	@set -e; \
	LD_LIBRARY_PATH="$(INIFILE_REFERENCE)" objects/check-inifile > objects/check-inifile-old.txt; \
	LD_LIBRARY_PATH="../lib" objects/check-inifile > objects/check-inifile-new.txt; \
	cmp objects/check-inifile-old.txt objects/check-inifile-new.txt; \
	echo "inifile: identical"
