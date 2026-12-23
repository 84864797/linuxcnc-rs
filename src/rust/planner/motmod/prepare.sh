#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# Create a new, non-setuid USPACE build. Never change the installed LinuxCNC.
set -eu
cd "$(dirname "$0")/../../../.."
. ./src/rust/toolchain.sh
test "$(cat VERSION)" = 2.9.10
mkdir -p src/target
rip=$(mktemp -d "$PWD/src/target/sim-2.9.10.XXXXXX")
echo "Building in $rip"
git ls-files -z --cached > "$rip/sources"
git ls-files -z --others --exclude-standard -- rust-toolchain src/rust src/emc src/pathview >> "$rip/sources"
rsync -a --ignore-missing-args --from0 --files-from="$rip/sources" ./ "$rip/"
# Optionally reuse a local Debian 12 development prefix without installing it.
if [ -n "${SIM_DEPS:-}" ]; then
    dep=$(realpath "$SIM_DEPS")
    lib=$dep/lib/$(gcc -print-multiarch)
    export PATH="$dep/bin:$PATH" BISON_PKGDATADIR="$dep/share/bison"
    export CPATH="$dep/include:$dep/include/tcl8.6" LIBRARY_PATH="$lib"
    set -- --with-tclConfig="$lib/tcl8.6/tclConfig.sh" --with-tkConfig="$lib/tk8.6/tkConfig.sh" "$@"
fi
cd "$rip/src"
# Keep the private halcmd, hal_lib and rtapi_app away from the system HAL.
sed -i 's/^#define HAL_KEY   0x48414C32/#define HAL_KEY   0x53494D72/' hal/hal_priv.h
grep -q '^#define HAL_KEY *0x53494D72' hal/hal_priv.h
sh autogen.sh
./configure --with-realtime=uspace --disable-userspace-pci --disable-check-runtime-deps \
    --disable-gtk --disable-gtk2 --disable-nls --without-libmodbus --without-libusb-1.0 "$@"
make -j2 ../bin/halcmd ../bin/rtapi_app ../rtlib/hal_lib.so ../rtlib/trivkins.so \
    ../rtlib/homemod.so ../rtlib/tpmod_rust.so ../rtlib/motmod.so
touch "$rip/.private-motmod-sim"
make -j2 CPPFLAGS='-O0 -g0' ../bin/milltask ../bin/io ../lib/python/linuxcnc.so
echo "Prepared $rip"
