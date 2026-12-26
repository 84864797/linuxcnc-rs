#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/../.."
. ./src/rust/toolchain.sh
export PYTHON=/usr/bin/python3
p=/opt/linuxcnc-rs
dest=$(mktemp -d)
trap 'rm -rf "$dest"' EXIT
stage="$dest/pkg"
arch=$(dpkg --print-architecture)
./debian/configure no-docs
dpkg-checkbuilddeps -B
(
    cd src
    ./autogen.sh
    ./configure --prefix="$p" --sysconfdir="$p/etc" --with-realtime=uspace --disable-check-runtime-deps
    make -j"${JOBS:-2}" build-software
    make INSTALL=install DESTDIR="$dest/install" SITEPY="$p/lib/python" SETUID='install -m 0755' install-software
)
mkdir -p "$stage/opt" "$stage/DEBIAN"
cp -a "$dest/install$p" "$stage/opt/"
install -Dm755 packaging/linuxcnc-rs/launcher "$stage/usr/bin/linuxcnc-rs"
install -Dm644 packaging/linuxcnc-rs/linuxcnc-rs.desktop "$stage/usr/share/applications/linuxcnc-rs.desktop"
desktop-file-validate "$stage/usr/share/applications/linuxcnc-rs.desktop"
private="$stage$p"
mkdir -p "$private/share/doc/linuxcnc/examples"
cp -a configs "$private/share/doc/linuxcnc/examples/sample-configs"
install -m644 debian/copyright "$private/share/doc/linuxcnc/copyright"
test -x "$private/bin/linuxcnc"
test -x "$private/bin/rtapi_app"
for module in tpmod_rust motmod homemod xyzac-trt-kins xyzbc-trt-kins corexykins rotatekins 5axiskins; do
    test -n "$(find "$private/lib" -name "$module.so" -print -quit)"
done
test -f "$private/lib/python/rs274/libpathview_cache.so"
test -f "$private/lib/python/libaxisgl.so"
test -f "$private/lib/python/libgmoccapy.so"
test -f "$private/lib/python/_togl.so"
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$private/lib/python" LINUXCNC_AXISGL=1 LINUXCNC_GMOCCAPY=1 "$PYTHON" - <<'PYBRIDGE'
import axisgl
import gmoccapy_rust
if not axisgl.available() or not gmoccapy_rust.available():
    raise SystemExit("Missing Rust UI bridge")
for operation in ("create_x11", "make_current", "swap_buffers", "resize", "destroy"):
    getattr(axisgl.lib(), "axisgl_togl_" + operation)
if gmoccapy_rust.ui_call("get_jog_mode", {"motion_mode": 1}) != 1:
    raise SystemExit("GMOCCAPY bridge check failed")
PYBRIDGE
grep -q LINUXCNC_PATHVIEW "$private/lib/python/rs274/glcanon.py"
test -n "$(find "$private/lib" -name trivkins.so -print -quit)"
test -f "$private/lib/python/rs274/pv_store.py"
test -f "$private/lib/python/rs274/pv_async.py"
python3 packaging/linuxcnc-rs/metadata.py "$stage" "$arch"
version=$(sed -n 's/^Version: //p' "$stage/DEBIAN/control")
test -n "$version"
mkdir -p dist
deb="dist/linuxcnc-rs_${version}_${arch}.deb"
dpkg-deb --root-owner-group --build "$stage" "$deb"
test "$(dpkg-deb -f "$deb" Package)" = linuxcnc-rs
sha256sum "$deb"
