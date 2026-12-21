#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/../.."
export PYTHON=/usr/bin/python3
p=/opt/linuxcnc-pathview
dest=$(mktemp -d)
stage="$dest/pkg"
arch=$(dpkg --print-architecture)
./debian/configure no-docs
dpkg-checkbuilddeps -B
python3 src/pathview/checks.py
python3 src/pathview/store_checks.py
rustc --edition=2021 --test src/rust/motion/src/lib.rs -o "$dest/test-motion"
"$dest/test-motion"
python3 src/rust/motion/compare.py
rustc --edition=2021 --test src/rust/planner/src/lib.rs -o "$dest/test-planner"
"$dest/test-planner"
python3 src/rust/planner/compare.py
rustc --edition=2021 --test src/pathview/src/lib.rs -o "$dest/test-store"
"$dest/test-store"
(
    cd src
    ./autogen.sh
    ./configure --prefix="$p" --sysconfdir="$p/etc" --with-realtime=uspace --disable-check-runtime-deps
    make -j"${JOBS:-2}" build-software
    make INSTALL=install DESTDIR="$dest/install" SITEPY="$p/lib/python" SETUID='install -m 0755' install-software
)
mkdir -p "$stage/opt" "$stage/DEBIAN"
cp -a "$dest/install$p" "$stage/opt/"
install -Dm755 src/pathview/launcher "$stage/usr/bin/linuxcnc-pathview"
install -Dm644 src/pathview/linuxcnc-pathview.desktop "$stage/usr/share/applications/linuxcnc-pathview.desktop"
desktop-file-validate "$stage/usr/share/applications/linuxcnc-pathview.desktop"
private="$stage$p"
mkdir -p "$private/share/doc/linuxcnc/examples"
cp -a configs "$private/share/doc/linuxcnc/examples/sample-configs"
install -m644 debian/copyright "$private/share/doc/linuxcnc/copyright"
test -x "$private/bin/linuxcnc"
test -x "$private/bin/rtapi_app"
test -f "$private/lib/python/rs274/libpathview_cache.so"
grep -q LINUXCNC_PATHVIEW "$private/lib/python/rs274/glcanon.py"
test -n "$(find "$private/lib" -name trivkins.so -print -quit)"
test -f "$private/lib/python/rs274/pv_store.py"
test -f "$private/lib/python/rs274/pv_async.py"
LD_LIBRARY_PATH="$private/lib" PYTHONPATH="$private/lib/python" PV_TEST_GCODE=1 python3 src/pathview/store_checks.py --native
LD_LIBRARY_PATH="$private/lib" PYTHONPATH="$private/lib/python" python3 src/pathview/store_bench.py 100000 > ../store-benchmark.json
python3 src/pathview/metadata.py "$stage" "$arch"
deb="../linuxcnc-pathview_2.9.10+pathview2_${arch}.deb"
dpkg-deb --root-owner-group --build "$stage" "$deb"
test "$(dpkg-deb -f "$deb" Package)" = linuxcnc-pathview
sha256sum "$deb"
