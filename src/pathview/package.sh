#!/bin/bash
set -eu
cd "$(dirname "$0")/../.."
test "$(dpkg-parsechangelog -S Version)" = '1:2.9.10+pathview1'
./debian/configure no-docs
if ! dpkg-checkbuilddeps -B; then
    echo 'Install the missing Debian build dependencies, then retry.'
    echo 'From the repository root: sudo apt-get build-dep ./'
    exit 1
fi
python3 src/pathview/checks.py
dpkg-buildpackage -B -uc -us
arch=$(dpkg --print-architecture)
deb="../linuxcnc-uspace_2.9.10+pathview1_${arch}.deb"
test "$(dpkg-deb -f "$deb" Version)" = '1:2.9.10+pathview1'
stage=$(mktemp -d)
dpkg-deb -x "$deb" "$stage"
p=$(find "$stage/usr/lib" -path '*/rs274/libpathview_cache.so' -print -quit)
test -n "$p"
test -f "$(dirname "$p")/pv_cache.py"
grep -q LINUXCNC_PATHVIEW "$(dirname "$p")/glcanon.py"
python3 -c 'import ctypes,sys; l=ctypes.CDLL(sys.argv[1]); assert l.pv_create and l.pv_copy and l.pv_free' "$p"
sha256sum "$deb"
echo "Package extracted for inspection at $stage"
