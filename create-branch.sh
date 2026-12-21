#!/bin/sh
set -eu
base=86cdca76fa2a36274c432caa21952b23c267989a
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
dest="$here/linuxcnc-2.9.10-pathview"
if [ -e "$dest" ]; then echo "Destination exists, refusing to overwrite"; exit 1; fi
git clone --depth 1 --single-branch --branch v2.9.10 https://github.com/LinuxCNC/linuxcnc.git "$dest"
cd "$dest"
test "$(git rev-parse HEAD)" = "$base" || { echo "Unexpected upstream commit"; exit 1; }
test "$(git hash-object lib/python/rs274/glcanon.py)" = bff5024e7f191124846022cabb98f58cd50e73b7
git switch -c feature/linuxcnc-pathview
git apply --check "$here/pathview.patch"
git apply --index "$here/pathview.patch"
git -c user.name=PathView -c user.email=pathview@localhost commit -m "Build standalone linuxcnc-pathview tree with shared Rust preview cache"
git log -2 --oneline
python3 src/pathview/checks.py
python3 src/pathview/store_checks.py
