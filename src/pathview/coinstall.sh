#!/bin/bash
# Run only in the disposable Docker verification stage.
set -euo pipefail
pkg=$1
stock=linuxcnc-uspace
version=$(dpkg-query -W "$stock")
echo "Baseline: $version"
test -x /usr/bin/linuxcnc
sha256sum /usr/bin/linuxcnc > /tmp/stock.sha
dpkg -V "$stock" | sort >/tmp/pre
apt-get -y --no-remove --no-install-recommends install "$pkg"
test "$version" = "$(dpkg-query -W "$stock")"
sha256sum -c /tmp/stock.sha
python3 - <<'PY'
import subprocess,pathlib
def inventory(pkg):
    return {p for p in subprocess.check_output(["dpkg-query","-L",pkg],text=True).splitlines()
            if pathlib.Path(p).is_symlink() or not pathlib.Path(p).is_dir()}
shared=inventory("linuxcnc-uspace") & inventory("linuxcnc-pathview")
if shared: raise SystemExit(str(shared))
PY
linuxcnc-pathview --pathview-check
dpkg --purge linuxcnc-pathview
test ! -e /usr/bin/linuxcnc-pathview
test ! -e /usr/share/applications/linuxcnc-pathview.desktop
test "$version" = "$(dpkg-query -W "$stock")"
sha256sum -c /tmp/stock.sha
dpkg -V "$stock" | sort >/tmp/post
diff -u /tmp/pre /tmp/post
echo "Installation and removal checks passed for $version" >/tmp/coinstall.txt
