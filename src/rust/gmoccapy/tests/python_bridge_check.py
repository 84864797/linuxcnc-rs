#!/usr/bin/env python3
"""Verify the Rust-enabled Python GMOCCAPY modules against the golden reference."""
import builtins
import importlib.util
import json
import os
import sys
import types

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../.."))
BUILT = os.environ.get("LINUXCNC_PREFIX", "/opt/linuxcnc-rs")
os.environ["LINUXCNC_GMOCCAPY"] = "1"
os.environ.setdefault("CONFIG_DIR", ROOT)
os.environ.setdefault("INI_FILE_NAME", os.path.join(ROOT, "configs/sim/gmoccapy/gmoccapy.ini"))
sys.path[:0] = [
    os.path.join(ROOT, "lib/python"),
    os.path.join(BUILT, "lib/python"),
    os.path.join(ROOT, "lib/python/qtvcp"),
]
os.environ["LD_LIBRARY_PATH"] = os.path.join(BUILT, "lib") + ":" + os.environ.get("LD_LIBRARY_PATH", "")

m = types.ModuleType("qtvcp")
sys.modules["qtvcp"] = m
lg = types.ModuleType("qtvcp.logger")
class _Log:
    def debug(self, *a): pass
    def info(self, *a): pass
    def warning(self, *a): pass
    def critical(self, *a): pass
lg.getLogger = lambda name: _Log()
sys.modules["qtvcp.logger"] = lg
builtins.__dict__.setdefault("_", lambda s: s)

import gmoccapy_rust
assert gmoccapy_rust.available(), gmoccapy_rust.load_error()

def load_source(name, rel):
    spec = importlib.util.spec_from_file_location(name, os.path.join(ROOT, rel))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod

getiniinfo = load_source("getiniinfo_rust", "src/emc/usr_intf/gmoccapy/getiniinfo.py")
preferences_mod = load_source("preferences_rust", "src/emc/usr_intf/gmoccapy/preferences.py")

gold = json.loads(open(os.path.join(os.path.dirname(__file__), "reference_gmoccapy.json")).read().replace("@ROOT@", json.dumps(ROOT)[1:-1]))
checked = 0
for rel, expected in gold.items():
    ini = os.path.join(ROOT, rel)
    os.environ["INI_FILE_NAME"] = ini
    os.environ["CONFIG_DIR"] = os.path.dirname(ini)
    getiniinfo.CONFIGPATH = os.environ["CONFIG_DIR"]
    g = getiniinfo.GetIniInfo()
    assert g._rust is not None, "Rust bridge not active"
    for name, want in expected.items():
        if name == "__init__":
            continue
        try:
            got = getattr(g, name)()
        except SystemExit:
            got = "EXIT"
        except (ValueError, AttributeError, IndexError, TypeError) as e:
            got = "ERR:" + type(e).__name__
        if name in ("get_joints", "get_cycle_time"):
            assert type(got) is int
        if name == "get_joint_axis_relation" and isinstance(want, list):
            assert type(got) is tuple and all(type(k) is int for k in got[0])
        if isinstance(got, dict):
            got = {str(k): v for k, v in got.items()}
        if isinstance(got, tuple):
            got = list(got)
        getiniinfo_list = got
        def norm(v):
            if isinstance(v, (list, tuple)):
                return [norm(x) for x in v]
            if isinstance(v, dict):
                return {str(k): norm(x) for k, x in v.items()}
            return v
        got, want = norm(got), norm(want)
        assert got == want, f"{rel} / {name}: rust={got!r} python={want!r}"
        checked += 1

# Preferences module via Rust bridge.
pref_gold = json.load(open(os.path.join(os.path.dirname(__file__), "reference_prefs.json")))
for c in pref_gold:
    path = os.path.join(os.path.dirname(__file__), "_py_rust_pref_" + c["name"])
    with open(path, "w") as f:
        f.write(c["contents"])
    p = preferences_mod.preferences(path)
    assert p._rust is not None
    for opt, default, typ_name, want in c["queries"]:
        typ = {"bool": bool, "float": float, "int": int, "str": str}[typ_name]
        got = p.getpref(opt, default, typ)
        assert got == want, f"{c['name']} / {opt}: rust={got!r} python={want!r}"
    with open(path) as f:
        assert f.read() == c["after"], c["name"]
    os.remove(path)

print("python bridge: ok,", checked, "INI methods +", len(pref_gold), "preference cases")


import tempfile
with tempfile.TemporaryDirectory() as folder:
    path = os.path.join(folder, "mixed.pref")
    with open(path, "w") as stream:
        stream.write("[DEFAULT]\namount = 23\n[custom]\nkey = kept\n")
    prefs = preferences_mod.preferences(path)
    assert type(prefs.getpref("amount", 0, int)) is int
    prefs.putpref("amount", 24, int)
    prefs.putpref("toggle", True)
    prefs.getpref("missing", 5, int)
    reloaded = preferences_mod.preferences(path)
    assert reloaded.get("custom", "key") == "kept"
    assert reloaded.getpref("amount", 0, int) == 24
    assert reloaded.getpref("toggle", False, bool) is True
