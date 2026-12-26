#!/usr/bin/env python3
"""Generate golden preferences.py results from the unmodified Python code."""
import importlib.util
import json
import os

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../.."))
os.environ["LINUXCNC_GMOCCAPY"] = "0"
spec = importlib.util.spec_from_file_location(
    "gmoccapy_preferences", os.path.join(ROOT, "src/emc/usr_intf/gmoccapy/preferences.py"))
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)

CASES = [
    ("empty", "", [
        ("flag", False, bool), ("num", 10, int), ("ratio", 1.5, float),
        ("label", "sans 10", str),
    ]),
    ("values", "[DEFAULT]\nflag = yes\nnum = 42\nratio = 0.25\nlabel = sans 12\n", [
        ("flag", False, bool), ("num", 10, int), ("ratio", 1.5, float),
        ("label", "sans 10", str),
    ]),
    ("mixed", "[DEFAULT]\nflag = Off\nnum = -7\nratio = 3\n", [
        ("flag", True, bool), ("num", 0, int), ("ratio", 0.0, float),
        ("label", "fallback", str),
    ]),
    ("invalid", "[DEFAULT]\nflag = maybe\nnum = abc\nratio = bad\n", [
        ("flag", True, bool), ("num", 5, int), ("ratio", 2.5, float),
    ]),
    ("comments", "[DEFAULT]\n# flag = yes\n; num = 99\nflag = true\n", [
        ("flag", False, bool), ("num", 3, int),
    ]),
]

out = []
for name, contents, queries in CASES:
    path = os.path.join(os.path.dirname(__file__), "_pref_" + name)
    with open(path, "w") as f:
        f.write(contents)
    obj = mod.preferences(path)
    results = []
    for opt, default, typ in queries:
        try:
            val = obj.getpref(opt, default, typ)
            results.append([opt, default, typ.__name__, val])
        except Exception as e:
            results.append([opt, default, typ.__name__, "ERR:" + type(e).__name__])
    with open(path) as f:
        after = f.read()
    out.append({"name": name, "contents": contents, "queries": results, "after": after})
    os.remove(path)

dest = os.path.join(os.path.dirname(__file__), "reference_prefs.json")
with open(dest, "w") as f:
    json.dump(out, f, indent=1, sort_keys=True, ensure_ascii=False)
print("wrote", dest, "cases:", len(out))
