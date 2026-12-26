#!/usr/bin/env python3
"""Generate golden GMOCCAPY layout/helper results from the unmodified Python code."""
import builtins
import importlib.util
import json
import os
import sys
import types

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../.."))
os.environ["LINUXCNC_GMOCCAPY"] = "0"
os.environ.setdefault("CONFIG_DIR", ROOT)
os.environ.setdefault("LINUXCNC_TCL_DIR", ROOT)
os.environ.setdefault("INI_FILE_NAME", os.path.join(ROOT, "configs/sim/gmoccapy/gmoccapy.ini"))

for name in ["hal", "hal_glib", "linuxcnc", "qtvcp", "qtvcp.logger"]:
    if name not in sys.modules:
        sys.modules[name] = types.ModuleType(name)
sys.modules["qtvcp.logger"].getLogger = lambda n: types.SimpleNamespace(
    debug=lambda *a: None, info=lambda *a: None, warning=lambda *a: None,
    critical=lambda *a: None, error=lambda *a: None)
builtins.__dict__.setdefault("_", lambda s: s)

spec = importlib.util.spec_from_file_location(
    "gmoccapy_ui", os.path.join(ROOT, "src/emc/usr_intf/gmoccapy/gmoccapy.py"))
G = importlib.util.module_from_spec(spec)
spec.loader.exec_module(G)
sys.excepthook = sys.__excepthook__
G.LOG = sys.modules["qtvcp.logger"].getLogger("gmoccapy")

from gi.repository import Gdk


class Grid:
    def __init__(self):
        self.calls = []
    def attach(self, widget, col, row, width, height):
        self.calls.append(["attach", widget, col, row, width, height])
    def show_all(self):
        self.calls.append(["show_all"])


class Stub:
    def __init__(self, **kw):
        self.__dict__.update(kw)


def call(method, stub, *args):
    return getattr(G.gmoccapy, method).__get__(stub, G.gmoccapy)(*args)


def bind(stub, *names):
    for n in names:
        setattr(stub, n, lambda *a, _n=n: call(_n, stub, *a))
    return stub


cases = []

# 1. Joint/axis lookup and jog mode.
for value, double, dic, all_homed, motion_mode in [
    ("x", [], {"0": "x", "1": "y", "2": "z"}, True, 1),
    ("x", ["x"], {"0": "x0", "1": "x1", "2": "y"}, True, 3),
    ("x", ["x"], {"0": "x0", "1": "x1", "2": "y"}, False, 1),
    ("z", ["x"], {"0": "x0", "1": "x1", "2": "z"}, False, 2),
    ("a", [], {"0": "x", "1": "y", "2": "z", "3": "a"}, False, 1),
]:
    s = Stub(double_axis_letter=double, joint_axis_dic=dic, all_homed=all_homed,
             stat=Stub(motion_mode=motion_mode))
    bind(s, "_get_joint_from_joint_axis_dic")
    cases.append({
        "name": "joint_lookup",
        "input": [value, double, dic, all_homed, motion_mode],
        "get_joint_from_joint_axis_dic": call("_get_joint_from_joint_axis_dic", s, value),
        "get_jog_mode": call("_get_jog_mode", s),
        "get_joint_no_or_axis_index": call("_get_joint_no_or_axis_index", s, value + "+"),
    })
for btn in ["0+", "3-", "8+", "q+"]:
    s = Stub(double_axis_letter=[], joint_axis_dic={"0": "x"}, all_homed=True,
             stat=Stub(motion_mode=1))
    bind(s, "_get_joint_from_joint_axis_dic")
    try:
        res = call("_get_joint_no_or_axis_index", s, btn)
    except Exception as e:
        res = "ERR:" + type(e).__name__
    cases.append({"name": "joint_index", "input": [btn], "result": res})

# 2. DRO order.
for keys in [
    ["Combi_DRO_0", "Combi_DRO_1", "Combi_DRO_2"],
    ["Combi_DRO_0", "Combi_DRO_9", "Combi_DRO_1", "Combi_DRO_2", "Combi_DRO_8"],
    ["Combi_DRO_2", "Combi_DRO_0", "Combi_DRO_10"],
    [],
]:
    s = Stub(dro_dic={k: k for k in keys})
    cases.append({"name": "dro_order", "input": [keys], "result": call("_get_DRO_order", s)})

# 3. Jog button arrangement.
jog_sets = [
    ["x+", "x-", "y+", "y-", "z+", "z-", "a+", "a-"],
    ["x-", "x+", "y-", "y+", "z-", "z+"],
    ["x+", "x-", "y+", "y-", "z+", "z-", "a+", "a-", "b+", "b-", "c+", "c-"],
]
for axis_list, lathe_mode, dro_count, btn_names in [
    (["x", "y", "z"], False, 3, jog_sets[0]),
    (["x", "y", "z"], False, 3, jog_sets[1]),
    (["x", "y", "z", "a", "b", "c"], False, 6, jog_sets[2]),
    (["x", "y", "z"], True, 3, jog_sets[0]),
    (["x", "y"], False, 2, jog_sets[1]),
]:
    grid = Grid()
    s = Stub(lathe_mode=lathe_mode, axis_list=axis_list,
             jog_button_dic={k: k for k in btn_names},
             dro_dic={f"Combi_DRO_{i}": i for i in range(dro_count)},
             widgets=Stub(grid_jog_btn_axes=grid))
    bind(s, "_arrange_jog_button_by_axis")
    call("_arrange_jog_button", s)
    cases.append({"name": "arrange_jog_button", "input": [axis_list, lathe_mode, dro_count, btn_names],
                  "result": grid.calls})

# 4. arrange_jog_button_by_axis.
for dro_count, btn_names in [
    (3, jog_sets[0]), (5, jog_sets[2]), (6, jog_sets[2]), (8, jog_sets[2]),
]:
    grid = Grid()
    s = Stub(jog_button_dic={k: k for k in btn_names},
             dro_dic={f"Combi_DRO_{i}": i for i in range(dro_count)},
             widgets=Stub(grid_jog_btn_axes=grid))
    call("_arrange_jog_button_by_axis", s)
    cases.append({"name": "arrange_jog_button_by_axis", "input": [dro_count, btn_names],
                  "result": grid.calls})

# 5. arrange_joint_button.
for joints in [3, 4, 5, 6, 7, 9]:
    grid = Grid()
    names = []
    for j in range(joints):
        names += [f"{j}-", f"{j}+"]
    s = Stub(stat=Stub(joints=joints), joints_button_dic={k: k for k in names},
             widgets=Stub(grid_jog_btn_joints=grid))
    call("_arrange_joint_button", s)
    cases.append({"name": "arrange_joint_button", "input": [joints], "result": grid.calls})

# 6. Gdk.RGBA parsing via real GDK.
for color in ["#0000FF", "#ff000080", "red", "rgb(1,2,3)", "rgba(0.1,0.2,0.3,0.4)",
              "green", "invalid-color", ""]:
    fn = G.gmoccapy._get_RGBA_color.__get__(Stub(), G.gmoccapy)
    try:
        c = fn(color)
        res = [c.red, c.green, c.blue, c.alpha]
    except Exception as e:
        res = "ERR:" + type(e).__name__
    cases.append({"name": "rgba_color", "input": [color], "result": res})

# 7. icon_theme_helper.find_valid_icon_themes.
icon_spec = importlib.util.spec_from_file_location(
    "icon_theme_helper", os.path.join(ROOT, "src/emc/usr_intf/gmoccapy/icon_theme_helper.py"))
helper = importlib.util.module_from_spec(icon_spec)
icon_spec.loader.exec_module(helper)
for paths in [
    [os.path.join(ROOT, "share/gmoccapy/icons")],
    [os.path.join(ROOT, "share/gmoccapy/icons"), "/nonexistent"],
    ["/nonexistent"],
    [],
]:
    cases.append({"name": "find_valid_icon_themes", "input": [paths],
                  "result": helper.find_valid_icon_themes(paths)})

out = os.path.join(os.path.dirname(__file__), "reference_layout.json")
with open(out, "w") as f:
    f.write(json.dumps(cases, indent=1, sort_keys=True, ensure_ascii=False).replace(json.dumps(ROOT, ensure_ascii=False)[1:-1], "@ROOT@"))
print("wrote", out, "cases:", len(cases))
