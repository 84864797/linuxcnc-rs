#!/usr/bin/env python3
"""Verify Rust-enabled GMOCCAPY layout/helper methods against golden traces."""
import builtins
import importlib.util
import json
import os
import sys
import types

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../.."))
os.environ["LINUXCNC_GMOCCAPY"] = "1"
os.environ.setdefault("CONFIG_DIR", ROOT)
os.environ.setdefault("LINUXCNC_TCL_DIR", ROOT)
os.environ.setdefault("INI_FILE_NAME", os.path.join(ROOT, "configs/sim/gmoccapy/gmoccapy.ini"))
sys.path[:0] = [os.path.join(ROOT, "lib/python")]

for name in ["hal", "hal_glib", "linuxcnc", "qtvcp", "qtvcp.logger"]:
    if name not in sys.modules:
        sys.modules[name] = types.ModuleType(name)
sys.modules["qtvcp.logger"].getLogger = lambda n: types.SimpleNamespace(
    debug=lambda *a: None, info=lambda *a: None, warning=lambda *a: None,
    critical=lambda *a: None, error=lambda *a: None)
builtins.__dict__.setdefault("_", lambda s: s)

import gmoccapy_rust
assert gmoccapy_rust.available(), gmoccapy_rust.load_error()

spec = importlib.util.spec_from_file_location(
    "gmoccapy_ui_rust", os.path.join(ROOT, "src/emc/usr_intf/gmoccapy/gmoccapy.py"))
G = importlib.util.module_from_spec(spec)
spec.loader.exec_module(G)
sys.excepthook = sys.__excepthook__
G.LOG = sys.modules["qtvcp.logger"].getLogger("gmoccapy")


class Grid:
    def __init__(self):
        self.calls = []
    def attach(self, widget, col, row, width, height):
        assert all(type(x) is int for x in (col, row, width, height))
        self.calls.append(["attach", widget, col, row, width, height])
    def show_all(self):
        self.calls.append(["show_all"])


class Stub:
    def __init__(self, **kw):
        self.__dict__.update(kw)
    def _get_joint_from_joint_axis_dic(self, value):
        return G.gmoccapy._get_joint_from_joint_axis_dic(self, value)


def norm(v):
    if isinstance(v, (list, tuple)):
        return [norm(x) for x in v]
    if isinstance(v, dict):
        return {str(k): norm(x) for k, x in v.items()}
    return v


cases = json.loads(open(os.path.join(os.path.dirname(__file__), "reference_layout.json")).read().replace("@ROOT@", json.dumps(ROOT)[1:-1]))
checked = 0
for c in cases:
    name = c["name"]
    inp = c["input"]
    if name == "joint_lookup":
        value, double, dic, homed, mode = inp
        s = Stub(double_axis_letter=double, joint_axis_dic=dic, all_homed=homed,
                 stat=types.SimpleNamespace(motion_mode=mode))
        assert G.gmoccapy._get_joint_from_joint_axis_dic(s, value) == c["get_joint_from_joint_axis_dic"]
        assert G.gmoccapy._get_jog_mode(s) == c["get_jog_mode"]
        assert G.gmoccapy._get_joint_no_or_axis_index(s, value + "+") == c["get_joint_no_or_axis_index"]
        checked += 3
    elif name == "joint_index":
        s = Stub(double_axis_letter=[], joint_axis_dic={"0": "x"}, all_homed=True,
                 stat=types.SimpleNamespace(motion_mode=1))
        assert G.gmoccapy._get_joint_no_or_axis_index(s, inp[0]) == c["result"]
        checked += 1
    elif name == "dro_order":
        s = Stub(dro_dic={k: k for k in inp[0]})
        assert G.gmoccapy._get_DRO_order(s) == c["result"]
        checked += 1
    elif name == "arrange_jog_button":
        grid = Grid()
        s = Stub(lathe_mode=inp[1], axis_list=inp[0],
                 jog_button_dic={k: k for k in inp[3]},
                 dro_dic={f"Combi_DRO_{i}": i for i in range(inp[2])},
                 widgets=types.SimpleNamespace(grid_jog_btn_axes=grid))
        s._arrange_jog_button_by_axis = lambda: G.gmoccapy._arrange_jog_button_by_axis(s)
        G.gmoccapy._arrange_jog_button(s)
        assert norm(grid.calls) == norm(c["result"]), (inp, grid.calls, c["result"])
        checked += 1
    elif name == "arrange_jog_button_by_axis":
        grid = Grid()
        s = Stub(jog_button_dic={k: k for k in inp[1]},
                 dro_dic={f"Combi_DRO_{i}": i for i in range(inp[0])},
                 widgets=types.SimpleNamespace(grid_jog_btn_axes=grid))
        G.gmoccapy._arrange_jog_button_by_axis(s)
        assert norm(grid.calls) == norm(c["result"]), (inp, grid.calls, c["result"])
        checked += 1
    elif name == "arrange_joint_button":
        grid = Grid()
        names = []
        for j in range(inp[0]):
            names += [f"{j}-", f"{j}+"]
        s = Stub(stat=types.SimpleNamespace(joints=inp[0]),
                 joints_button_dic={k: k for k in names},
                 widgets=types.SimpleNamespace(grid_jog_btn_joints=grid))
        G.gmoccapy._arrange_joint_button(s)
        assert norm(grid.calls) == norm(c["result"]), (inp, grid.calls, c["result"])
        checked += 1
    elif name == "rgba_color":
        s = Stub()
        rgba = G.gmoccapy._get_RGBA_color(s, inp[0])
        got = [rgba.red, rgba.green, rgba.blue, rgba.alpha]
        assert got == c["result"], (inp, got, c["result"])
        checked += 1
    elif name == "find_valid_icon_themes":
        import importlib.util as iu
        spec2 = iu.spec_from_file_location("icon_theme_helper_rust",
            os.path.join(ROOT, "src/emc/usr_intf/gmoccapy/icon_theme_helper.py"))
        helper = iu.module_from_spec(spec2)
        spec2.loader.exec_module(helper)
        got = helper.find_valid_icon_themes(inp[0])
        assert [list(x) for x in got] == c["result"], (inp, got, c["result"])
        checked += 1

print("python layout bridge: ok,", checked, "assertions")

for homed, expected in [(False, 2), (True, 0)]:
    stub = Stub(double_axis_letter=["x"], joint_axis_dic={0: "y", 1: "z", 2: "x0", 3: "x1"},
                all_homed=homed, stat=types.SimpleNamespace(motion_mode=1))
    index = G.gmoccapy._get_joint_no_or_axis_index(stub, "x+")
    assert type(index) is int and index == expected
    assert type(G.gmoccapy._get_jog_mode(stub)) is int
    assert stub._get_joint_from_joint_axis_dic("x") == 2
