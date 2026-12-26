#!/usr/bin/env python3
"""Generate golden GMOCCAPY GetIniInfo results from the unmodified Python code.

Uses the built linuxcnc Python extension for real INI semantics. Run from the
repository root with LINUXCNC_GMOCCAPY=0.
"""
import builtins
import json
import os
import sys
import types

os.environ["LINUXCNC_GMOCCAPY"] = "0"
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../.."))
BUILT = os.environ.get("LINUXCNC_PREFIX", "/opt/linuxcnc-rs")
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

import importlib.util
os.environ.setdefault("CONFIG_DIR", ROOT)
spec = importlib.util.spec_from_file_location(
    "getiniinfo", os.path.join(ROOT, "src/emc/usr_intf/gmoccapy/getiniinfo.py"))
getiniinfo = importlib.util.module_from_spec(spec)
spec.loader.exec_module(getiniinfo)

METHODS = [
    "get_cycle_time", "get_postgui_halfile", "get_preference_file_path",
    "get_coordinates", "get_joints", "get_axis_list", "get_joint_axis_relation",
    "get_trivial_kinematics", "get_no_force_homing", "get_position_feedback_actual",
    "get_lathe", "get_backtool_lathe", "get_lathe_wear_offsets", "get_jog_vel",
    "get_max_jog_vel", "get_default_ang_jog_vel", "get_max_ang_jog_vel",
    "get_min_ang_jog_vel", "get_default_spindle_speed", "get_max_spindle_override",
    "get_min_spindle_override", "get_max_feed_override", "get_embedded_tabs",
    "get_parameter_file", "get_program_prefix", "get_file_ext", "get_increments",
    "get_toolfile", "get_tool_sensor_data", "get_macros", "get_subroutine_paths",
    "get_axis_2_min_limit", "get_RS274_start_code", "get_user_messages",
    "get_machine_units", "get_user_command_file", "get_user_css_file",
]


def norm(v):
    if v is None or isinstance(v, (bool, int, float, str)):
        return v
    if isinstance(v, (list, tuple)):
        return [norm(x) for x in v]
    if isinstance(v, dict):
        return {str(k): norm(x) for k, x in v.items()}
    return str(v)


def run(ini_path):
    os.environ["INI_FILE_NAME"] = ini_path
    os.environ["CONFIG_DIR"] = os.path.dirname(ini_path)
    getiniinfo.CONFIGPATH = os.environ["CONFIG_DIR"]
    try:
        g = getiniinfo.GetIniInfo()
    except SystemExit:
        return {"__init__": "EXIT"}
    except Exception as e:
        return {"__init__": "ERR:" + type(e).__name__}
    out = {}
    for name in METHODS:
        try:
            out[name] = norm(getattr(g, name)())
        except SystemExit:
            out[name] = "EXIT"
        except Exception as e:
            out[name] = "ERR:" + type(e).__name__
    return out


def main():
    paths = []
    for dirpath, _, filenames in os.walk(os.path.join(ROOT, "configs")):
        for fn in filenames:
            if fn.endswith(".ini"):
                paths.append(os.path.join(dirpath, fn))
    paths.sort()
    data = {os.path.relpath(p, ROOT): run(p) for p in paths}
    out = os.path.join(os.path.dirname(__file__), "reference_gmoccapy.json")
    with open(out, "w") as f:
        f.write(json.dumps(data, indent=1, sort_keys=True, ensure_ascii=False).replace(json.dumps(ROOT, ensure_ascii=False)[1:-1], "@ROOT@"))
    print("wrote", out, "configs:", len(data), "methods:", len(METHODS))


if __name__ == "__main__":
    main()
