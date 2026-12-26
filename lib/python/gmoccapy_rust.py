#!/usr/bin/env python3
"""ctypes bridge to the Rust `libgmoccapy.so` configuration/preference kernel.

`LINUXCNC_GMOCCAPY=0` disables the bridge and keeps the original Python code.
"""
import ctypes
import json
import os

_ENABLED = os.environ.get("LINUXCNC_GMOCCAPY", "1") != "0"
_LIB = None
_ERROR = None

METHODS = (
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
)


def lib():
    global _LIB, _ERROR
    if not _ENABLED:
        return None
    if _LIB is not None:
        return _LIB
    if _ERROR is not None:
        return None
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "libgmoccapy.so")
    if not os.path.isfile(path):
        _ERROR = "missing " + path
        return None
    try:
        L = ctypes.CDLL(path)
    except OSError as e:
        _ERROR = str(e)
        return None
    vp = ctypes.c_void_p
    cchar = ctypes.c_char_p
    ci = ctypes.c_int
    L.gmoccapy_ini_new.argtypes = [cchar, cchar]
    L.gmoccapy_ini_new.restype = vp
    L.gmoccapy_ini_free.argtypes = [vp]
    L.gmoccapy_ini_call.argtypes = [vp, cchar, ctypes.POINTER(ci)]
    L.gmoccapy_ini_call.restype = vp
    L.gmoccapy_str_free.argtypes = [vp]
    L.gmoccapy_ui_call.argtypes = [cchar, cchar]
    L.gmoccapy_ui_call.restype = vp
    L.gmoccapy_pref_convert.argtypes = [cchar, cchar]
    L.gmoccapy_pref_convert.restype = vp
    for release in (L.gmoccapy_ini_free, L.gmoccapy_str_free):
        release.restype = None
    _LIB = L
    return L


def available():
    return lib() is not None


def load_error():
    if _LIB is None and _ERROR is None:
        lib()
    return _ERROR


def take_json(ptr):
    L = lib()
    if ptr is None or L is None:
        return None
    try:
        return json.loads(ctypes.string_at(ptr).decode("utf8"))
    finally:
        L.gmoccapy_str_free(ptr)


def ui_call(method, args=None):
    L = lib()
    if L is None or not available():
        return None
    payload = json.dumps(args or {}, ensure_ascii=False).encode("utf8")
    return take_json(L.gmoccapy_ui_call(method.encode("utf8"), payload))


class IniInfo:
    def __init__(self, ini_path, config_dir):
        L = lib()
        self.ptr = L.gmoccapy_ini_new(ini_path.encode("utf8"), (config_dir or "").encode("utf8")) if L else None

    def __bool__(self):
        return self.ptr is not None

    def call(self, name):
        L = lib()
        if self.ptr is None or L is None:
            raise RuntimeError("Rust INI handle unavailable")
        status = ctypes.c_int(0)
        value = take_json(L.gmoccapy_ini_call(self.ptr, name.encode("utf8"), ctypes.byref(status)))
        if status.value == 1:
            raise SystemExit
        if status.value == 2:
            raise {"ERR:ValueError": ValueError, "ERR:AttributeError": AttributeError,
                   "ERR:IndexError": IndexError, "ERR:TypeError": TypeError}.get(
                       value, RuntimeError)(value)
        if name in ("get_cycle_time", "get_joints"):
            return int(value)
        if name == "get_joint_axis_relation":
            mapping, doubles = value
            return {int(k): v for k, v in mapping.items()}, doubles
        if name in ("get_embedded_tabs", "get_tool_sensor_data"):
            return tuple(value)
        if name == "get_user_messages" and value is not None:
            return [tuple(row) for row in value]
        return value

    def __del__(self):
        L = lib()
        if self.ptr is not None and L is not None:
            L.gmoccapy_ini_free(self.ptr)
            self.ptr = None


def convert_pref(raw, kind):
    """Return None for values requiring ConfigParser's full conversion rules."""
    if "\0" in raw:
        return None
    value = take_json(lib().gmoccapy_pref_convert(raw.encode(), kind.__name__.encode()))
    return kind(value) if value is not None else None
