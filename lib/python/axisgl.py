#!/usr/bin/env python3
"""ctypes bridge to the Rust `libaxisgl.so` GLX/OpenGL/navigation kernel.

`LINUXCNC_AXISGL=0` disables the bridge and keeps the original Python GL path,
which allows direct A/B comparison and differential tracing.
"""
import ctypes
import os

_ENABLED = os.environ.get("LINUXCNC_AXISGL", "1") != "0"
_LIB = None
_LOAD_ERROR = None

STATE_LEN = 48
IDX_XMOUSE = 0
IDX_YMOUSE = 1
IDX_XCENTER = 2
IDX_YCENTER = 3
IDX_ZCENTER = 4
IDX_R_BACK = 5
IDX_G_BACK = 6
IDX_B_BACK = 7
IDX_DISTANCE = 8
IDX_FOVY = 9
IDX_NEAR = 10
IDX_FAR = 11
IDX_PERSPECTIVE = 12
IDX_LAT = 13
IDX_LON = 14
IDX_MINLAT = 15
IDX_MAXLAT = 16
IDX_TOTALX = 17
IDX_TOTALY = 18
IDX_Y0 = 19
IDX_ORIGINAL_ZOOM = 20
IDX_MODELVIEW = 21

OP_ROTATE = 1
OP_TRANSLATE = 2
OP_SCALE = 3
OP_ZOOMIN = 4
OP_ZOOMOUT = 5
OP_CONTINUE_ZOOM = 6
OP_SET_VIEWANGLE = 7
OP_RESET = 8
OP_SET_EYEPOINT = 9
OP_SET_EYEPOINT_FROM_EXTENTS = 10
OP_SET_VIEW_X = 11
OP_SET_VIEW_Y = 12
OP_SET_VIEW_Y2 = 13
OP_SET_VIEW_Z = 14
OP_SET_VIEW_Z2 = 15
OP_SET_VIEW_P = 16
OP_SET_BACKGROUND = 17
OP_SET_CENTERPOINT = 18
OP_SET_ZOOM_DISTANCE = 19


class NavInput(ctypes.Structure):
    _fields_ = [
        ("width", ctypes.c_int),
        ("height", ctypes.c_int),
        ("extents", ctypes.c_double * 6),
        ("is_lathe", ctypes.c_int),
        ("project", ctypes.c_double * 3),
        ("unproject", ctypes.c_double * 3),
        ("x", ctypes.c_double),
        ("y", ctypes.c_double),
        ("mousex", ctypes.c_double),
        ("mousey", ctypes.c_double),
        ("event_y", ctypes.c_double),
        ("lat", ctypes.c_double),
        ("lon", ctypes.c_double),
        ("forcerotate", ctypes.c_int),
        ("e1", ctypes.c_double),
        ("e2", ctypes.c_double),
        ("r", ctypes.c_double),
        ("g", ctypes.c_double),
        ("b", ctypes.c_double),
    ]


def lib():
    global _LIB, _LOAD_ERROR
    if not _ENABLED:
        return None
    if _LIB is not None:
        return _LIB
    if _LOAD_ERROR is not None:
        return None
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "libaxisgl.so")
    if not os.path.isfile(path):
        _LOAD_ERROR = "missing " + path
        return None
    try:
        L = ctypes.CDLL(path)
    except OSError as e:
        _LOAD_ERROR = str(e)
        return None
    vp = ctypes.c_void_p
    dbl = ctypes.c_double
    di = ctypes.POINTER(dbl)
    ci = ctypes.c_int
    cchar = ctypes.c_char_p
    L.axisgl_new.argtypes = [ci]
    L.axisgl_new.restype = vp
    L.axisgl_new_capture.argtypes = []
    L.axisgl_new_capture.restype = vp
    L.axisgl_free.argtypes = [vp]
    L.axisgl_str_free.argtypes = [vp]
    L.axisgl_capture_json.argtypes = [vp]
    L.axisgl_capture_json.restype = vp
    L.axisgl_reset_capture.argtypes = [vp]
    L.axisgl_set_hits.argtypes = [vp, cchar]
    L.axisgl_set_hits.restype = ci
    L.axisgl_frame_begin.argtypes = [vp, di, ci, ci]
    L.axisgl_frame_begin.restype = ci
    L.axisgl_frame_end.argtypes = [vp]
    L.axisgl_frame_end.restype = ci
    L.axisgl_basic_lighting.argtypes = [vp, di, di, ci]
    L.axisgl_basic_lighting.restype = ci
    L.axisgl_nav_operation.argtypes = [vp, di, ci, ctypes.POINTER(NavInput)]
    L.axisgl_nav_operation.restype = ci
    L.axisgl_rotate_scene.argtypes = [vp, di, dbl, dbl, dbl, dbl, dbl, dbl, dbl, dbl]
    L.axisgl_rotate_scene.restype = ci
    L.axisgl_translate_scene.argtypes = [vp, dbl, dbl, dbl, dbl, dbl]
    L.axisgl_translate_scene.restype = ci
    L.axisgl_select.argtypes = [vp, dbl, dbl, ci, ctypes.c_int64, ctypes.c_int64,
                                ctypes.POINTER(ctypes.c_int64)]
    L.axisgl_select.restype = ci
    L.axisgl_dlist_get.argtypes = [vp, cchar, ctypes.c_int64]
    L.axisgl_dlist_get.restype = ctypes.c_int64
    L.axisgl_dlist_stale.argtypes = [vp, cchar]
    L.axisgl_dlist_stale.restype = ci
    L.axisgl_dlist_base.argtypes = [vp, cchar]
    L.axisgl_dlist_base.restype = ctypes.c_int64
    L.axisgl_set_highlight_line.argtypes = [vp, ctypes.c_int64, dbl, dbl, dbl]
    L.axisgl_set_highlight_line.restype = ci
    L.axisgl_select_prime.argtypes = [vp, ci, ci]
    L.axisgl_select_cancel.argtypes = [vp, ci, ci]
    L.axisgl_select_fire.argtypes = [vp]
    L.axisgl_select_fire.restype = ci
    L.axisgl_rotatef.argtypes = [vp, dbl, dbl, dbl, dbl]
    L.axisgl_rotatef.restype = ci
    L.axisgl_translatef.argtypes = [vp, dbl, dbl, dbl]
    L.axisgl_translatef.restype = ci
    L.axisgl_matrix_mode.argtypes = [vp, ctypes.c_int64]
    L.axisgl_matrix_mode.restype = ci
    L.axisgl_load_identity.argtypes = [vp]
    L.axisgl_load_identity.restype = ci
    L.axisgl_viewport.argtypes = [vp, ci, ci, ci, ci]
    L.axisgl_viewport.restype = ci
    L.axisgl_clear_color.argtypes = [vp, dbl, dbl, dbl, dbl]
    L.axisgl_clear_color.restype = ci
    L.axisgl_clear.argtypes = [vp, ctypes.c_int64]
    L.axisgl_clear.restype = ci
    L.axisgl_push_matrix.argtypes = [vp]
    L.axisgl_push_matrix.restype = ci
    L.axisgl_pop_matrix.argtypes = [vp]
    L.axisgl_pop_matrix.restype = ci
    L.axisgl_flush.argtypes = [vp]
    L.axisgl_flush.restype = ci
    L.axisgl_glu_perspective.argtypes = [vp, dbl, dbl, dbl, dbl]
    L.axisgl_glu_perspective.restype = ci
    L.axisgl_glu_look_at.argtypes = [vp] + [dbl] * 9
    L.axisgl_glu_look_at.restype = ci
    L.axisgl_glu_project.argtypes = [vp, dbl, dbl, dbl, di]
    L.axisgl_glu_project.restype = ci
    L.axisgl_glu_unproject.argtypes = [vp, dbl, dbl, dbl, di]
    L.axisgl_glu_unproject.restype = ci
    L.axisgl_mult_matrixd.argtypes = [vp, di]
    L.axisgl_mult_matrixd.restype = ci
    L.axisgl_get_doublev.argtypes = [vp, ctypes.c_int64, di]
    L.axisgl_get_doublev.restype = ci
    L.axisgl_gen_lists.argtypes = [vp, ctypes.c_int64]
    L.axisgl_gen_lists.restype = ctypes.c_int64
    L.axisgl_new_list.argtypes = [vp, ctypes.c_int64, ctypes.c_int64]
    L.axisgl_new_list.restype = ci
    L.axisgl_end_list.argtypes = [vp]
    L.axisgl_end_list.restype = ci
    L.axisgl_delete_lists.argtypes = [vp, ctypes.c_int64, ctypes.c_int64]
    L.axisgl_delete_lists.restype = ci
    L.axisgl_call_list.argtypes = [vp, ctypes.c_int64]
    L.axisgl_call_list.restype = ci
    _LIB = L
    return L


def available():
    return lib() is not None


def load_error():
    if _LIB is None and _LOAD_ERROR is None:
        lib()
    return _LOAD_ERROR


def new_handle(live=True):
    L = lib()
    if L is None:
        return None
    return L.axisgl_new(1 if live else 0)


def free_handle(handle):
    if handle is not None and lib() is not None:
        lib().axisgl_free(handle)


def take_string(ptr):
    L = lib()
    if ptr is None or L is None:
        return None
    try:
        return ctypes.string_at(ptr).decode("utf8")
    finally:
        L.axisgl_str_free(ptr)


def capture_json(handle):
    L = lib()
    if handle is None or L is None:
        return None
    return take_string(L.axisgl_capture_json(handle))


def state_from(w):
    a = (ctypes.c_double * STATE_LEN)()
    a[IDX_XMOUSE] = getattr(w, "xmouse", 0)
    a[IDX_YMOUSE] = getattr(w, "ymouse", 0)
    a[IDX_XCENTER] = w.xcenter
    a[IDX_YCENTER] = w.ycenter
    a[IDX_ZCENTER] = w.zcenter
    a[IDX_R_BACK] = w.r_back
    a[IDX_G_BACK] = w.g_back
    a[IDX_B_BACK] = w.b_back
    a[IDX_DISTANCE] = w.distance
    a[IDX_FOVY] = w.fovy
    a[IDX_NEAR] = w.near
    a[IDX_FAR] = w.far
    a[IDX_PERSPECTIVE] = 1.0 if w.perspective else 0.0
    a[IDX_LAT] = w.lat
    a[IDX_LON] = w.lon
    a[IDX_MINLAT] = w.minlat
    a[IDX_MAXLAT] = w.maxlat
    a[IDX_TOTALX] = getattr(w, "_totalx", 0.0)
    a[IDX_TOTALY] = getattr(w, "_totaly", 0.0)
    a[IDX_Y0] = getattr(w, "y0", 0.0)
    a[IDX_ORIGINAL_ZOOM] = getattr(w, "original_zoom", w.distance)
    a[IDX_MODELVIEW] = 1.0
    a[IDX_MODELVIEW + 5] = 1.0
    a[IDX_MODELVIEW + 10] = 1.0
    a[IDX_MODELVIEW + 15] = 1.0
    return a


def state_to(w, a):
    w.xmouse = a[IDX_XMOUSE]
    w.ymouse = a[IDX_YMOUSE]
    w.xcenter = a[IDX_XCENTER]
    w.ycenter = a[IDX_YCENTER]
    w.zcenter = a[IDX_ZCENTER]
    w.r_back = a[IDX_R_BACK]
    w.g_back = a[IDX_G_BACK]
    w.b_back = a[IDX_B_BACK]
    w.distance = a[IDX_DISTANCE]
    w.fovy = a[IDX_FOVY]
    w.near = a[IDX_NEAR]
    w.far = a[IDX_FAR]
    w.perspective = a[IDX_PERSPECTIVE] != 0.0
    w.lat = a[IDX_LAT]
    w.lon = a[IDX_LON]
    w.minlat = a[IDX_MINLAT]
    w.maxlat = a[IDX_MAXLAT]
    w._totalx = a[IDX_TOTALX]
    w._totaly = a[IDX_TOTALY]
    w.y0 = a[IDX_Y0]
    w.original_zoom = a[IDX_ORIGINAL_ZOOM]


_HANDLE = None


def handle():
    global _HANDLE
    if _HANDLE is None:
        _HANDLE = new_handle(True)
    return _HANDLE


def input_from(w, **kw):
    inp = NavInput()
    inp.width = w.winfo_width() if hasattr(w, "winfo_width") else 640
    inp.height = w.winfo_height() if hasattr(w, "winfo_height") else 480
    if hasattr(w, "extents_info"):
        mid, size = w.extents_info()
        for i in range(3):
            inp.extents[i] = mid[i]
            inp.extents[3 + i] = size[i]
    inp.is_lathe = 1 if (hasattr(w, "is_lathe") and w.is_lathe()) else 0
    return inp


def rotatef(angle, x, y, z):
    L = lib()
    if L is not None:
        L.axisgl_rotatef(handle(), float(angle), float(x), float(y), float(z))


def translatef(x, y, z):
    L = lib()
    if L is not None:
        L.axisgl_translatef(handle(), float(x), float(y), float(z))


def matrix_mode(mode):
    L = lib()
    if L is not None:
        L.axisgl_matrix_mode(handle(), int(mode))


def load_identity():
    L = lib()
    if L is not None:
        L.axisgl_load_identity(handle())


def viewport(x, y, w, h):
    L = lib()
    if L is not None:
        L.axisgl_viewport(handle(), int(x), int(y), int(w), int(h))


def clear_color(r, g, b, a):
    L = lib()
    if L is not None:
        L.axisgl_clear_color(handle(), float(r), float(g), float(b), float(a))


def clear(mask):
    L = lib()
    if L is not None:
        L.axisgl_clear(handle(), int(mask))


def push_matrix():
    L = lib()
    if L is not None:
        L.axisgl_push_matrix(handle())


def pop_matrix():
    L = lib()
    if L is not None:
        L.axisgl_pop_matrix(handle())


def flush():
    L = lib()
    if L is not None:
        L.axisgl_flush(handle())


def glu_perspective(fovy, aspect, near, far):
    L = lib()
    if L is not None:
        L.axisgl_glu_perspective(handle(), float(fovy), float(aspect), float(near), float(far))


def glu_look_at(*args):
    L = lib()
    if L is not None:
        L.axisgl_glu_look_at(handle(), *[float(a) for a in args])


def glu_project(x, y, z):
    L = lib()
    if L is None:
        return None
    out = (ctypes.c_double * 3)()
    L.axisgl_glu_project(handle(), float(x), float(y), float(z), out)
    return tuple(out)


def glu_unproject(x, y, z):
    L = lib()
    if L is None:
        return None
    out = (ctypes.c_double * 3)()
    L.axisgl_glu_unproject(handle(), float(x), float(y), float(z), out)
    return tuple(out)


def mult_matrixd(m):
    L = lib()
    if L is not None:
        if len(m) == 4:
            m = [v for row in m for v in row]
        if len(m) != 16:
            raise ValueError("Expected a 4 x 4 matrix")
        arr = (ctypes.c_double * 16)(*m)
        L.axisgl_mult_matrixd(handle(), arr)


def basic_lighting(ambient=(0.4, 0.4, 0.4), diffuse=(0.6, 0.6, 0.6), canon=False):
    L = lib()
    if L is not None:
        a = (ctypes.c_double * 3)(*ambient)
        d = (ctypes.c_double * 3)(*diffuse)
        L.axisgl_basic_lighting(handle(), a, d, 1 if canon else 0)


def get_doublev(pname):
    L = lib()
    if L is None:
        return None
    arr = (ctypes.c_double * 16)()
    L.axisgl_get_doublev(handle(), int(pname), arr)
    return [arr[i:i + 4] for i in range(0, 16, 4)]


def gen_lists(n):
    L = lib()
    return L.axisgl_gen_lists(handle(), int(n)) if L is not None else 0


def new_list(lst, mode):
    L = lib()
    if L is not None:
        L.axisgl_new_list(handle(), int(lst), int(mode))


def end_list():
    L = lib()
    if L is not None:
        L.axisgl_end_list(handle())


def delete_lists(base, count):
    L = lib()
    if L is not None:
        L.axisgl_delete_lists(handle(), int(base), int(count))


def call_list(lst):
    L = lib()
    if L is not None:
        L.axisgl_call_list(handle(), int(lst))
