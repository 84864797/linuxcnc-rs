#!/usr/bin/env python3
"""Generate differential reference traces from the original Python AXIS GL code.

Run with LINUXCNC_AXISGL=0 so the unmodified Python implementation is used.
The JSON output is the oracle for the Rust axisgl differential tests.
"""
import json
import math
import os
import sys

os.environ["LINUXCNC_AXISGL"] = "0"
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../.."))
sys.path[:0] = [os.path.join(ROOT, "lib/python"), os.path.join(ROOT, "lib/python/rs274")]

import OpenGL.GL as GL
import OpenGL.GLU as GLU

# Constants matching OpenGL headers.
GL_MODELVIEW = 0x1700
GL_PROJECTION = 0x1701
GL_MODELVIEW_MATRIX = 0x0BA6
GL_PROJECTION_MATRIX = 0x0BA7
GL_VIEWPORT = 0x0BA2
GL_MATRIX_MODE = 0x0BA3
GL_SELECT = 0x4702
GL_RENDER = 0x1C00
GL_LIGHT0 = 0x4000
GL_POSITION = 0x1203
GL_AMBIENT = 0x1200
GL_DIFFUSE = 0x1201
GL_FRONT_AND_BACK = 0x0408
GL_AMBIENT_AND_DIFFUSE = 0x1603
GL_LIGHTING = 0x0B50
GL_DEPTH_TEST = 0x0B71
GL_LESS = 0x0201
GL_COLOR_BUFFER_BIT = 0x4000
GL_DEPTH_BUFFER_BIT = 0x0100
GL_COMPILE = 0x1300

TRACE = []
RECORDING = True


def ident():
    return [1.0, 0.0, 0.0, 0.0,
            0.0, 1.0, 0.0, 0.0,
            0.0, 0.0, 1.0, 0.0,
            0.0, 0.0, 0.0, 1.0]


def mul(a, b):
    out = [0.0] * 16
    for i in range(4):
        for j in range(4):
            out[i * 4 + j] = sum(a[k * 4 + j] * b[i * 4 + k] for k in range(4))
    return out


def translation(x, y, z):
    m = ident()
    m[12], m[13], m[14] = x, y, z
    return m


def rotation(angle, x, y, z):
    length = math.sqrt(x * x + y * y + z * z)
    if length == 0.0:
        return ident()
    x, y, z = x / length, y / length, z / length
    r = angle * math.pi / 180.0
    c, s = math.cos(r), math.sin(r)
    t = 1.0 - c
    return [
        t * x * x + c, t * x * y - s * z, t * x * z + s * y, 0.0,
        t * x * y + s * z, t * y * y + c, t * y * z - s * x, 0.0,
        t * x * z - s * y, t * y * z + s * x, t * z * z + c, 0.0,
        0.0, 0.0, 0.0, 1.0,
    ]


class State:
    def __init__(self):
        self.mode = GL_MODELVIEW
        self.stacks = {GL_MODELVIEW: [ident()], GL_PROJECTION: [ident()]}
        self.viewport = [0, 0, 640, 480]
        self.dlists = {}
        self.next_list = 1
        self.hits = []
        self.matrix_mode_calls = 0


S = State()


def record(name, *args):
    if not RECORDING:
        return
    TRACE.append([name, [float(a) if isinstance(a, (int, float)) and not isinstance(a, bool)
                         else a for a in args]])


def current():
    return S.stacks[S.mode][-1]


def glLoadIdentity():
    record("glLoadIdentity")
    S.stacks[S.mode][-1] = ident()


def glMatrixMode(mode):
    record("glMatrixMode", mode)
    S.mode = int(mode)


def glPushMatrix():
    record("glPushMatrix")
    S.stacks[S.mode].append(current()[:])


def glPopMatrix():
    record("glPopMatrix")
    S.stacks[S.mode].pop()


def glTranslatef(x, y, z):
    record("glTranslatef", x, y, z)
    S.stacks[S.mode][-1] = mul(current(), translation(x, y, z))


def glRotatef(angle, x, y, z):
    record("glRotatef", angle, x, y, z)
    S.stacks[S.mode][-1] = mul(current(), rotation(angle, x, y, z))


def flatten(m):
    if len(m) == 4 and isinstance(m[0], (list, tuple)):
        return [v for row in m for v in row]
    return list(m)


def glMultMatrixd(m):
    flat = flatten(m)
    record("glMultMatrixd", *flat)
    S.stacks[S.mode][-1] = mul(current(), flat)


def glGetDoublev(pname):
    record("glGetDoublev", pname)
    m = ident()
    if pname == GL_MODELVIEW_MATRIX:
        m = S.stacks[GL_MODELVIEW][-1][:]
    elif pname == GL_PROJECTION_MATRIX:
        m = S.stacks[GL_PROJECTION][-1][:]
    return [m[0:4], m[4:8], m[8:12], m[12:16]]


def glGetIntegerv(pname):
    record("glGetIntegerv", pname)
    if pname == GL_VIEWPORT:
        return S.viewport[:]
    return S.mode


def glGenLists(n):
    record("glGenLists", n)
    base = S.next_list
    S.next_list += n
    return base


def glNewList(lst, mode):
    record("glNewList", lst, mode)


def glEndList():
    record("glEndList")


def glCallList(lst):
    record("glCallList", lst)


def glDeleteLists(base, count):
    record("glDeleteLists", base, count)


def glRenderMode(mode):
    record("glRenderMode", mode)
    if mode == GL_RENDER:
        hits = S.hits
        S.hits = []
        return hits
    return 0


def glGetInteger(pname):
    record("glGetInteger", pname)
    return S.mode


def make_stub(name, retval=None):
    def f(*args, **kwargs):
        record(name, *args)
        return retval
    return f


# Install the recorder into PyOpenGL modules.
for name in dir(GL):
    if name.startswith("gl") and callable(getattr(GL, name)):
        setattr(GL, name, make_stub(name))
for name in dir(GLU):
    if name.startswith("glu") and callable(getattr(GLU, name)):
        setattr(GLU, name, make_stub(name))

GL.glLoadIdentity = glLoadIdentity
GL.glMatrixMode = glMatrixMode
GL.glPushMatrix = glPushMatrix
GL.glPopMatrix = glPopMatrix
GL.glTranslatef = glTranslatef
GL.glRotatef = glRotatef
GL.glMultMatrixd = glMultMatrixd
GL.glGetDoublev = glGetDoublev
GL.glGetIntegerv = glGetIntegerv
GL.glGetInteger = glGetInteger
GL.glGenLists = glGenLists
GL.glNewList = glNewList
GL.glEndList = glEndList
GL.glCallList = glCallList
GL.glDeleteLists = glDeleteLists
GL.glRenderMode = glRenderMode
GL.glSelectBuffer = make_stub("glSelectBuffer")
GL.glInitNames = make_stub("glInitNames")
GL.glPushName = make_stub("glPushName")
GL.glLoadName = make_stub("glLoadName")
GL.glViewport = make_stub("glViewport")
GL.glClearColor = make_stub("glClearColor")
GL.glClear = make_stub("glClear")
GL.glFlush = make_stub("glFlush")
GL.glDepthFunc = make_stub("glDepthFunc")
GL.glEnable = make_stub("glEnable")
GL.glLightfv = make_stub("glLightfv")
GL.glMaterialfv = make_stub("glMaterialfv")
GL.glLineWidth = make_stub("glLineWidth")
GL.glColor3f = make_stub("glColor3f")
GL.glVertex3f = make_stub("glVertex3f")
GL.glBegin = make_stub("glBegin")
GL.glEnd = make_stub("glEnd")
GL.glPushAttrib = make_stub("glPushAttrib")
GL.glPopAttrib = make_stub("glPopAttrib")
GL.glBlendFunc = make_stub("glBlendFunc")
GL.glPixelStorei = make_stub("glPixelStorei")
GL.glBitmap = make_stub("glBitmap")
GL.glDrawPixels = make_stub("glDrawPixels")
GL.glPixelZoom = make_stub("glPixelZoom")
def gluPerspective(fovy, aspect, znear, zfar):
    record("gluPerspective", fovy, aspect, znear, zfar)
    f = 1.0 / math.tan(fovy * math.pi / 360.0)
    m = [0.0] * 16
    m[0] = f / aspect
    m[5] = f
    m[10] = (zfar + znear) / (znear - zfar)
    m[11] = -1.0
    m[14] = 2.0 * zfar * znear / (znear - zfar)
    S.stacks[S.mode][-1] = mul(current(), m)


def gluLookAt(ex, ey, ez, cx, cy, cz, ux, uy, uz):
    record("gluLookAt", ex, ey, ez, cx, cy, cz, ux, uy, uz)
    def sub(a, b): return [a[i] - b[i] for i in range(3)]
    def cross(a, b): return [a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]]
    def norm(a):
        l = math.sqrt(sum(x*x for x in a))
        return [x / l for x in a]
    def dot(a, b): return sum(a[i]*b[i] for i in range(3))
    f = norm(sub([cx, cy, cz], [ex, ey, ez]))
    s = norm(cross(f, [ux, uy, uz]))
    u = cross(s, f)
    eye = [ex, ey, ez]
    m = [
        s[0], u[0], -f[0], 0.0,
        s[1], u[1], -f[1], 0.0,
        s[2], u[2], -f[2], 0.0,
        -dot(s, eye), -dot(u, eye), dot(f, eye), 1.0,
    ]
    S.stacks[S.mode][-1] = mul(current(), m)


def gluPickMatrix(x, y, width, height, viewport):
    record("gluPickMatrix", x, y, width, height, list(viewport))
    vp_w, vp_h = viewport[2], viewport[3]
    sx = (vp_w - 2.0 * (x - viewport[0])) / width
    sy = (vp_h - 2.0 * (y - viewport[1])) / height
    m = mul(translation(sx, sy, 0.0), [width/vp_w,0,0,0, 0,height/vp_h,0,0, 0,0,1,0, 0,0,0,1])
    S.stacks[S.mode][-1] = mul(current(), m)


GLU.gluPerspective = gluPerspective
GLU.gluLookAt = gluLookAt
GLU.gluPickMatrix = gluPickMatrix
GLU.gluProject = make_stub("gluProject", (100.0, 200.0, 0.5))
GLU.gluUnProject = make_stub("gluUnProject", (1.0, 2.0, 3.0))

import glnav
import rs274.glcanon as glcanon
import rs274.OpenGLTk as OpenGLTk


class FakeHit:
    def __init__(self, near, far, names):
        self.near = near
        self.far = far
        self.names = names


class FakeWidget:
    """Minimal Tk widget surface for exercising the real Python GL paths."""
    def __init__(self, width=640, height=480):
        self.width = width
        self.height = height
        self.calls = []
        self.initialised = 1
        self.r_back, self.g_back, self.b_back = 0.0, 0.0, 0.0
        self.fovy, self.near, self.far = 30.0, 0.1, 1000.0
        self.xcenter = self.ycenter = self.zcenter = 0.0
        self.distance = 5.0
        self.lat = 0.0
        self.lon = 0.0
        self.minlat, self.maxlat = -90.0, 90.0
        self.xmouse = self.ymouse = 0
        self._totalx = self._totaly = 0.0
        self.perspective = False
        self.rotation_vectors = [(1., 0., 0.), (0., 0., 1.)]

    def winfo_width(self):
        return self.width

    def winfo_height(self):
        return self.height

    def activate(self):
        self.calls.append("activate")

    def swapbuffers(self):
        record("swapbuffers")

    def _redraw(self):
        self.calls.append("redraw")

    def redraw(self):
        record("redraw")

    def update_idletasks(self):
        pass

    def tk(self):
        return self

    def call(self, *args):
        self.calls.append(args)


def run_case(name, fn):
    global RECORDING
    RECORDING = True
    TRACE.clear()
    S.mode = GL_MODELVIEW
    S.stacks = {GL_MODELVIEW: [ident()], GL_PROJECTION: [ident()]}
    S.viewport = [0, 0, 640, 480]
    S.dlists = {}
    S.next_list = 1
    S.hits = []
    fn()
    RECORDING = False
    return {
        "name": name,
        "trace": TRACE[:],
        "modelview": S.stacks[GL_MODELVIEW][-1][:],
        "projection": S.stacks[GL_PROJECTION][-1][:],
    }


cases = []


# 1. Navigation math: glRotateScene and glTranslateScene.
def nav_rotate():
    w = FakeWidget()
    w.lat = 12.0
    w.lon = 34.0
    glnav.glRotateScene(w, 0.5, 1.0, 2.0, 3.0, 120, 90, 40, 60)
    assert (w.lat, w.lon) == (27.0, 74.0)


def nav_rotate_snap():
    w = FakeWidget()
    w.lat = 88.5
    w.lon = 359.5
    glnav.glRotateScene(w, 0.5, 0.0, 0.0, 0.0, 10, 10, 0, 0)
    glnav.glRotateScene(w, 0.5, 0.0, 0.0, 0.0, -40, -40, 0, 0)


def nav_translate():
    w = FakeWidget()
    glnav.glTranslateScene(w, 0.25, 110, 80, 30, 50)


def nav_zoom_and_views():
    w = FakeWidget()
    base = glnav.GlNavBase.__new__(glnav.GlNavBase)
    glnav.GlNavBase.__init__(base)
    base.activate = lambda: None
    base._redraw = lambda: None
    base.winfo_width = lambda: 640
    base.winfo_height = lambda: 480
    base.extents_info = lambda: ([1.0, 2.0, 3.0], [10.0, 20.0, 30.0])
    base.is_lathe = lambda: False
    base.recordMouse(10, 20)
    base.zoomin()
    base.zoomout()
    base.startZoom(50)
    base.continueZoom(70)
    base.set_zoom_distance(7.5)
    base.set_viewangle(-30.0, 45.0, 1)
    base.rotate(60, 40)
    base.translate(70, 55)
    class _Event:
        y = 60
    glnav.event = _Event()
    base.scale(80, 60)
    base.set_view_z()
    base.set_view_x()
    base.set_view_y()
    base.set_view_y2()
    base.set_view_z2()
    base.set_view_p()
    base.reset()


# 2. Frame emission: OpenGLTk.Opengl.tkRedraw.
def frame_redraw():
    W = FakeWidget()
    # Use the real tkRedraw implementation via the class, with fake widget state.
    fn = OpenGLTk.Opengl.tkRedraw
    fn(W)
    assert W.calls == ["activate", "activate"]

    class WithRedraw(FakeWidget):
        def redraw(self):
            record("redraw")
            GL.glCallList(7)

    W2 = WithRedraw(800, 600)
    fn(W2)


# 3. Selection picking: GlCanonDraw.select.
def make_canon(show_rapids):
    class Canon:
        def __init__(self):
            self.show_rapids = show_rapids

        def draw(self, for_selection, no_traverse):
            record("canon_draw", for_selection, no_traverse)
            GL.glCallList(10 if for_selection else 20)
            GL.glBegin(0x0001)
            GL.glLoadName(17 if no_traverse else 23)
            GL.glVertex3f(0.5, 0.25, 0.125)
            GL.glEnd()
    return Canon()


def select_hits():
    draw = glcanon.GlCanonDraw
    obj = draw.__new__(draw)
    obj.canon = make_canon(True)
    obj._dlists = {"select_rapids": (11, 1), "select_norapids": (12, 1)}
    obj.select_buffer_size = 100
    obj.highlight_line = None
    obj.get_show_rapids = lambda: True
    obj.set_highlight_line = lambda line: record("set_highlight_line", -1 if line is None else line)
    S.hits = [FakeHit(0.4, 0.4, [23]), FakeHit(0.2, 0.2, [17]), FakeHit(0.3, 0.3, [42])]
    obj.select(120, 200)
    obj._dlists.clear()


def select_empty():
    draw = glcanon.GlCanonDraw
    obj = draw.__new__(draw)
    obj.canon = make_canon(False)
    obj._dlists = {"select_rapids": (11, 1), "select_norapids": (12, 1)}
    obj.select_buffer_size = 100
    obj.get_show_rapids = lambda: False
    obj.set_highlight_line = lambda line: record("set_highlight_line", -1 if line is None else line)
    S.hits = []
    obj.select(10, 20)
    obj._dlists.clear()


# 4. Display-list cache and highlight list.
def display_lists():
    draw = glcanon.GlCanonDraw
    obj = draw.__new__(draw)
    obj._dlists = {}
    obj.canon = None
    obj.highlight_line = None
    obj.get_highlight_line = lambda: obj.highlight_line
    obj.update_highlight_variable = lambda line: setattr(obj, "highlight_line", line)
    obj.set_centerpoint = lambda x, y, z: record("set_centerpoint", x, y, z)
    obj.is_foam = lambda: False
    obj.get_geometry = lambda: "XYZ"
    obj.set_highlight_line(5)
    obj.set_highlight_line(5)
    obj.stale_dlist("program_rapids")
    obj.stale_dlist("missing")


cases.append(run_case("nav_rotate", nav_rotate))
cases.append(run_case("nav_rotate_snap", nav_rotate_snap))
cases.append(run_case("nav_translate", nav_translate))
cases.append(run_case("nav_zoom_and_views", nav_zoom_and_views))
cases.append(run_case("frame_redraw", frame_redraw))
cases.append(run_case("select_hits", select_hits))
cases.append(run_case("select_empty", select_empty))
cases.append(run_case("display_lists", display_lists))

out = os.path.join(os.path.dirname(__file__), "reference_trace.json")
with open(out, "w") as f:
    json.dump(cases, f, indent=1, sort_keys=True)
print("wrote", out, "cases:", len(cases), "calls:", sum(len(c["trace"]) for c in cases))
