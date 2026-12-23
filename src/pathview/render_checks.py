# SPDX-License-Identifier: GPL-2.0-or-later
"""Compare the stock and Rust preview through offscreen compatibility OpenGL."""
from ctypes import CDLL, RTLD_GLOBAL, c_float, c_uint

# OpenGLTk needs the GLX symbols even when the test context uses EGL.
CDLL("libGL.so.1", mode=RTLD_GLOBAL)
from OpenGL import EGL as e, GL as g
from OpenGL.raw.GL.VERSION.GL_1_0 import glFeedbackBuffer, glRenderMode, glSelectBuffer
import linuxcnc
from rs274 import glcanon

display = e.eglGetDisplay(e.EGL_DEFAULT_DISPLAY)
assert e.eglInitialize(display, None, None)
assert e.eglBindAPI(e.EGL_OPENGL_API)
configs = (e.EGLConfig * 1)()
n = e.EGLint()
attrs = (e.EGLint*5)(e.EGL_SURFACE_TYPE, e.EGL_PBUFFER_BIT, e.EGL_RENDERABLE_TYPE, e.EGL_OPENGL_BIT, e.EGL_NONE)
assert e.eglChooseConfig(display, attrs, configs, 1, n) and n.value
config = configs[0]
surface = e.eglCreatePbufferSurface(display, config, (e.EGLint*5)(e.EGL_WIDTH,64,e.EGL_HEIGHT,64,e.EGL_NONE))
context = e.eglCreateContext(display, config, e.EGL_NO_CONTEXT, None)
assert e.eglMakeCurrent(display, surface, surface, context)
g.glViewport(0, 0, 64, 64)
g.glMatrixMode(g.GL_PROJECTION)
g.glLoadIdentity()
g.glOrtho(-10, 10, -10, 10, -10, 10)
g.glMatrixMode(g.GL_MODELVIEW)

def collect(draw, selection):
    if selection:
        result = (c_uint * 1024)()
        glSelectBuffer(len(result), result)
        glRenderMode(g.GL_SELECT)
        g.glInitNames()
        g.glPushName(0)
        draw()
        hits = glRenderMode(g.GL_RENDER)
        assert hits > 0
        records = []
        index = 0
        for _ in range(hits):
            names = result[index]
            records.append(tuple(result[index+3:index+3+names]))
            index += 3 + names
        return records
    result = (c_float * 4096)()
    glFeedbackBuffer(len(result), g.GL_3D_COLOR, result)
    glRenderMode(g.GL_FEEDBACK)
    draw()
    count = glRenderMode(g.GL_RENDER)
    assert count > 0
    return tuple(result[:count])

class Canon(glcanon.GLCanon):
    def is_lathe(self): return False

def point(x, z, a, u):
    return (x, .3, z, a, 19., 12., u, .25, 0.)


a = point(.7, .1, 0., .1)
b = point(.9, .5, 93., .2)
c = point(1.2, 0., -25., .5)
rows = [(41, a, b, 1., (0.,)*3), (42, b, c, 1., (0.,)*3)]
geometry = "XYZ-ACU"
linuxcnc.gui_respect_offsets("XYZACU", 1)
linuxcnc.gui_rot_offsets(.15,.23,.12)
canon = Canon({"selected": (1., .2, .3)}, geometry)
assert getattr(canon.feed, "native_draw", None), "Rust drawing must be enabled"
assert hasattr(linuxcnc, "gui_preview_rotation"), "Build the updated LinuxCNC Python module"
assert hasattr(canon.feed.lib, "pv_draw_geometry")
assert hasattr(canon.feed.lib, "pv_draw_dwells")
assert hasattr(canon.feed.lib, "pv_highlight")
for row in rows:
    canon.feed.append(row)
canon.feed.seal()
canon.dwells.extend([(41,(.1,.2,.3),.2,.4,.6,0), (42,(.4,.5,.6),0.,.2,.4,2)])
for draw_geometry in (geometry, "UV"):
    for selection in (0, 1):
        stock = collect(lambda: linuxcnc.draw_lines(draw_geometry, rows, selection), selection)
        rust = collect(lambda: canon.draw_lines(canon.feed, selection, geometry=draw_geometry), selection)
        assert stock == rust, (draw_geometry, selection, len(stock), len(rust))
for selection in (0, 1):
    stock = collect(lambda: linuxcnc.draw_dwells(geometry, canon.dwells, .5, selection, 0), selection)
    rust = collect(lambda: canon.draw_dwells(canon.dwells, .5, selection), selection)
    assert stock == rust
stock = Canon(canon.colors, geometry)
stock.feed = rows
stock.dwells[:] = canon.dwells
centers = []
def highlight(c):
    centers.append(c.highlight(41, geometry))
assert collect(lambda: highlight(stock), 0) == collect(lambda: highlight(canon), 0)
assert centers[0] == centers[1]
assert g.glGetError() == g.GL_NO_ERROR
print("GL feedback and selection match for rotary/UV lines, dwells and highlighted line", g.glGetString(g.GL_RENDERER))
e.eglMakeCurrent(display, e.EGL_NO_SURFACE, e.EGL_NO_SURFACE, e.EGL_NO_CONTEXT)
e.eglDestroyContext(display, context)
e.eglDestroySurface(display, surface)
e.eglTerminate(display)
