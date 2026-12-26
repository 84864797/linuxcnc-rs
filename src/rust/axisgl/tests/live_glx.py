"""Run against a built _togl and libaxisgl with GLX and a disposable display."""
import ctypes
import tkinter
import math
import axisgl
import glnav
import _togl
from OpenGL import GL
from rs274.OpenGLTk import Togl

root = tkinter.Tk()
for _ in range(3):
    widget = Togl(root, width=128, height=128, rgba=True, double=True, depth=True)
    widget.pack()
    root.update()
    widget.makecurrent()
    assert ctypes.c_void_p.in_dll(ctypes.CDLL(_togl.__file__), "axisgl_p_create_x11").value
    assert GL.glGetString(GL.GL_VERSION)
    axisgl.viewport(0, 0, 128, 128)
    for mode in (GL.GL_PROJECTION, GL.GL_MODELVIEW):
        axisgl.matrix_mode(mode)
        axisgl.load_identity()
    point = (0.25, -0.5, 0.125)
    window = axisgl.glu_project(*point)
    assert math.dist(window, (80, 32, 0.5625)) < 1e-8, window
    assert math.dist(axisgl.glu_unproject(*window), point) < 1e-8
    base = axisgl.gen_lists(1)
    assert base > 0
    axisgl.new_list(base, GL.GL_COMPILE)
    GL.glLoadName(42)
    GL.glBegin(GL.GL_POINTS)
    GL.glVertex3f(0, 0, 0)
    GL.glEnd()
    axisgl.end_list()
    line = ctypes.c_int64(-1)
    axisgl.lib().axisgl_select(axisgl.handle(), 64, 64, 0, 0, base, ctypes.byref(line))
    assert line.value == 42, line.value
    axisgl.delete_lists(base, 1)
    axisgl.translatef(1, 2, 3)
    glnav.glTranslateScene(None, 1, 3, 1, 1, 2)
    assert axisgl.get_doublev(GL.GL_MODELVIEW_MATRIX)[3] == [3, 3, 3, 1]
    for i in range(100):
        axisgl.push_matrix()
        axisgl.translatef(i, 1, 2)
        axisgl.pop_matrix()
    assert axisgl.capture_json(axisgl.handle()) == "[]"
    assert GL.glGetError() == GL.GL_NO_ERROR
    widget.swapbuffers()
    widget.destroy()
    root.update()
root.destroy()
print("GLX window, projection, picking and matrix tests passed")
