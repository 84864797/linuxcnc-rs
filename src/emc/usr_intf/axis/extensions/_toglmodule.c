//    Copyright 2006-2009 Jeff Epler <jepler@unpythonic.net>
//
//    This program is free software; you can redistribute it and/or modify
//    it under the terms of the GNU General Public License as published by
//    the Free Software Foundation; either version 2 of the License, or
//    (at your option) any later version.
//
//    This program is distributed in the hope that it will be useful,
//    but WITHOUT ANY WARRANTY; without even the implied warranty of
//    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
//    GNU General Public License for more details.
//
//    You should have received a copy of the GNU General Public License
//    along with this program; if not, write to the Free Software
//    Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA.
#include <Python.h>
#include <emc/usr_intf/axis/extensions/togl.c>
#include <dlfcn.h>
#include <stdlib.h>
#include "axisgl_bridge.h"
static int first_time = 1;

axisgl_create_x11_fn axisgl_p_create_x11 = NULL;
axisgl_make_current_fn axisgl_p_make_current = NULL;
axisgl_swap_buffers_fn axisgl_p_swap_buffers = NULL;
axisgl_resize_fn axisgl_p_resize = NULL;
axisgl_destroy_fn axisgl_p_destroy = NULL;
AxisGlTkFns axisgl_tk_fns;

static Display *axisgl_tk_display(void *w) { return Tk_Display((Tk_Window)w); }
static int axisgl_tk_screen_number(void *w) { return Tk_ScreenNumber((Tk_Window)w); }
static unsigned long axisgl_tk_window_id(void *w) { return Tk_WindowId((Tk_Window)w); }
static int axisgl_tk_width(void *w) { return Tk_Width((Tk_Window)w); }
static int axisgl_tk_height(void *w) { return Tk_Height((Tk_Window)w); }
static Visual *axisgl_tk_visual(void *w) { return Tk_Visual((Tk_Window)w); }
static Colormap axisgl_tk_colormap(void *w) { return Tk_Colormap((Tk_Window)w); }
static void axisgl_tk_set_window_visual(void *w, Visual *v, int depth, Colormap c) {
    Tk_SetWindowVisual((Tk_Window)w, v, depth, c);
}

static void axisgl_load(void) {
    static int attempted = 0;
    const char *env = getenv("LINUXCNC_AXISGL");
    if (attempted || (env && strcmp(env, "0") == 0)) return;
    attempted = 1;
    void *h = dlopen("$ORIGIN/libaxisgl.so", RTLD_NOW | RTLD_LOCAL);
    if (!h) return;
    axisgl_p_create_x11 = (axisgl_create_x11_fn)dlsym(h, "axisgl_togl_create_x11");
    axisgl_p_make_current = (axisgl_make_current_fn)dlsym(h, "axisgl_togl_make_current");
    axisgl_p_swap_buffers = (axisgl_swap_buffers_fn)dlsym(h, "axisgl_togl_swap_buffers");
    axisgl_p_resize = (axisgl_resize_fn)dlsym(h, "axisgl_togl_resize");
    axisgl_p_destroy = (axisgl_destroy_fn)dlsym(h, "axisgl_togl_destroy");
    if (!axisgl_p_create_x11 || !axisgl_p_make_current || !axisgl_p_swap_buffers ||
        !axisgl_p_resize || !axisgl_p_destroy) {
        axisgl_p_create_x11 = NULL;
        axisgl_p_make_current = NULL;
        axisgl_p_swap_buffers = NULL;
        axisgl_p_resize = NULL;
        axisgl_p_destroy = NULL;
        dlclose(h);
        return;
    }
    axisgl_tk_fns.tk_display = axisgl_tk_display;
    axisgl_tk_fns.tk_screen_number = axisgl_tk_screen_number;
    axisgl_tk_fns.tk_window_id = axisgl_tk_window_id;
    axisgl_tk_fns.tk_width = axisgl_tk_width;
    axisgl_tk_fns.tk_height = axisgl_tk_height;
    axisgl_tk_fns.tk_visual = axisgl_tk_visual;
    axisgl_tk_fns.tk_colormap = axisgl_tk_colormap;
    axisgl_tk_fns.tk_set_window_visual = axisgl_tk_set_window_visual;
}

static Tcl_Interp *get_interpreter(PyObject *tkapp) {
    PyObject *interpaddrobj = PyObject_CallMethod(tkapp, "interpaddr", NULL);
    if(interpaddrobj == NULL) { return NULL; }
    void *interpaddr = PyLong_AsVoidPtr(interpaddrobj);
    Py_DECREF(interpaddrobj);
    if(interpaddr == (void*)-1) { return NULL; }
    return (Tcl_Interp*)interpaddr;
}

PyObject *install(PyObject *s, PyObject *arg) {
    axisgl_load();
    Tcl_Interp *trp = get_interpreter(arg);
    if(!trp) {
        PyErr_SetString(PyExc_TypeError, "get_interpreter() returned NULL");
        return NULL;
    }
    if (Tcl_InitStubs(trp, "8.1", 0) == NULL) 
    {
        PyErr_SetString(PyExc_RuntimeError, "Tcl_InitStubs returned NULL");
        return NULL;
    }
    if (Tk_InitStubs(trp, "8.1", 0) == NULL) 
    {
        PyErr_SetString(PyExc_RuntimeError, "Tk_InitStubs returned NULL");
        return NULL;
    }
    if (Tcl_PkgPresent(trp, "Togl", TOGL_VERSION, 0)) {
        Py_INCREF(Py_None);
        return Py_None;
    }
    if (Tcl_PkgProvide(trp, "Togl", TOGL_VERSION) != TCL_OK) {
        PyErr_Format(PyExc_RuntimeError, "Tcl_PkgProvide failed: %s", Tcl_GetStringResult(trp));
        return NULL;
    }

    Tcl_CreateCommand(trp, "togl", (Tcl_CmdProc *)Togl_Cmd,
                      (ClientData) Tk_MainWindow(trp), NULL);

    if(first_time) {
        Tcl_InitHashTable(&CommandTable, TCL_STRING_KEYS);
        first_time = 0;
    }

    Py_INCREF(Py_None);
    return Py_None;
}

PyMethodDef togl_methods[] = {
    {"install", (PyCFunction)install, METH_O, "install togl in a tkinter application"},
    {NULL}
};

static struct PyModuleDef togl_moduledef = {
    PyModuleDef_HEAD_INIT,
    "_togl",
    "togl extension for Tkinter",
    -1,
    togl_methods
};

PyMODINIT_FUNC PyInit__togl(void);
PyMODINIT_FUNC PyInit__togl(void)
{
    PyObject *m = PyModule_Create(&togl_moduledef);
    return m;
}
