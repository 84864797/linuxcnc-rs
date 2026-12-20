# SPDX-License-Identifier: GPL-2.0-or-later
import ctypes as C
import sys
from pathlib import Path

def log(*a):
    print("[PathView2910]",*a,file=sys.stderr,flush=True)

def native():
    lib=C.CDLL(str(Path(__file__).resolve().parent/"libpathview_cache.so"))
    lib.pv_create.restype=C.c_void_p
    lib.pv_create.argtypes=[]
    lib.pv_copy.argtypes=[C.c_void_p,C.c_int,C.c_int,C.c_int]
    lib.pv_copy.restype=C.c_int
    lib.pv_free.argtypes=[C.c_void_p]
    lib.pv_free.restype=None
    return lib

class Cache:
    def __init__(self,g,lib):
        self.g,self.lib=g,lib
        self.ptr=self.key=None
        self.skip=False
        self.hits=self.misses=0

    def close(self):
        if self.ptr:
            self.lib.pv_free(self.ptr)
            self.ptr=None
        self.key=None

    def stop(self,reason):
        self.skip=True
        log("original drawing:",reason)
        self.close()

    def signature(self,v,ids):
        g=self.g
        if v.canon is None or getattr(v.canon,'is_foam',False) or v.get_grid_size() or v.get_program_alpha():
            return None
        x,y,w,h=map(int,g.glGetIntegerv(g.GL_VIEWPORT))
        if x or y or w<=0 or h<=0 or g.glIsEnabled(g.GL_SCISSOR_TEST): return None
        if not self.ptr:
            if int(g.glGetString(g.GL_VERSION).split(b".")[0])<3:
                raise RuntimeError("OpenGL 3 or higher required")
            self.ptr=self.lib.pv_create()
            if not self.ptr: raise RuntimeError("GLX unavailable")
        from array import array
        def raw(k):
            val=g.glGetDoublev(k)
            return val.tobytes() if hasattr(val,'tobytes') else array('d',[val]).tobytes()
        state=tuple(raw(k) for k in (
            g.GL_PROJECTION_MATRIX,g.GL_MODELVIEW_MATRIX,g.GL_COLOR_CLEAR_VALUE,
            g.GL_DEPTH_RANGE,g.GL_DEPTH_CLEAR_VALUE))
        return (w,h,ids,state,g.glIsEnabled(g.GL_DEPTH_TEST),int(g.glGetIntegerv(g.GL_DEPTH_FUNC)))

    def draw(self,v,ids):
        g=self.g
        key=None
        if not self.skip:
            try:
                key=self.signature(v,ids)
                if key is not None and key==self.key:
                    if self.lib.pv_copy(self.ptr,key[0],key[1],1):
                        self.hits+=1
                        if self.hits in (1,10,100) or self.hits%1000==0:
                            log("hits",self.hits,"captures",self.misses)
                        return
                    self.stop("restore unavailable")
            except Exception as err:
                self.stop(err)
        self.key=None
        for i in ids: g.glCallList(i)
        if not self.skip and key is not None:
            try:
                if self.lib.pv_copy(self.ptr,key[0],key[1],0):
                    self.key=key
                    self.misses+=1
                    if self.misses==1: log("captured",key[:2])
                else: self.stop("unsupported framebuffer or GL error")
            except Exception as err: self.stop(err)


def program(view, ids):
    if not hasattr(view, "_pathview"):
        try:
            from OpenGL import GL
            import weakref
            view._pathview = Cache(GL, native())
            finalizer = weakref.finalize(view, view._pathview.close)
            finalizer.atexit = False
            log("enabled for", type(view).__name__)
        except Exception as exc:
            log("original drawing:", exc)
            view._pathview = None
    cache = view._pathview
    if cache is None:
        return False
    cache.g.glPushAttrib(cache.g.GL_CURRENT_BIT | cache.g.GL_LINE_BIT)
    try:
        cache.draw(view, ids)
    finally:
        cache.g.glPopAttrib()
    return True
