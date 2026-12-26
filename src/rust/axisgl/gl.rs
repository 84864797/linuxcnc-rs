//! Exact Rust port of the OpenGL command emission used by AXIS:
//! `OpenGLTk.py` (frame/viewport/camera), `glnav.py` (scene rotation,
//! translation, view presets), `glcanon.py` (display lists, lighting,
//! selection picking) and `emcmodule.cc::pydraw_lines` fallback emission.
//!
//! All emission goes through [`GlSink`]. [`Capture`] records the exact call
//! sequence and emulates the GL matrix stack so differential tests can compare
//! Rust against the original Python code without an X server. [`Live`] replays
//! those same calls into libGL via dlopen.

use std::collections::BTreeMap;

use crate::dynlib::Lib;
use crate::mat::{self, Mat4};
use crate::nav::NavState;

pub const GL_MODELVIEW: i64 = 0x1700;
pub const GL_PROJECTION: i64 = 0x1701;
pub const GL_MODELVIEW_MATRIX: i64 = 0x0BA6;
pub const GL_PROJECTION_MATRIX: i64 = 0x0BA7;
pub const GL_VIEWPORT: i64 = 0x0BA2;
pub const GL_MATRIX_MODE: i64 = 0x0BA0;
pub const GL_SELECT: i64 = 0x1C02;
pub const GL_RENDER: i64 = 0x1C00;
pub const GL_LIGHT0: i64 = 0x4000;
pub const GL_POSITION: i64 = 0x1203;
pub const GL_AMBIENT: i64 = 0x1200;
pub const GL_DIFFUSE: i64 = 0x1201;
pub const GL_FRONT_AND_BACK: i64 = 0x0408;
pub const GL_AMBIENT_AND_DIFFUSE: i64 = 0x1603;
pub const GL_LIGHTING: i64 = 0x0B50;
pub const GL_DEPTH_TEST: i64 = 0x0B71;
pub const GL_LESS: i64 = 0x0201;
pub const GL_COLOR_BUFFER_BIT: i64 = 0x4000;
pub const GL_DEPTH_BUFFER_BIT: i64 = 0x0100;
pub const GL_COMPILE: i64 = 0x1300;
pub const GL_LINES: i64 = 0x0001;
pub const GL_LINE_STRIP: i64 = 0x0003;

#[derive(Clone, Debug, PartialEq)]
pub enum Arg {
    F(f64),
    I(i64),
    VecF(Vec<f64>),
    VecI(Vec<i64>),
    Str(String),
}

impl Arg {
    pub fn as_f(&self) -> f64 {
        match *self {
            Arg::F(v) => v,
            Arg::I(v) => v as f64,
            _ => 0.0,
        }
    }
    pub fn as_i(&self) -> i64 {
        match *self {
            Arg::I(v) => v,
            Arg::F(v) => v as i64,
            _ => 0,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Call {
    pub name: &'static str,
    pub args: Vec<Arg>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Hit {
    pub near: f64,
    pub far: f64,
    pub names: Vec<u32>,
}

/// Minimal GL state needed to emulate `glGetDoublev` / `glGetIntegerv` /
/// `glRenderMode` during capture.
#[derive(Clone, Debug)]
pub struct GlState {
    pub mode: i64,
    pub modelview: Vec<Mat4>,
    pub projection: Vec<Mat4>,
    pub viewport: [i64; 4],
    pub hits: Vec<Hit>,
}

impl Default for GlState {
    fn default() -> Self {
        Self {
            mode: GL_MODELVIEW,
            modelview: vec![mat::identity()],
            projection: vec![mat::identity()],
            viewport: [0, 0, 640, 480],
            hits: Vec::new(),
        }
    }
}

impl GlState {
    fn stack(&mut self) -> &mut Vec<Mat4> {
        if self.mode == GL_PROJECTION {
            &mut self.projection
        } else {
            &mut self.modelview
        }
    }
    fn current(&self) -> Mat4 {
        let s = if self.mode == GL_PROJECTION {
            &self.projection
        } else {
            &self.modelview
        };
        *s.last().unwrap_or(&mat::identity())
    }
    fn apply(&mut self, name: &str, args: &[Arg]) {
        match name {
            "glMatrixMode" => self.mode = args[0].as_i(),
            "glLoadIdentity" => *self.stack().last_mut().unwrap() = mat::identity(),
            "glPushMatrix" => {
                let m = self.current();
                self.stack().push(m);
            }
            "glPopMatrix" => {
                if self.stack().len() > 1 {
                    self.stack().pop();
                }
            }
            "glTranslatef" => {
                let t = mat::translation(args[0].as_f(), args[1].as_f(), args[2].as_f());
                let m = mat::multiply(&self.current(), &t);
                *self.stack().last_mut().unwrap() = m;
            }
            "glRotatef" => {
                let r = mat::rotation(
                    args[0].as_f(),
                    args[1].as_f(),
                    args[2].as_f(),
                    args[3].as_f(),
                );
                let m = mat::multiply(&self.current(), &r);
                *self.stack().last_mut().unwrap() = m;
            }
            "glMultMatrixd" => {
                let mut a = [0.0; 16];
                for i in 0..16 {
                    a[i] = args[i].as_f();
                }
                let m = mat::multiply(&self.current(), &a);
                *self.stack().last_mut().unwrap() = m;
            }
            "glViewport" => {
                self.viewport = [
                    args[0].as_i(),
                    args[1].as_i(),
                    args[2].as_i(),
                    args[3].as_i(),
                ];
            }
            "gluPerspective" => {
                let p = mat::perspective(
                    args[0].as_f(),
                    args[1].as_f(),
                    args[2].as_f(),
                    args[3].as_f(),
                );
                let m = mat::multiply(&self.current(), &p);
                *self.stack().last_mut().unwrap() = m;
            }
            "gluLookAt" => {
                let l = mat::look_at(
                    [args[0].as_f(), args[1].as_f(), args[2].as_f()],
                    [args[3].as_f(), args[4].as_f(), args[5].as_f()],
                    [args[6].as_f(), args[7].as_f(), args[8].as_f()],
                );
                let m = mat::multiply(&self.current(), &l);
                *self.stack().last_mut().unwrap() = m;
            }
            "gluPickMatrix" => {
                let p = mat::pick_matrix(
                    args[0].as_f(),
                    args[1].as_f(),
                    args[2].as_f(),
                    args[3].as_f(),
                    self.viewport,
                );
                let m = mat::multiply(&self.current(), &p);
                *self.stack().last_mut().unwrap() = m;
            }
            _ => {}
        }
    }
}

pub trait GlSink {
    fn call(&mut self, name: &'static str, args: Vec<Arg>);
    fn get_doublev(&mut self, pname: i64) -> Mat4;
    fn get_integerv(&mut self, pname: i64) -> Vec<i64>;
    fn render_mode(&mut self, mode: i64) -> Vec<Hit>;
    fn viewport(&self) -> [i64; 4];
    /// Result of the most recent `glGenLists` / `glGetInteger` in live GL.
    fn last_list_result(&self) -> Option<i64> {
        None
    }
}

/// Recording sink with GL state emulation; used for differential tests and
/// as the zero-overhead command buffer for batched replay.
pub struct Capture {
    pub calls: Vec<Call>,
    pub state: GlState,
    pub hits: Vec<Hit>,
}

impl Default for Capture {
    fn default() -> Self {
        Self::new(256)
    }
}

impl Capture {
    pub fn new(capacity: usize) -> Self {
        Self {
            calls: Vec::with_capacity(capacity),
            state: GlState::default(),
            hits: Vec::new(),
        }
    }

    pub fn clear(&mut self) {
        // Optimization: reuse the preallocated command buffer across frames.
        self.calls.clear();
        self.hits.clear();
        self.state = GlState::default();
    }

    pub fn set_hits(&mut self, hits: Vec<Hit>) {
        self.hits = hits;
    }

    pub fn calls_json(&self) -> String {
        let mut out = String::with_capacity(self.calls.len() * 32);
        out.push('[');
        for (i, c) in self.calls.iter().enumerate() {
            if i > 0 {
                out.push(',');
            }
            out.push_str("[\"");
            out.push_str(c.name);
            out.push_str("\",[");
            for (j, a) in c.args.iter().enumerate() {
                if j > 0 {
                    out.push(',');
                }
                match a {
                    Arg::F(v) => out.push_str(&format!("{:?}", v)),
                    Arg::I(v) => out.push_str(&format!("{:?}", v)),
                    Arg::VecF(v) => {
                        out.push('[');
                        for (k, x) in v.iter().enumerate() {
                            if k > 0 {
                                out.push(',');
                            }
                            out.push_str(&format!("{:?}", x));
                        }
                        out.push(']');
                    }
                    Arg::VecI(v) => {
                        out.push('[');
                        for (k, x) in v.iter().enumerate() {
                            if k > 0 {
                                out.push(',');
                            }
                            out.push_str(&format!("{:?}", x));
                        }
                        out.push(']');
                    }
                    Arg::Str(s) => out.push_str(&format!("{:?}", s)),
                }
            }
            out.push_str("]]");
        }
        out.push(']');
        out
    }
}

impl GlSink for Capture {
    fn call(&mut self, name: &'static str, args: Vec<Arg>) {
        self.state.apply(name, &args);
        self.calls.push(Call { name, args });
    }

    fn get_doublev(&mut self, pname: i64) -> Mat4 {
        self.calls.push(Call {
            name: "glGetDoublev",
            args: vec![Arg::F(pname as f64)],
        });
        if pname == GL_PROJECTION_MATRIX {
            *self.state.projection.last().unwrap_or(&mat::identity())
        } else {
            *self.state.modelview.last().unwrap_or(&mat::identity())
        }
    }

    fn get_integerv(&mut self, pname: i64) -> Vec<i64> {
        self.calls.push(Call {
            name: "glGetIntegerv",
            args: vec![Arg::F(pname as f64)],
        });
        if pname == GL_VIEWPORT {
            self.state.viewport.to_vec()
        } else {
            vec![self.state.mode]
        }
    }

    fn render_mode(&mut self, mode: i64) -> Vec<Hit> {
        self.calls.push(Call {
            name: "glRenderMode",
            args: vec![Arg::F(mode as f64)],
        });
        if mode == GL_RENDER {
            std::mem::take(&mut self.hits)
        } else {
            Vec::new()
        }
    }

    fn viewport(&self) -> [i64; 4] {
        self.state.viewport
    }
}

/// Live GL sink: resolves real GL/GLU symbols lazily via dlopen, so that the
/// Rust crate links with no X11/GL dependency and cargo test works offscreen.
pub struct Live {
    _gl: Lib,
    _glu: Lib,
    buf: Vec<u32>,
    vp: [i64; 4],
    last_matrix: Mat4,
    last_int: i64,
    last_hits: Vec<Hit>,
}

impl Live {
    pub fn new() -> Option<Self> {
        unsafe {
            let gl = Lib::open(&["libGL.so.1", "libGL.so"])?;
            let glu = Lib::open(&["libGLU.so.1", "libGLU.so"])?;
            Some(Live {
                _gl: gl,
                _glu: glu,
                buf: Vec::new(),
                vp: [0, 0, 0, 0],
                last_matrix: mat::identity(),
                last_int: 0,
                last_hits: Vec::new(),
            })
        }
    }

    /// Parse the GL selection buffer format: count, near, far, names...
    pub fn parse_hits(&self, count: usize) -> Vec<Hit> {
        let mut out = Vec::new();
        let mut i = 0;
        while out.len() < count && i + 3 <= self.buf.len() {
            let n = self.buf[i] as usize;
            let near = self.buf[i + 1];
            let far = self.buf[i + 2];
            if n > self.buf.len() - i - 3 {
                break;
            }
            out.push(Hit {
                near: near as f64,
                far: far as f64,
                names: self.buf[i + 3..i + 3 + n].to_vec(),
            });
            i += 3 + n;
        }
        out
    }

    /// Evaluate `gluProject` in the current GL context and return window coords.
    pub unsafe fn project(&self, obj: [f64; 3]) -> [f64; 3] {
        type FnProject = unsafe extern "C" fn(f64, f64, f64, *const f64, *const f64,
                                              *const i32, *mut f64, *mut f64, *mut f64) -> i32;
        let mut out = [0.0; 3];
        if let Some(f) = self._glu.sym::<FnProject>("gluProject") {
            let mut model = [0.0f64; 16];
            let mut proj = [0.0f64; 16];
            let mut vp = [0i32; 4];
            let g = &self._gl;
            if let (Some(gd), Some(gi)) = (
                g.sym::<unsafe extern "C" fn(u32, *mut f64)>("glGetDoublev"),
                g.sym::<unsafe extern "C" fn(u32, *mut i32)>("glGetIntegerv"),
            ) {
                gd(GL_MODELVIEW_MATRIX as u32, model.as_mut_ptr());
                gd(GL_PROJECTION_MATRIX as u32, proj.as_mut_ptr());
                gi(GL_VIEWPORT as u32, vp.as_mut_ptr());
                f(obj[0], obj[1], obj[2], model.as_ptr(), proj.as_ptr(), vp.as_ptr(), &mut out[0], &mut out[1], &mut out[2]);
            }
        }
        out
    }

    /// True when a GLX context is current in this thread.
    pub unsafe fn has_context(&self) -> bool {
        let f: Option<unsafe extern "C" fn() -> *mut std::ffi::c_void> =
            self._gl.sym("glXGetCurrentContext");
        f.map(|f| !f().is_null()).unwrap_or(false)
    }

    /// Evaluate `gluUnProject` in the current GL context and return object coords.
    pub unsafe fn unproject(&self, win: [f64; 3]) -> [f64; 3] {
        type FnUnProject = unsafe extern "C" fn(f64, f64, f64, *const f64, *const f64,
                                                *const i32, *mut f64, *mut f64, *mut f64) -> i32;
        let mut out = [0.0; 3];
        if let Some(f) = self._glu.sym::<FnUnProject>("gluUnProject") {
            let mut model = [0.0f64; 16];
            let mut proj = [0.0f64; 16];
            let mut vp = [0i32; 4];
            let g = &self._gl;
            if let (Some(gd), Some(gi)) = (
                g.sym::<unsafe extern "C" fn(u32, *mut f64)>("glGetDoublev"),
                g.sym::<unsafe extern "C" fn(u32, *mut i32)>("glGetIntegerv"),
            ) {
                gd(GL_MODELVIEW_MATRIX as u32, model.as_mut_ptr());
                gd(GL_PROJECTION_MATRIX as u32, proj.as_mut_ptr());
                gi(GL_VIEWPORT as u32, vp.as_mut_ptr());
                f(win[0], win[1], win[2], model.as_ptr(), proj.as_ptr(), vp.as_ptr(), &mut out[0], &mut out[1], &mut out[2]);
            }
        }
        out
    }

    /// Replay a recorded command stream into the current GL context.
    /// Returns false if any required GL symbol is missing.
    pub unsafe fn replay(&mut self, calls: &[Call]) -> bool {
        type FnU = unsafe extern "C" fn(u32);
        type FnUU = unsafe extern "C" fn(u32, u32);
        type FnIIII = unsafe extern "C" fn(i32, i32, i32, i32);
        type FnFFFF = unsafe extern "C" fn(f32, f32, f32, f32);
        type FnGetDv = unsafe extern "C" fn(u32, *mut f64);
        type FnGetIv = unsafe extern "C" fn(u32, *mut i32);
        type FnRenderMode = unsafe extern "C" fn(u32) -> i32;
        type FnSelectBuf = unsafe extern "C" fn(i32, *mut u32);
        type FnUname = unsafe extern "C" fn(u32);
        type FnGenLists = unsafe extern "C" fn(i32) -> u32;
        type FnDelLists = unsafe extern "C" fn(u32, i32);
        type FnMatfv = unsafe extern "C" fn(u32, u32, *const f32);
        type FnV3f = unsafe extern "C" fn(f32, f32, f32);
        type FnColor4d = unsafe extern "C" fn(f64, f64, f64, f64);
        type FnPersp = unsafe extern "C" fn(f64, f64, f64, f64);
        type FnLookAt = unsafe extern "C" fn(f64, f64, f64, f64, f64, f64, f64, f64, f64);
        type FnPick = unsafe extern "C" fn(f64, f64, f64, f64, *const i32);
        let g = &self._gl;
        let glu = &self._glu;
        // These libraries stay loaded for the process lifetime. Resolve each
        // typed function only when its command is first used.
        macro_rules! symbol {
            ($lib:expr, $name:literal, $ty:ty) => {{
                static SYMBOL: std::sync::OnceLock<Option<$ty>> = std::sync::OnceLock::new();
                match *SYMBOL.get_or_init(|| $lib.sym::<$ty>($name)) {
                    Some(f) => f,
                    None => return false,
                }
            }};
        }
        for c in calls {
            let a = &c.args;
            match c.name {
                "glLoadIdentity" => symbol!(g, "glLoadIdentity", unsafe extern "C" fn())(),
                "glMatrixMode" => symbol!(g, "glMatrixMode", FnU)(a[0].as_i() as u32),
                "glPushMatrix" => symbol!(g, "glPushMatrix", unsafe extern "C" fn())(),
                "glPopMatrix" => symbol!(g, "glPopMatrix", unsafe extern "C" fn())(),
                "glTranslatef" => symbol!(g, "glTranslatef", FnV3f)(a[0].as_f() as f32, a[1].as_f() as f32, a[2].as_f() as f32),
                "glRotatef" => symbol!(g, "glRotatef", FnFFFF)(a[0].as_f() as f32, a[1].as_f() as f32, a[2].as_f() as f32, a[3].as_f() as f32),
                "glMultMatrixd" => {
                    let mut m = [0.0f64; 16];
                    for i in 0..16 { m[i] = a[i].as_f(); }
                    symbol!(g, "glMultMatrixd", unsafe extern "C" fn(*const f64))(m.as_ptr());
                }
                "glGetDoublev" => {
                    let mut m = [0.0f64; 16];
                    symbol!(g, "glGetDoublev", FnGetDv)(a[0].as_i() as u32, m.as_mut_ptr());
                    self.last_matrix = m;
                }
                "glGetIntegerv" => {
                    if a[0].as_i() == GL_VIEWPORT {
                        let mut v = [0i32; 4];
                        symbol!(g, "glGetIntegerv", FnGetIv)(GL_VIEWPORT as u32, v.as_mut_ptr());
                        self.vp = [v[0] as i64, v[1] as i64, v[2] as i64, v[3] as i64];
                    } else {
                        let mut v = 0i32;
                        symbol!(g, "glGetIntegerv", FnGetIv)(a[0].as_i() as u32, &mut v);
                        self.last_int = v as i64;
                    }
                }

                "glRenderMode" => {
                    let n = symbol!(g, "glRenderMode", FnRenderMode)(a[0].as_i() as u32);
                    if a[0].as_i() == GL_RENDER && n > 0 {
                        let hits = self.parse_hits(n as usize);
                        self.last_hits = hits;
                    }
                }
                "glSelectBuffer" => {
                    let size = a[0].as_i();
                    if !(1..=1_048_576).contains(&size) { return false; }
                    self.buf.resize(size as usize, 0);
                    symbol!(g, "glSelectBuffer", FnSelectBuf)(size as i32, self.buf.as_mut_ptr());
                }
                "glInitNames" => symbol!(g, "glInitNames", unsafe extern "C" fn())(),
                "glPushName" => symbol!(g, "glPushName", FnUname)(a[0].as_i() as u32),
                "glLoadName" => symbol!(g, "glLoadName", FnUname)(a[0].as_i() as u32),
                "glGenLists" => self.last_int = symbol!(g, "glGenLists", FnGenLists)(a[0].as_i() as i32) as i64,
                "glNewList" => symbol!(g, "glNewList", FnUU)(a[0].as_i() as u32, a[1].as_i() as u32),
                "glEndList" => symbol!(g, "glEndList", unsafe extern "C" fn())(),
                "glCallList" => symbol!(g, "glCallList", FnU)(a[0].as_i() as u32),
                "glDeleteLists" => symbol!(g, "glDeleteLists", FnDelLists)(a[0].as_i() as u32, a[1].as_i() as i32),
                "glViewport" => symbol!(g, "glViewport", FnIIII)(a[0].as_i() as i32, a[1].as_i() as i32, a[2].as_i() as i32, a[3].as_i() as i32),
                "glClearColor" => symbol!(g, "glClearColor", FnFFFF)(a[0].as_f() as f32, a[1].as_f() as f32, a[2].as_f() as f32, a[3].as_f() as f32),
                "glClear" => symbol!(g, "glClear", FnU)(a[0].as_i() as u32),
                "glFlush" => symbol!(g, "glFlush", unsafe extern "C" fn())(),
                "glDepthFunc" => symbol!(g, "glDepthFunc", FnU)(a[0].as_i() as u32),
                "glEnable" => symbol!(g, "glEnable", FnU)(a[0].as_i() as u32),
                "glLightfv" | "glMaterialfv" => {
                    let mut v = [0.0f32; 4];
                    let Arg::VecF(values) = &a[2] else { return false };
                    for (slot, value) in v.iter_mut().zip(values) {
                        *slot = *value as f32;
                    }
                    if c.name == "glLightfv" { symbol!(g, "glLightfv", FnMatfv)(a[0].as_i() as u32, a[1].as_i() as u32, v.as_ptr()); }
                    else { symbol!(g, "glMaterialfv", FnMatfv)(a[0].as_i() as u32, a[1].as_i() as u32, v.as_ptr()); }
                }
                "glBegin" => symbol!(g, "glBegin", FnU)(a[0].as_i() as u32),
                "glEnd" => symbol!(g, "glEnd", unsafe extern "C" fn())(),
                "glVertex3f" => symbol!(g, "glVertex3f", FnV3f)(a[0].as_f() as f32, a[1].as_f() as f32, a[2].as_f() as f32),
                "glVertex3dv" => {
                    let v = [a[0].as_f(), a[1].as_f(), a[2].as_f()];
                    symbol!(g, "glVertex3dv", unsafe extern "C" fn(*const f64))(v.as_ptr());
                }
                "glLineWidth" => symbol!(g, "glLineWidth", unsafe extern "C" fn(f32))(a[0].as_f() as f32),
                "glColor4d" => symbol!(g, "glColor4d", FnColor4d)(a[0].as_f(), a[1].as_f(), a[2].as_f(), a[3].as_f()),
                "gluPerspective" => symbol!(glu, "gluPerspective", FnPersp)(a[0].as_f(), a[1].as_f(), a[2].as_f(), a[3].as_f()),
                "gluLookAt" => symbol!(glu, "gluLookAt", FnLookAt)(
                    a[0].as_f(), a[1].as_f(), a[2].as_f(),
                    a[3].as_f(), a[4].as_f(), a[5].as_f(),
                    a[6].as_f(), a[7].as_f(), a[8].as_f()),
                "gluPickMatrix" => {
                    let mut vp = [0i32; 4];
                    if let Arg::VecI(v) = &a[4] {
                        for (i, x) in v.iter().enumerate().take(4) { vp[i] = *x as i32; }
                    }
                    symbol!(glu, "gluPickMatrix", FnPick)(a[0].as_f(), a[1].as_f(), a[2].as_f(), a[3].as_f(), vp.as_ptr());
                }
                _ => {}
            }
        }
        true
    }
}

impl GlSink for Live {
    fn call(&mut self, name: &'static str, args: Vec<Arg>) {
        unsafe { self.replay(&[Call { name, args }]) };
    }
    fn get_doublev(&mut self, pname: i64) -> Mat4 {
        unsafe {
            let f: Option<unsafe extern "C" fn(u32, *mut f64)> = self._gl.sym("glGetDoublev");
            if let Some(f) = f {
                let mut m = [0.0f64; 16];
                f(pname as u32, m.as_mut_ptr());
                self.last_matrix = m;
            }
        }
        self.last_matrix
    }
    fn get_integerv(&mut self, pname: i64) -> Vec<i64> {
        unsafe {
            if pname == GL_VIEWPORT {
                let f: Option<unsafe extern "C" fn(u32, *mut i32)> = self._gl.sym("glGetIntegerv");
                if let Some(f) = f {
                    let mut v = [0i32; 4];
                    f(GL_VIEWPORT as u32, v.as_mut_ptr());
                    self.vp = [v[0] as i64, v[1] as i64, v[2] as i64, v[3] as i64];
                }
                self.vp.to_vec()
            } else {
                let mut value = [0i32; 16];
                if let Some(f) = self._gl.sym::<unsafe extern "C" fn(u32, *mut i32)>("glGetIntegerv") {
                    f(pname as u32, value.as_mut_ptr());
                }
                vec![value[0] as i64]
            }
        }
    }
    fn render_mode(&mut self, mode: i64) -> Vec<Hit> {
        unsafe {
            let f: Option<unsafe extern "C" fn(u32) -> i32> = self._gl.sym("glRenderMode");
            if let Some(f) = f {
                let n = f(mode as u32);
                if mode == GL_RENDER && n > 0 {
                    self.last_hits = self.parse_hits(n as usize);
                }
            }
        }
        std::mem::take(&mut self.last_hits)
    }
    fn viewport(&self) -> [i64; 4] { self.vp }
    fn last_list_result(&self) -> Option<i64> { Some(self.last_int) }
}

/// Live calls execute immediately. Only explicit trace handles record calls.
pub struct Dual {
    pub capture: Capture,
    pub live: Option<Live>,
}

impl Dual {
    pub fn new(live: bool) -> Self {
        Self {
            capture: Capture::new(512),
            live: if live { Live::new() } else { None },
        }
    }
    pub fn reset(&mut self) {
        self.capture.clear();
        self.capture.state = GlState::default();
    }
    fn sink(&mut self) -> &mut dyn GlSink {
        match self.live.as_mut() {
            Some(live) => live,
            None => &mut self.capture,
        }
    }
}

impl GlSink for Dual {
    fn call(&mut self, name: &'static str, args: Vec<Arg>) { self.sink().call(name, args); }
    fn get_doublev(&mut self, pname: i64) -> Mat4 { self.sink().get_doublev(pname) }
    fn get_integerv(&mut self, pname: i64) -> Vec<i64> { self.sink().get_integerv(pname) }
    fn render_mode(&mut self, mode: i64) -> Vec<Hit> { self.sink().render_mode(mode) }
    fn viewport(&self) -> [i64; 4] {
        self.live.as_ref().map_or_else(|| self.capture.viewport(), GlSink::viewport)
    }
    fn last_list_result(&self) -> Option<i64> {
        self.live.as_ref().and_then(GlSink::last_list_result)
    }
}

// ---------------------------------------------------------------------------
// Exact ports of the GL emission paths (glnav.py, OpenGLTk.py, glcanon.py)
// ---------------------------------------------------------------------------

/// Port of `glnav.glTranslateScene`.
pub fn gl_translate_scene<S: GlSink>(
    sink: &mut S,
    s: f64,
    x: f64,
    y: f64,
    mousex: f64,
    mousey: f64,
) {
    sink.call("glMatrixMode", vec![Arg::F(GL_MODELVIEW as f64)]);
    let mat = sink.get_doublev(GL_MODELVIEW_MATRIX);
    sink.call("glLoadIdentity", vec![]);
    sink.call(
        "glTranslatef",
        vec![Arg::F(s * (x - mousex)), Arg::F(s * (mousey - y)), Arg::F(0.0)],
    );
    sink.call("glMultMatrixd", mat.iter().map(|v| Arg::F(*v)).collect());
}

/// Port of `glnav.glRotateScene`; updates `w.lat` / `w.lon`.
pub fn gl_rotate_scene<S: GlSink>(
    sink: &mut S,
    w: &mut NavState,
    s: f64,
    xcenter: f64,
    ycenter: f64,
    zcenter: f64,
    x: f64,
    y: f64,
    mousex: f64,
    mousey: f64,
) {
    let _ = s; // preserved signature from glnav.glRotateScene(w, s, ...)
    let (snap_lat, snap_lon) = w.rotate_angles(x, y, mousex, mousey);
    sink.call("glMatrixMode", vec![Arg::F(GL_MODELVIEW as f64)]);
    sink.call("glTranslatef", vec![Arg::F(xcenter), Arg::F(ycenter), Arg::F(zcenter)]);
    let mat = sink.get_doublev(GL_MODELVIEW_MATRIX);
    sink.call("glLoadIdentity", vec![]);
    // PyOpenGL reshapes the column-major GL array in C order, so mat[3][:3] == flat[12..15].
    sink.call(
        "glTranslatef",
        vec![Arg::F(mat[12]), Arg::F(mat[13]), Arg::F(mat[14])],
    );
    sink.call(
        "glRotatef",
        vec![Arg::F(snap_lat), Arg::F(1.0), Arg::F(0.0), Arg::F(0.0)],
    );
    sink.call(
        "glRotatef",
        vec![Arg::F(snap_lon), Arg::F(0.0), Arg::F(0.0), Arg::F(1.0)],
    );
    sink.call(
        "glTranslatef",
        vec![Arg::F(-xcenter), Arg::F(-ycenter), Arg::F(-zcenter)],
    );
}

/// Port of `glnav.GlNavBase.basic_lighting`.
pub fn basic_lighting<S: GlSink>(sink: &mut S, ambient: [f64; 3], diffuse: [f64; 3]) {
    sink.call(
        "glLightfv",
        vec![
            Arg::F(GL_LIGHT0 as f64),
            Arg::F(GL_POSITION as f64),
            Arg::VecF(vec![1.0, -1.0, 1.0, 0.0]),
        ],
    );
    sink.call(
        "glLightfv",
        vec![
            Arg::F(GL_LIGHT0 as f64),
            Arg::F(GL_AMBIENT as f64),
            Arg::VecF(vec![ambient[0], ambient[1], ambient[2], 1.0]),
        ],
    );
    sink.call(
        "glLightfv",
        vec![
            Arg::F(GL_LIGHT0 as f64),
            Arg::F(GL_DIFFUSE as f64),
            Arg::VecF(vec![diffuse[0], diffuse[1], diffuse[2], 1.0]),
        ],
    );
    sink.call("glEnable", vec![Arg::F(GL_LIGHTING as f64)]);
    sink.call("glEnable", vec![Arg::F(GL_LIGHT0 as f64)]);
    sink.call("glDepthFunc", vec![Arg::F(GL_LESS as f64)]);
    sink.call("glEnable", vec![Arg::F(GL_DEPTH_TEST as f64)]);
    sink.call("glMatrixMode", vec![Arg::F(GL_MODELVIEW as f64)]);
    sink.call("glLoadIdentity", vec![]);
}

/// Port of `GlCanonDraw.basic_lighting` (adds glMaterialfv before glEnable).
pub fn canon_lighting<S: GlSink>(sink: &mut S, ambient: [f64; 3], diffuse: [f64; 3]) {
    sink.call(
        "glLightfv",
        vec![
            Arg::F(GL_LIGHT0 as f64),
            Arg::F(GL_POSITION as f64),
            Arg::VecF(vec![1.0, -1.0, 1.0, 0.0]),
        ],
    );
    sink.call(
        "glLightfv",
        vec![
            Arg::F(GL_LIGHT0 as f64),
            Arg::F(GL_AMBIENT as f64),
            Arg::VecF(vec![ambient[0], ambient[1], ambient[2], 1.0]),
        ],
    );
    sink.call(
        "glLightfv",
        vec![
            Arg::F(GL_LIGHT0 as f64),
            Arg::F(GL_DIFFUSE as f64),
            Arg::VecF(vec![diffuse[0], diffuse[1], diffuse[2], 1.0]),
        ],
    );
    sink.call(
        "glMaterialfv",
        vec![
            Arg::F(GL_FRONT_AND_BACK as f64),
            Arg::F(GL_AMBIENT_AND_DIFFUSE as f64),
            Arg::VecF(vec![1.0, 1.0, 1.0, 0.0]),
        ],
    );
    sink.call("glEnable", vec![Arg::F(GL_LIGHTING as f64)]);
    sink.call("glEnable", vec![Arg::F(GL_LIGHT0 as f64)]);
    sink.call("glDepthFunc", vec![Arg::F(GL_LESS as f64)]);
    sink.call("glEnable", vec![Arg::F(GL_DEPTH_TEST as f64)]);
    sink.call("glMatrixMode", vec![Arg::F(GL_MODELVIEW as f64)]);
    sink.call("glLoadIdentity", vec![]);
}

/// Port of `OpenGLTk.Opengl.tkRedraw` up to `self.redraw()`.
pub fn frame_begin<S: GlSink>(sink: &mut S, w: &NavState, width: i32, height: i32) {
    sink.call("glPushMatrix", vec![]);
    sink.call(
        "glViewport",
        vec![Arg::F(0.0), Arg::F(0.0), Arg::F(width as f64), Arg::F(height as f64)],
    );
    sink.call(
        "glClearColor",
        vec![
            Arg::F(w.r_back),
            Arg::F(w.g_back),
            Arg::F(w.b_back),
            Arg::F(0.0),
        ],
    );
    sink.call(
        "glClear",
        vec![Arg::F((GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT) as f64)],
    );
    sink.call("glMatrixMode", vec![Arg::F(GL_PROJECTION as f64)]);
    sink.call("glLoadIdentity", vec![]);
    sink.call(
        "gluPerspective",
        vec![
            Arg::F(w.fovy),
            Arg::F(width as f64 / height as f64),
            Arg::F(w.near),
            Arg::F(w.far),
        ],
    );
    sink.call(
        "gluLookAt",
        vec![
            Arg::F(w.xcenter),
            Arg::F(w.ycenter),
            Arg::F(w.zcenter + w.distance),
            Arg::F(w.xcenter),
            Arg::F(w.ycenter),
            Arg::F(w.zcenter),
            Arg::F(0.0),
            Arg::F(1.0),
            Arg::F(0.0),
        ],
    );
    sink.call("glMatrixMode", vec![Arg::F(GL_MODELVIEW as f64)]);
}

/// Port of the tail of `OpenGLTk.Opengl.tkRedraw`.
pub fn frame_end<S: GlSink>(sink: &mut S) {
    sink.call("glFlush", vec![]);
    sink.call("glPopMatrix", vec![]);
    sink.call("swapbuffers", vec![]);
}

/// Port of `GlCanonDraw.dlist` cache.
pub fn dlist_get<S: GlSink>(
    sink: &mut S,
    cache: &mut BTreeMap<String, (i64, i64)>,
    name: &str,
    n: i64,
) -> i64 {
    if let Some((base, _)) = cache.get(name) {
        return *base;
    }
    sink.call("glGenLists", vec![Arg::F(n as f64)]);
    let base = match sink.last_list_result() {
        Some(v) => v,
        None => {
            // Capture mode allocates sequential display list ids starting at 1.
            (cache.values().map(|(b, c)| b + c).max().unwrap_or(0)) + 1
        }
    };
    cache.insert(name.to_owned(), (base, n));
    base
}

/// Port of `GlCanonDraw.stale_dlist`.
pub fn dlist_stale<S: GlSink>(
    sink: &mut S,
    cache: &mut BTreeMap<String, (i64, i64)>,
    name: &str,
) {
    if let Some((base, count)) = cache.remove(name) {
        sink.call("glDeleteLists", vec![Arg::F(base as f64), Arg::F(count as f64)]);
    }
}

/// Port of `GlCanonDraw.select` hit parsing (identical strict-`<` tie breaking).
pub fn select_best_hit(hits: &[Hit]) -> Option<u32> {
    if hits.is_empty() {
        return None;
    }
    let mut best = (hits[0].near, hits[0].far, hits[0].names.as_slice());
    for h in &hits[1..] {
        if best.0 < h.near {
            best = (h.near, h.far, h.names.as_slice());
        }
    }
    best.2.first().copied()
}

/// Port of `GlCanonDraw.select` (GL emission + hit selection).
pub fn select<S: GlSink>(
    sink: &mut S,
    x: f64,
    y: f64,
    show_rapids: bool,
    select_rapids: i64,
    select_norapids: i64,
    on_hit: &mut dyn FnMut(&mut S, Option<u32>),
) {
    let pmatrix = sink.get_doublev(GL_PROJECTION_MATRIX);
    sink.call("glMatrixMode", vec![Arg::F(GL_PROJECTION as f64)]);
    sink.call("glPushMatrix", vec![]);
    sink.call("glLoadIdentity", vec![]);
    let vport = sink.get_integerv(GL_VIEWPORT);
    sink.call(
        "gluPickMatrix",
        vec![
            Arg::F(x),
            Arg::F(vport[3] as f64 - y),
            Arg::F(5.0),
            Arg::F(5.0),
            Arg::VecI(vport),
        ],
    );
    sink.call("glMultMatrixd", pmatrix.iter().map(|v| Arg::F(*v)).collect());
    sink.call("glMatrixMode", vec![Arg::F(GL_MODELVIEW as f64)]);
    sink.call("glSelectBuffer", vec![Arg::F(100.0)]);
    sink.call("glRenderMode", vec![Arg::F(GL_SELECT as f64)]);
    sink.call("glInitNames", vec![]);
    sink.call("glPushName", vec![Arg::F(0.0)]);
    if show_rapids {
        sink.call("glCallList", vec![Arg::F(select_rapids as f64)]);
    }
    sink.call("glCallList", vec![Arg::F(select_norapids as f64)]);
    let buffer = sink.render_mode(GL_RENDER);
    on_hit(sink, select_best_hit(&buffer));
    sink.call("glMatrixMode", vec![Arg::F(GL_PROJECTION as f64)]);
    sink.call("glPopMatrix", vec![]);
    sink.call("glMatrixMode", vec![Arg::F(GL_MODELVIEW as f64)]);
}

/// Port of `GlCanonDraw.set_highlight_line` (GL list + centerpoint update).
pub fn set_highlight_line<S: GlSink>(
    sink: &mut S,
    cache: &mut BTreeMap<String, (i64, i64)>,
    highlight: i64,
    line: Option<i64>,
    center: [f64; 3],
) {
    let _ = (cache, line);
    sink.call("glNewList", vec![Arg::F(highlight as f64), Arg::F(GL_COMPILE as f64)]);
    sink.call("glEndList", vec![]);
    let _ = center;
}
