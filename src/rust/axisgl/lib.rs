//! AXIS GL migration: GLX window/context creation, OpenGL emission and
//! mouse navigation logic, ported from Togl C / OpenGLTk.py / glnav.py /
//! glcanon.py / axis.py without changing their observable logic.
//!
//! The C ABI in this crate is consumed by `_toglmodule.c` / `togl.c` and
//! `lib/python/axisgl.py`.

pub mod dynlib;
pub mod gl;
pub mod glx;
pub mod mat;
pub mod nav;
pub mod views;

use std::collections::BTreeMap;
use std::ffi::{c_char, CString};

use gl::{Arg, Dual, GlSink, Hit};
use nav::{NavState, SelectPrime, STATE_LEN};
use views::ViewHost;

pub const OP_ROTATE: i32 = 1;
pub const OP_TRANSLATE: i32 = 2;
pub const OP_SCALE: i32 = 3;
pub const OP_ZOOMIN: i32 = 4;
pub const OP_ZOOMOUT: i32 = 5;
pub const OP_CONTINUE_ZOOM: i32 = 6;
pub const OP_SET_VIEWANGLE: i32 = 7;
pub const OP_RESET: i32 = 8;
pub const OP_SET_EYEPOINT: i32 = 9;
pub const OP_SET_EYEPOINT_FROM_EXTENTS: i32 = 10;
pub const OP_SET_VIEW_X: i32 = 11;
pub const OP_SET_VIEW_Y: i32 = 12;
pub const OP_SET_VIEW_Y2: i32 = 13;
pub const OP_SET_VIEW_Z: i32 = 14;
pub const OP_SET_VIEW_Z2: i32 = 15;
pub const OP_SET_VIEW_P: i32 = 16;
pub const OP_SET_BACKGROUND: i32 = 17;
pub const OP_SET_CENTERPOINT: i32 = 18;
pub const OP_SET_ZOOM_DISTANCE: i32 = 19;

/// Plain-data host values collected by Python before calling Rust, avoiding
/// Python->Rust->Python re-entrant callback complexity.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct NavInput {
    pub width: i32,
    pub height: i32,
    pub extents: [f64; 6],
    pub is_lathe: i32,
    pub project: [f64; 3],
    pub unproject: [f64; 3],
    pub x: f64,
    pub y: f64,
    pub mousex: f64,
    pub mousey: f64,
    pub event_y: f64,
    pub lat: f64,
    pub lon: f64,
    pub forcerotate: i32,
    pub e1: f64,
    pub e2: f64,
    pub r: f64,
    pub g: f64,
    pub b: f64,
}

impl Default for NavInput {
    fn default() -> Self {
        Self {
            width: 640, height: 480, extents: [0.0; 6], is_lathe: 0,
            project: [0.0; 3], unproject: [0.0; 3],
            x: 0.0, y: 0.0, mousex: 0.0, mousey: 0.0, event_y: 0.0,
            lat: 0.0, lon: 0.0, forcerotate: 0,
            e1: 0.0, e2: 0.0, r: 0.0, g: 0.0, b: 0.0,
        }
    }
}

struct StaticHost {
    input: NavInput,
}

impl ViewHost for StaticHost {
    fn winfo_width(&self) -> i32 { self.input.width }
    fn winfo_height(&self) -> i32 { self.input.height }
    fn extents_info(&self) -> ([f64; 3], [f64; 3]) {
        let e = self.input.extents;
        ([e[0], e[1], e[2]], [e[3], e[4], e[5]])
    }
    fn is_lathe(&self) -> bool { self.input.is_lathe != 0 }
    fn activate(&mut self) {}
    fn redraw(&mut self) {}
    fn project(&self, _obj_c: [f64; 3]) -> [f64; 3] { self.input.project }
    fn unproject(&self, _p: [f64; 3]) -> [f64; 3] { self.input.unproject }
}

pub struct AxisGl {
    pub dual: Dual,
    pub dlists: BTreeMap<String, (i64, i64)>,
    pub select_prime: SelectPrime,
    pub last_hit: Option<u32>,
}

impl AxisGl {
    pub fn new(live: bool) -> Self {
        Self {
            dual: Dual::new(live),
            dlists: BTreeMap::new(),
            select_prime: SelectPrime::default(),
            last_hit: None,
        }
    }


}

#[no_mangle]
pub unsafe extern "C" fn axisgl_new(live: i32) -> *mut AxisGl {
    let handle = AxisGl::new(live != 0);
    if live != 0 && handle.dual.live.is_none() { return std::ptr::null_mut(); }
    Box::into_raw(Box::new(handle))
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_free(ptr: *mut AxisGl) {
    if !ptr.is_null() {
        drop(Box::from_raw(ptr));
    }
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_str_free(ptr: *mut c_char) {
    if !ptr.is_null() {
        drop(CString::from_raw(ptr));
    }
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_capture_json(ptr: *mut AxisGl) -> *mut c_char {
    if ptr.is_null() {
        return std::ptr::null_mut();
    }
    match CString::new((*ptr).dual.capture.calls_json()) {
        Ok(s) => s.into_raw(),
        Err(_) => std::ptr::null_mut(),
    }
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_reset_capture(ptr: *mut AxisGl) {
    if !ptr.is_null() {
        (*ptr).dual.reset();
    }
}

/// Set synthetic selection hits (used by offscreen differential tests).
#[no_mangle]
pub unsafe extern "C" fn axisgl_set_hits(ptr: *mut AxisGl, hits_json: *const c_char) -> i32 {
    if ptr.is_null() || hits_json.is_null() {
        return 0;
    }
    let text = match crate::dynlib::cstr(hits_json) {
        Some(s) => s,
        None => return 0,
    };
    // Minimal JSON parser for [[near,far,[names...]],...].
    let hits = parse_hits_json(&text);
    (*ptr).dual.capture.set_hits(hits);
    1
}

fn parse_hits_json(s: &str) -> Vec<Hit> {
    let mut out = Vec::new();
    let mut rest = s.trim();
    if !rest.starts_with('[') { return out; }
    rest = &rest[1..];
    while let Some(start) = rest.find('[') {
        let sub = &rest[start..];
        let mut nums = Vec::new();
        let mut cur = String::new();
        for ch in sub.chars() {
            if ch == '[' { continue; }
            if ch == ']' {
                if !cur.is_empty() {
                    nums.push(cur.parse::<u32>().unwrap_or(0));
                    cur.clear();
                }
                if !nums.is_empty() {
                    let names = if nums.len() >= 3 { nums[2..].to_vec() } else { Vec::new() };
                    out.push(Hit { near: nums[0] as f64, far: nums[1] as f64, names });
                }
                nums.clear();
                rest = &sub[1..];
                break;
            }
            if ch == ',' || ch == ' ' {
                if !cur.is_empty() {
                    nums.push(cur.parse::<u32>().unwrap_or(0));
                    cur.clear();
                }
            } else if ch.is_ascii_digit() {
                cur.push(ch);
            }
        }
        if rest.len() >= sub.len() { break; }
    }
    out
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_frame_begin(
    ptr: *mut AxisGl, state: *const f64, width: i32, height: i32,
) -> i32 {
    if ptr.is_null() || state.is_null() { return 0; }
    let a = std::slice::from_raw_parts(state, STATE_LEN).try_into().unwrap();
    let w = NavState::from_abi(a);
    gl::frame_begin(&mut (*ptr).dual, &w, width, height);
    1
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_frame_end(ptr: *mut AxisGl) -> i32 {
    if ptr.is_null() { return 0; }
    gl::frame_end(&mut (*ptr).dual);
    1
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_basic_lighting(
    ptr: *mut AxisGl, ambient: *const f64, diffuse: *const f64, canon: i32,
) -> i32 {
    if ptr.is_null() || ambient.is_null() || diffuse.is_null() { return 0; }
    let a = std::slice::from_raw_parts(ambient, 3);
    let d = std::slice::from_raw_parts(diffuse, 3);
    if canon != 0 {
        gl::canon_lighting(&mut (*ptr).dual, [a[0], a[1], a[2]], [d[0], d[1], d[2]]);
    } else {
        gl::basic_lighting(&mut (*ptr).dual, [a[0], a[1], a[2]], [d[0], d[1], d[2]]);
    }
    1
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_nav_operation(
    ptr: *mut AxisGl,
    state: *mut f64,
    op: i32,
    input: *const NavInput,
) -> i32 {
    if ptr.is_null() || state.is_null() || input.is_null() { return 0; }
    let a = std::slice::from_raw_parts(state, STATE_LEN).try_into().unwrap();
    let mut w = NavState::from_abi(a);
    let inp = &*input;
    let mut host = StaticHost { input: *inp };
    let sink = &mut (*ptr).dual;
    match op {
        OP_ROTATE => views::rotate(sink, &mut w, &mut host, inp.x, inp.y),
        OP_TRANSLATE => views::translate(sink, &mut w, &mut host, inp.x, inp.y),
        OP_SCALE => views::scale(sink, &mut w, &mut host, inp.x, inp.y, inp.event_y),
        OP_ZOOMIN => views::zoomin(sink, &mut w, &mut host),
        OP_ZOOMOUT => views::zoomout(sink, &mut w, &mut host),
        OP_CONTINUE_ZOOM => views::continue_zoom(sink, &mut w, &mut host, inp.y),
        OP_SET_VIEWANGLE => views::set_viewangle(sink, &mut w, &mut host, inp.lat, inp.lon, inp.forcerotate != 0),
        OP_RESET => views::reset(sink, &mut w, &mut host),
        OP_SET_EYEPOINT => w.set_eyepoint(inp.e1),
        OP_SET_EYEPOINT_FROM_EXTENTS => views::set_eyepoint_from_extents(sink, &mut w, &mut host, inp.e1, inp.e2),
        OP_SET_VIEW_X => views::set_view_x(sink, &mut w, &mut host),
        OP_SET_VIEW_Y => views::set_view_y(sink, &mut w, &mut host),
        OP_SET_VIEW_Y2 => views::set_view_y2(sink, &mut w, &mut host),
        OP_SET_VIEW_Z => views::set_view_z(sink, &mut w, &mut host),
        OP_SET_VIEW_Z2 => views::set_view_z2(sink, &mut w, &mut host),
        OP_SET_VIEW_P => views::set_view_p(sink, &mut w, &mut host),
        OP_SET_BACKGROUND => views::set_background(sink, &mut w, &mut host, inp.r, inp.g, inp.b),
        OP_SET_CENTERPOINT => views::set_centerpoint(sink, &mut w, &mut host, inp.e1, inp.e2, inp.r),
        OP_SET_ZOOM_DISTANCE => views::set_zoom_distance(sink, &mut w, &mut host, inp.e1),
        _ => return 0,
    }
    let out = w.to_abi();
    std::slice::from_raw_parts_mut(state, STATE_LEN).copy_from_slice(&out);
    1
}

/// Port of `glnav.glRotateScene` / `glTranslateScene` direct calls.
#[no_mangle]
pub unsafe extern "C" fn axisgl_rotate_scene(
    ptr: *mut AxisGl, state: *mut f64, s: f64,
    xcenter: f64, ycenter: f64, zcenter: f64,
    x: f64, y: f64, mousex: f64, mousey: f64,
) -> i32 {
    if ptr.is_null() || state.is_null() { return 0; }
    let a = std::slice::from_raw_parts(state, STATE_LEN).try_into().unwrap();
    let mut w = NavState::from_abi(a);
    gl::gl_rotate_scene(&mut (*ptr).dual, &mut w, s, xcenter, ycenter, zcenter, x, y, mousex, mousey);
    std::slice::from_raw_parts_mut(state, STATE_LEN).copy_from_slice(&w.to_abi());
    1
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_translate_scene(
    ptr: *mut AxisGl, s: f64, x: f64, y: f64, mousex: f64, mousey: f64,
) -> i32 {
    if ptr.is_null() { return 0; }
    gl::gl_translate_scene(&mut (*ptr).dual, s, x, y, mousex, mousey);
    1
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_select(
    ptr: *mut AxisGl, x: f64, y: f64, show_rapids: i32,
    select_rapids: i64, select_norapids: i64, out_line: *mut i64,
) -> i32 {
    if ptr.is_null() { return 0; }
    let obj = &mut *ptr;
    {
        let hit = &mut obj.last_hit;
        gl::select(
            &mut obj.dual,
            x,
            y,
            show_rapids != 0,
            select_rapids,
            select_norapids,
            &mut |_, line| *hit = line,
        );
    }
    if !out_line.is_null() {
        *out_line = obj.last_hit.map(|v| v as i64).unwrap_or(-1);
    }
    1
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_dlist_get(
    ptr: *mut AxisGl, name: *const c_char, n: i64,
) -> i64 {
    if ptr.is_null() || name.is_null() { return 0; }
    let name = match crate::dynlib::cstr(name) { Some(s) => s, None => return 0 };
    gl::dlist_get(&mut (*ptr).dual, &mut (*ptr).dlists, &name, n)
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_dlist_stale(ptr: *mut AxisGl, name: *const c_char) -> i32 {
    if ptr.is_null() || name.is_null() { return 0; }
    let name = match crate::dynlib::cstr(name) { Some(s) => s, None => return 0 };
    gl::dlist_stale(&mut (*ptr).dual, &mut (*ptr).dlists, &name);
    1
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_dlist_base(ptr: *mut AxisGl, name: *const c_char) -> i64 {
    if ptr.is_null() || name.is_null() { return 0; }
    let name = match crate::dynlib::cstr(name) { Some(s) => s, None => return 0 };
    (*ptr).dlists.get(&name).map(|(b, _)| *b).unwrap_or(0)
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_set_highlight_line(
    ptr: *mut AxisGl, line: i64, cx: f64, cy: f64, cz: f64,
) -> i32 {
    if ptr.is_null() { return 0; }
    let obj = &mut *ptr;
    let highlight = gl::dlist_get(&mut obj.dual, &mut obj.dlists, "highlight", 1);
    gl::set_highlight_line(&mut obj.dual, &mut obj.dlists, highlight,
                           if line < 0 { None } else { Some(line) }, [cx, cy, cz]);
    1
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_select_prime(ptr: *mut AxisGl, x: i32, y: i32) {
    if !ptr.is_null() { (*ptr).select_prime.prime(x, y); }
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_select_cancel(ptr: *mut AxisGl, x: i32, y: i32) {
    if !ptr.is_null() { (*ptr).select_prime.cancel(x, y); }
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_select_fire(ptr: *mut AxisGl) -> i32 {
    if ptr.is_null() { 0 } else { (*ptr).select_prime.fire() as i32 }
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_capture_clear(ptr: *mut AxisGl) {
    if !ptr.is_null() {
        (*ptr).dual.capture.clear();
    }
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_capture_len(ptr: *mut AxisGl) -> i32 {
    if ptr.is_null() { 0 } else { (*ptr).dual.capture.calls.len() as i32 }
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_call_name(ptr: *mut AxisGl, index: i32) -> *mut c_char {
    if ptr.is_null() { return std::ptr::null_mut(); }
    let calls = &(*ptr).dual.capture.calls;
    if index < 0 || index as usize >= calls.len() { return std::ptr::null_mut(); }
    match CString::new(calls[index as usize].name) {
        Ok(s) => s.into_raw(),
        Err(_) => std::ptr::null_mut(),
    }
}

/// Used by the differential test harness: create a capture-only AxisGl.
#[no_mangle]
pub unsafe extern "C" fn axisgl_new_capture() -> *mut AxisGl {
    Box::into_raw(Box::new(AxisGl::new(false)))
}

/// Return the last GL call arguments for testing/inspection.
#[no_mangle]
pub unsafe extern "C" fn axisgl_last_call_json(ptr: *mut AxisGl) -> *mut c_char {
    if ptr.is_null() { return std::ptr::null_mut(); }
    let calls = &(*ptr).dual.capture.calls;
    let empty = "null".to_owned();
    let json = match calls.last() {
        Some(c) => {
            let args: Vec<String> = c.args.iter().map(|a| match a {
                Arg::F(v) => format!("{}", v),
                Arg::I(v) => format!("{}", v),
                Arg::VecF(v) => format!("{:?}", v),
                Arg::VecI(v) => format!("{:?}", v),
                Arg::Str(s) => format!("{:?}", s),
            }).collect();
            format!("[\"{}\",[{}]]", c.name, args.join(","))
        }
        None => empty,
    };
    match CString::new(json) { Ok(s) => s.into_raw(), Err(_) => std::ptr::null_mut() }
}

// Primitive OpenGL emission entry points used by glnav.py / OpenGLTk.py so
// that every GL call is issued from Rust while Python keeps only Tk event
// dispatch and the original control flow.

#[no_mangle]
pub unsafe extern "C" fn axisgl_rotatef(ptr: *mut AxisGl, angle: f64, x: f64, y: f64, z: f64) -> i32 {
    if ptr.is_null() { return 0; }
    (*ptr).dual.call("glRotatef", vec![Arg::F(angle), Arg::F(x), Arg::F(y), Arg::F(z)]);
    1
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_translatef(ptr: *mut AxisGl, x: f64, y: f64, z: f64) -> i32 {
    if ptr.is_null() { return 0; }
    (*ptr).dual.call("glTranslatef", vec![Arg::F(x), Arg::F(y), Arg::F(z)]);
    1
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_matrix_mode(ptr: *mut AxisGl, mode: i64) -> i32 {
    if ptr.is_null() { return 0; }
    (*ptr).dual.call("glMatrixMode", vec![Arg::F(mode as f64)]);
    1
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_load_identity(ptr: *mut AxisGl) -> i32 {
    if ptr.is_null() { return 0; }
    (*ptr).dual.call("glLoadIdentity", vec![]);
    1
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_viewport(ptr: *mut AxisGl, x: i32, y: i32, w: i32, h: i32) -> i32 {
    if ptr.is_null() { return 0; }
    (*ptr).dual.call("glViewport", vec![Arg::F(x as f64), Arg::F(y as f64),
                                        Arg::F(w as f64), Arg::F(h as f64)]);
    1
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_clear_color(ptr: *mut AxisGl, r: f64, g: f64, b: f64, a: f64) -> i32 {
    if ptr.is_null() { return 0; }
    (*ptr).dual.call("glClearColor", vec![Arg::F(r), Arg::F(g), Arg::F(b), Arg::F(a)]);
    1
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_clear(ptr: *mut AxisGl, mask: i64) -> i32 {
    if ptr.is_null() { return 0; }
    (*ptr).dual.call("glClear", vec![Arg::F(mask as f64)]);
    1
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_push_matrix(ptr: *mut AxisGl) -> i32 {
    if ptr.is_null() { return 0; }
    (*ptr).dual.call("glPushMatrix", vec![]);
    1
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_pop_matrix(ptr: *mut AxisGl) -> i32 {
    if ptr.is_null() { return 0; }
    (*ptr).dual.call("glPopMatrix", vec![]);
    1
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_flush(ptr: *mut AxisGl) -> i32 {
    if ptr.is_null() { return 0; }
    (*ptr).dual.call("glFlush", vec![]);
    1
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_glu_perspective(
    ptr: *mut AxisGl, fovy: f64, aspect: f64, near: f64, far: f64,
) -> i32 {
    if ptr.is_null() { return 0; }
    (*ptr).dual.call("gluPerspective", vec![Arg::F(fovy), Arg::F(aspect), Arg::F(near), Arg::F(far)]);
    1
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_glu_look_at(
    ptr: *mut AxisGl, ex: f64, ey: f64, ez: f64,
    cx: f64, cy: f64, cz: f64, ux: f64, uy: f64, uz: f64,
) -> i32 {
    if ptr.is_null() { return 0; }
    (*ptr).dual.call("gluLookAt", vec![Arg::F(ex), Arg::F(ey), Arg::F(ez),
                                       Arg::F(cx), Arg::F(cy), Arg::F(cz),
                                       Arg::F(ux), Arg::F(uy), Arg::F(uz)]);
    1
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_glu_project(
    ptr: *mut AxisGl, x: f64, y: f64, z: f64, out: *mut f64,
) -> i32 {
    if ptr.is_null() || out.is_null() { return 0; }
    let obj = (*ptr).dual.live.as_ref().map(|l| unsafe { l.project([x, y, z]) })
        .unwrap_or([0.0, 0.0, 0.0]);
    (*ptr).dual.call("gluProject", vec![Arg::F(x), Arg::F(y), Arg::F(z)]);
    std::slice::from_raw_parts_mut(out, 3).copy_from_slice(&obj);
    1
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_glu_unproject(
    ptr: *mut AxisGl, x: f64, y: f64, z: f64, out: *mut f64,
) -> i32 {
    if ptr.is_null() || out.is_null() { return 0; }
    let win = (*ptr).dual.live.as_ref().map(|l| unsafe { l.unproject([x, y, z]) })
        .unwrap_or([0.0, 0.0, 0.0]);
    (*ptr).dual.call("gluUnProject", vec![Arg::F(x), Arg::F(y), Arg::F(z)]);
    std::slice::from_raw_parts_mut(out, 3).copy_from_slice(&win);
    1
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_mult_matrixd(ptr: *mut AxisGl, m: *const f64) -> i32 {
    if ptr.is_null() || m.is_null() { return 0; }
    let vals = std::slice::from_raw_parts(m, 16);
    (*ptr).dual.call("glMultMatrixd", vals.iter().map(|v| Arg::F(*v)).collect());
    1
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_get_doublev(ptr: *mut AxisGl, pname: i64, out: *mut f64) -> i32 {
    if ptr.is_null() || out.is_null() { return 0; }
    let m = (*ptr).dual.get_doublev(pname);
    std::slice::from_raw_parts_mut(out, 16).copy_from_slice(&m);
    1
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_gen_lists(ptr: *mut AxisGl, n: i64) -> i64 {
    if ptr.is_null() { return 0; }
    (*ptr).dual.call("glGenLists", vec![Arg::F(n as f64)]);
    let base = (*ptr).dual.live.as_ref().and_then(|l| l.last_list_result()).unwrap_or(0);
    base
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_new_list(ptr: *mut AxisGl, list: i64, mode: i64) -> i32 {
    if ptr.is_null() { return 0; }
    (*ptr).dual.call("glNewList", vec![Arg::F(list as f64), Arg::F(mode as f64)]);
    1
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_end_list(ptr: *mut AxisGl) -> i32 {
    if ptr.is_null() { return 0; }
    (*ptr).dual.call("glEndList", vec![]);
    1
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_delete_lists(ptr: *mut AxisGl, base: i64, count: i64) -> i32 {
    if ptr.is_null() { return 0; }
    (*ptr).dual.call("glDeleteLists", vec![Arg::F(base as f64), Arg::F(count as f64)]);
    1
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_call_list(ptr: *mut AxisGl, list: i64) -> i32 {
    if ptr.is_null() { return 0; }
    (*ptr).dual.call("glCallList", vec![Arg::F(list as f64)]);
    1
}
