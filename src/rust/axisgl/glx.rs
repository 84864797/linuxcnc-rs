//! Rust port of the X11/GLX half of `togl.c::Togl_CreateWindow` plus
//! `Togl_MakeCurrent`, `Togl_SwapBuffers` and window destruction.
//!
//! All Xlib/GLX/Xmu functions are resolved at runtime via dlopen; Tk helpers
//! are passed in from `_toglmodule.c` through [`ToglTkFns`].
#![allow(non_snake_case)]

use std::ffi::{c_char, c_void};
use std::ptr;

use crate::dynlib::Lib;

pub const GLX_USE_GL: i32 = 1;
pub const GLX_BUFFER_SIZE: i32 = 2;
pub const GLX_RGBA: i32 = 4;
pub const GLX_DOUBLEBUFFER: i32 = 5;
pub const GLX_AUX_BUFFERS: i32 = 7;
pub const GLX_RED_SIZE: i32 = 8;
pub const GLX_GREEN_SIZE: i32 = 9;
pub const GLX_BLUE_SIZE: i32 = 10;
pub const GLX_ALPHA_SIZE: i32 = 11;
pub const GLX_DEPTH_SIZE: i32 = 12;
pub const GLX_STENCIL_SIZE: i32 = 13;
pub const GLX_ACCUM_RED_SIZE: i32 = 14;
pub const GLX_ACCUM_GREEN_SIZE: i32 = 15;
pub const GLX_ACCUM_BLUE_SIZE: i32 = 16;
pub const GLX_ACCUM_ALPHA_SIZE: i32 = 17;
pub const GLX_VERSION: i32 = 2;

pub const MAX_ATTEMPTS: usize = 12;
pub const CI_DEPTHS: [i32; MAX_ATTEMPTS] = [8, 4, 2, 1, 12, 16, 8, 4, 2, 1, 12, 16];
pub const DBL_FLAGS: [i32; MAX_ATTEMPTS] = [0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1];
pub const ALL_EVENTS_MASK: i64 = 0xE1807F;
const CW_BORDER_PIXEL: u32 = 1 << 3;
const CW_COLORMAP: u32 = 1 << 13;
const CW_EVENT_MASK: u32 = 1 << 11;
const INPUT_OUTPUT: i32 = 1;
const ALLOC_NONE: i32 = 0;
const ALLOC_ALL: i32 = 1;
const TRUE_COLOR: i32 = 4;
const XA_RGB_DEFAULT_MAP: u64 = 27;

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ToglGlxConfig {
    pub rgba_flag: i32,
    pub rgba_red: i32,
    pub rgba_green: i32,
    pub rgba_blue: i32,
    pub alpha_flag: i32,
    pub alpha_size: i32,
    pub depth_flag: i32,
    pub depth_size: i32,
    pub double_flag: i32,
    pub stencil_flag: i32,
    pub stencil_size: i32,
    pub accum_flag: i32,
    pub accum_red: i32,
    pub accum_green: i32,
    pub accum_blue: i32,
    pub accum_alpha: i32,
    pub aux_number: i32,
    pub indirect: i32,
    pub private_cmap_flag: i32,
    pub share_list: *mut c_void,
}

#[repr(C)]
pub struct ToglTkFns {
    pub tk_display: unsafe extern "C" fn(*mut c_void) -> *mut c_void,
    pub tk_screen_number: unsafe extern "C" fn(*mut c_void) -> i32,
    pub tk_window_id: unsafe extern "C" fn(*mut c_void) -> u64,
    pub tk_width: unsafe extern "C" fn(*mut c_void) -> i32,
    pub tk_height: unsafe extern "C" fn(*mut c_void) -> i32,
    pub tk_visual: unsafe extern "C" fn(*mut c_void) -> *mut c_void,
    pub tk_colormap: unsafe extern "C" fn(*mut c_void) -> u64,
    pub tk_set_window_visual: unsafe extern "C" fn(*mut c_void, *mut c_void, i32, u64),
}

#[repr(C)]
pub struct ToglGlxResult {
    pub window: u64,
    pub context: *mut c_void,
    pub colormap: u64,
    pub visual: *mut c_void,
    pub visual_depth: i32,
    pub error: [u8; 128],
}

impl Default for ToglGlxResult {
    fn default() -> Self {
        Self {
            window: 0,
            context: ptr::null_mut(),
            colormap: 0,
            visual: ptr::null_mut(),
            visual_depth: 0,
            error: [0; 128],
        }
    }
}

impl ToglGlxResult {
    fn set_error(&mut self, msg: &str) {
        let bytes = msg.as_bytes();
        let n = bytes.len().min(self.error.len() - 1);
        self.error[..n].copy_from_slice(&bytes[..n]);
        self.error[n] = 0;
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct XVisualInfo {
    pub visual: *mut c_void,
    pub visualid: u64,
    pub screen: i32,
    pub depth: i32,
    pub c_class: i32,
    pub red_mask: u64,
    pub green_mask: u64,
    pub blue_mask: u64,
    pub colormap_size: i32,
    pub bits_per_rgb: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct XStandardColormap {
    pub colormap: u64,
    pub red_max: u64,
    pub red_mult: u64,
    pub green_max: u64,
    pub green_mult: u64,
    pub blue_max: u64,
    pub blue_mult: u64,
    pub base_pixel: u64,
    pub visualid: u64,
    pub killid: u64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct XSetWindowAttributes {
    pub background_pixmap: u64,
    pub background_pixel: u64,
    pub border_pixmap: u64,
    pub border_pixel: u64,
    pub bit_gravity: i32,
    pub win_gravity: i32,
    pub backing_store: i32,
    pub backing_planes: u64,
    pub backing_pixel: u64,
    pub save_under: i32,
    pub event_mask: i64,
    pub do_not_propagate_mask: i64,
    pub override_redirect: i32,
    pub colormap: u64,
    pub cursor: u64,
}

// Exact port of the GLX attribute list built in `togl.c` lines 1658-1719.
pub fn visual_attributes(cfg: &ToglGlxConfig, attempt: usize) -> Vec<i32> {
    let mut a = Vec::with_capacity(64);
    a.push(GLX_USE_GL);
    if cfg.rgba_flag != 0 {
        a.push(GLX_RGBA);
        a.push(GLX_RED_SIZE);
        a.push(cfg.rgba_red);
        a.push(GLX_GREEN_SIZE);
        a.push(cfg.rgba_green);
        a.push(GLX_BLUE_SIZE);
        a.push(cfg.rgba_blue);
        if cfg.alpha_flag != 0 {
            a.push(GLX_ALPHA_SIZE);
            a.push(cfg.alpha_size);
        }
    } else {
        a.push(GLX_BUFFER_SIZE);
        a.push(CI_DEPTHS[attempt]);
    }
    if cfg.depth_flag != 0 {
        a.push(GLX_DEPTH_SIZE);
        a.push(cfg.depth_size);
    }
    if cfg.double_flag != 0 || DBL_FLAGS[attempt] != 0 {
        a.push(GLX_DOUBLEBUFFER);
    }
    if cfg.stencil_flag != 0 {
        a.push(GLX_STENCIL_SIZE);
        a.push(cfg.stencil_size);
    }
    if cfg.accum_flag != 0 {
        a.push(GLX_ACCUM_RED_SIZE);
        a.push(cfg.accum_red);
        a.push(GLX_ACCUM_GREEN_SIZE);
        a.push(cfg.accum_green);
        a.push(GLX_ACCUM_BLUE_SIZE);
        a.push(cfg.accum_blue);
        if cfg.alpha_flag != 0 {
            a.push(GLX_ACCUM_ALPHA_SIZE);
            a.push(cfg.accum_alpha);
        }
    }
    if cfg.aux_number != 0 {
        a.push(GLX_AUX_BUFFERS);
        a.push(cfg.aux_number);
    }
    a.push(0); // None
    a
}

type FnQueryExtension = unsafe extern "C" fn(*mut c_void, *mut i32, *mut i32) -> i32;
type FnChooseVisual = unsafe extern "C" fn(*mut c_void, i32, *const i32) -> *mut XVisualInfo;
type FnCreateContext = unsafe extern "C" fn(*mut c_void, *mut XVisualInfo, *mut c_void, i32) -> *mut c_void;
type FnMakeCurrent = unsafe extern "C" fn(*mut c_void, u64, *mut c_void) -> i32;
type FnSwapBuffers = unsafe extern "C" fn(*mut c_void, u64);
type FnDestroyContext = unsafe extern "C" fn(*mut c_void, *mut c_void);
type FnQueryServerString = unsafe extern "C" fn(*mut c_void, i32, i32) -> *const c_char;
type FnRootWindow = unsafe extern "C" fn(*mut c_void, i32) -> u64;
type FnDefaultVisual = unsafe extern "C" fn(*mut c_void, i32) -> *mut c_void;
type FnCreateColormap = unsafe extern "C" fn(*mut c_void, u64, *mut c_void, i32) -> u64;
type FnInternAtom = unsafe extern "C" fn(*mut c_void, *const c_char, i32) -> u64;
type FnGetRGBColormaps = unsafe extern "C" fn(*mut c_void, u64, *mut *mut XStandardColormap, *mut i32, u64) -> i32;
type FnFree = unsafe extern "C" fn(*mut c_void) -> i32;
type FnLookupStandard = unsafe extern "C" fn(*mut c_void, i32, u64, i32, u64, i32, i32) -> i32;
type FnCreateWindow = unsafe extern "C" fn(
    *mut c_void, u64, i32, i32, u32, u32, u32, i32, i32, *mut c_void, u64,
    *const XSetWindowAttributes,
) -> u64;
type FnSetWMColormapWindows = unsafe extern "C" fn(*mut c_void, u64, *const u64, i32) -> i32;
type FnMapWindow = unsafe extern "C" fn(*mut c_void, u64) -> i32;
type FnResizeWindow = unsafe extern "C" fn(*mut c_void, u64, u32, u32) -> i32;
type FnDestroyWindow = unsafe extern "C" fn(*mut c_void, u64) -> i32;
type FnFreeColormap = unsafe extern "C" fn(*mut c_void, u64) -> i32;

struct X11 {
    _x11: Lib,
    _gl: Lib,
    _xmu: Lib,
    glXQueryExtension: FnQueryExtension,
    glXChooseVisual: FnChooseVisual,
    glXCreateContext: FnCreateContext,
    glXMakeCurrent: FnMakeCurrent,
    glXSwapBuffers: FnSwapBuffers,
    glXDestroyContext: FnDestroyContext,
    glXQueryServerString: FnQueryServerString,
    XRootWindow: FnRootWindow,
    XDefaultVisual: FnDefaultVisual,
    XCreateColormap: FnCreateColormap,
    XInternAtom: FnInternAtom,
    XGetRGBColormaps: FnGetRGBColormaps,
    XFree: FnFree,
    XmuLookupStandardColormap: FnLookupStandard,
    XCreateWindow: FnCreateWindow,
    XSetWMColormapWindows: FnSetWMColormapWindows,
    XMapWindow: FnMapWindow,
    XResizeWindow: FnResizeWindow,
    XDestroyWindow: FnDestroyWindow,
    XFreeColormap: FnFreeColormap,
}

impl X11 {
    // Keep the symbol table alive for all windows and frames on the Tk thread.
    fn shared() -> Option<std::rc::Rc<Self>> {
        thread_local! {
            static API: Option<std::rc::Rc<X11>> = X11::open().map(std::rc::Rc::new);
        }
        API.with(Clone::clone)
    }

    fn open() -> Option<Self> {
        unsafe {
            let x11 = Lib::open(&["libX11.so.6", "libX11.so"])?;
            let gl = Lib::open(&["libGL.so.1", "libGL.so"])?;
            let xmu = Lib::open(&["libXmu.so.6", "libXmu.so"])?;
            macro_rules! sym {
                ($lib:expr, $name:literal) => {
                    match $lib.sym($name) {
                        Some(f) => f,
                        None => return None,
                    }
                };
            }
            let glXQueryExtension = sym!(gl, "glXQueryExtension");
            let glXChooseVisual = sym!(gl, "glXChooseVisual");
            let glXCreateContext = sym!(gl, "glXCreateContext");
            let glXMakeCurrent = sym!(gl, "glXMakeCurrent");
            let glXSwapBuffers = sym!(gl, "glXSwapBuffers");
            let glXDestroyContext = sym!(gl, "glXDestroyContext");
            let glXQueryServerString = sym!(gl, "glXQueryServerString");
            let XRootWindow = sym!(x11, "XRootWindow");
            let XDefaultVisual = sym!(x11, "XDefaultVisual");
            let XCreateColormap = sym!(x11, "XCreateColormap");
            let XInternAtom = sym!(x11, "XInternAtom");
            let XGetRGBColormaps = sym!(x11, "XGetRGBColormaps");
            let XFree = sym!(x11, "XFree");
            let XmuLookupStandardColormap = sym!(xmu, "XmuLookupStandardColormap");
            let XCreateWindow = sym!(x11, "XCreateWindow");
            let XSetWMColormapWindows = sym!(x11, "XSetWMColormapWindows");
            let XMapWindow = sym!(x11, "XMapWindow");
            let XResizeWindow = sym!(x11, "XResizeWindow");
            let XDestroyWindow = sym!(x11, "XDestroyWindow");
            let XFreeColormap = sym!(x11, "XFreeColormap");
            Some(X11 {
                _x11: x11,
                _gl: gl,
                _xmu: xmu,
                glXQueryExtension, glXChooseVisual, glXCreateContext,
                glXMakeCurrent, glXSwapBuffers, glXDestroyContext,
                glXQueryServerString, XRootWindow, XDefaultVisual,
                XCreateColormap, XInternAtom, XGetRGBColormaps, XFree,
                XmuLookupStandardColormap, XCreateWindow, XSetWMColormapWindows,
                XMapWindow, XResizeWindow, XDestroyWindow, XFreeColormap,
            })
        }
    }
}

unsafe fn get_rgb_colormap(
    x: &X11,
    dpy: *mut c_void,
    scrnum: i32,
    visinfo: &XVisualInfo,
    tkwin: *mut c_void,
    fns: &ToglTkFns,
) -> u64 {
    let root = (x.XRootWindow)(dpy, scrnum);
    if visinfo.visual == (fns.tk_visual)(tkwin) {
        return (fns.tk_colormap)(tkwin);
    }
    // Mesa + HP color recovery special colormap for 8-bit TrueColor.
    let server = (x.glXQueryServerString)(dpy, scrnum, GLX_VERSION);
    let is_mesa = crate::dynlib::cstr(server)
        .map(|s| s.contains("Mesa"))
        .unwrap_or(false);
    if is_mesa && visinfo.c_class == TRUE_COLOR && visinfo.depth == 8 {
        let atom = (x.XInternAtom)(dpy, b"_HP_RGB_SMOOTH_MAP_LIST\0".as_ptr() as *const c_char, 1);
        if atom != 0 {
            let mut maps: *mut XStandardColormap = ptr::null_mut();
            let mut count = 0;
            if (x.XGetRGBColormaps)(dpy, root, &mut maps, &mut count, atom) != 0 && !maps.is_null() {
                for i in 0..count as isize {
                    let m = &*maps.offset(i);
                    if m.visualid == visinfo.visualid {
                        let cmap = m.colormap;
                        (x.XFree)(maps as *mut c_void);
                        return cmap;
                    }
                }
                (x.XFree)(maps as *mut c_void);
            }
        }
    }
    if (x.XmuLookupStandardColormap)(dpy, visinfo.screen, visinfo.visualid, visinfo.depth,
                                     XA_RGB_DEFAULT_MAP, 0, 1) == 1 {
        let mut maps: *mut XStandardColormap = ptr::null_mut();
        let mut count = 0;
        if (x.XGetRGBColormaps)(dpy, root, &mut maps, &mut count, XA_RGB_DEFAULT_MAP) == 1
            && !maps.is_null()
        {
            for i in 0..count as isize {
                let m = &*maps.offset(i);
                if m.visualid == visinfo.visualid {
                    let cmap = m.colormap;
                    (x.XFree)(maps as *mut c_void);
                    return cmap;
                }
            }
            (x.XFree)(maps as *mut c_void);
        }
    }
    (x.XCreateColormap)(dpy, root, visinfo.visual, ALLOC_NONE)
}

/// Creates the X11 window and GLX context exactly as `togl.c::Togl_CreateWindow`
/// does for the X11 branch. Returns 1 on success, 0 on failure.
#[no_mangle]
pub unsafe extern "C" fn axisgl_togl_create_x11(
    tkwin: *mut c_void,
    parent: u64,
    width: i32,
    height: i32,
    cfg: *const ToglGlxConfig,
    fns: *const ToglTkFns,
    out: *mut ToglGlxResult,
) -> i32 {
    if tkwin.is_null() || cfg.is_null() || fns.is_null() || out.is_null() {
        return 0;
    }
    let cfg = &*cfg;
    let fns = &*fns;
    let out = &mut *out;
    *out = ToglGlxResult::default();
    let x = match X11::shared() {
        Some(x) => x,
        None => {
            out.set_error("Togl: couldn't load X11/GLX/Xmu libraries");
            return 0;
        }
    };
    let dpy = (fns.tk_display)(tkwin);
    let scrnum = (fns.tk_screen_number)(tkwin);
    let mut dummy = 0;
    if (x.glXQueryExtension)(dpy, &mut dummy, &mut dummy) == 0 {
        out.set_error("Togl: X server has no OpenGL GLX extension");
        return 0;
    }

    let mut visinfo: *mut XVisualInfo = ptr::null_mut();
    for attempt in 0..MAX_ATTEMPTS {
        let attrs = visual_attributes(cfg, attempt);
        visinfo = (x.glXChooseVisual)(dpy, scrnum, attrs.as_ptr());
        if !visinfo.is_null() {
            break;
        }
    }
    if visinfo.is_null() {
        out.set_error("Togl: couldn't get visual");
        return 0;
    }

    let direct = if cfg.indirect != 0 { 0 } else { 1 };
    let ctx = (x.glXCreateContext)(dpy, visinfo, cfg.share_list, direct);
    // XVisualInfo is allocated by GLX. The Visual itself belongs to the display.
    let visual = *visinfo;
    (x.XFree)(visinfo.cast());
    let vi = &visual;
    if ctx.is_null() {
        out.set_error("could not create rendering context");
        return 0;
    }

    let root = (x.XRootWindow)(dpy, scrnum);
    let cmap = if cfg.rgba_flag != 0 {
        get_rgb_colormap(&x, dpy, scrnum, vi, tkwin, fns)
    } else if cfg.private_cmap_flag != 0 {
        (x.XCreateColormap)(dpy, root, vi.visual, ALLOC_ALL)
    } else if vi.visual == (x.XDefaultVisual)(dpy, scrnum) {
        (fns.tk_colormap)(tkwin)
    } else {
        (x.XCreateColormap)(dpy, root, vi.visual, ALLOC_NONE)
    };

    (fns.tk_set_window_visual)(tkwin, vi.visual, vi.depth, cmap);
    let swa = XSetWindowAttributes {
        background_pixmap: 0,
        background_pixel: 0,
        border_pixmap: 0,
        border_pixel: 0,
        bit_gravity: 0,
        win_gravity: 0,
        backing_store: 0,
        backing_planes: 0,
        backing_pixel: 0,
        save_under: 0,
        event_mask: ALL_EVENTS_MASK,
        do_not_propagate_mask: 0,
        override_redirect: 0,
        colormap: cmap,
        cursor: 0,
    };
    let window = (x.XCreateWindow)(
        dpy,
        parent,
        0,
        0,
        width as u32,
        height as u32,
        0,
        vi.depth,
        INPUT_OUTPUT,
        vi.visual,
        u64::from(CW_BORDER_PIXEL | CW_COLORMAP | CW_EVENT_MASK),
        &swa,
    );
    if window == 0 {
        (x.glXDestroyContext)(dpy, ctx);
        out.set_error("Togl: could not create X window");
        return 0;
    }
    (x.XSetWMColormapWindows)(dpy, window, &window, 1);
    (x.XMapWindow)(dpy, window);
    out.window = window;
    out.context = ctx;
    out.colormap = cmap;
    out.visual = vi.visual;
    out.visual_depth = vi.depth;
    1
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_togl_make_current(
    tkwin: *mut c_void,
    window: u64,
    ctx: *mut c_void,
    fns: *const ToglTkFns,
) -> i32 {
    if tkwin.is_null() || fns.is_null() {
        return 0;
    }
    let fns = &*fns;
    let x = match X11::shared() { Some(x) => x, None => return 0 };
    (x.glXMakeCurrent)((fns.tk_display)(tkwin), window, ctx)
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_togl_swap_buffers(
    tkwin: *mut c_void,
    window: u64,
    fns: *const ToglTkFns,
) {
    if tkwin.is_null() || fns.is_null() {
        return;
    }
    let fns = &*fns;
    if let Some(x) = X11::shared() {
        (x.glXSwapBuffers)((fns.tk_display)(tkwin), window);
    }
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_togl_resize(
    tkwin: *mut c_void,
    window: u64,
    width: i32,
    height: i32,
    fns: *const ToglTkFns,
) {
    if tkwin.is_null() || fns.is_null() {
        return;
    }
    let fns = &*fns;
    if let Some(x) = X11::shared() {
        (x.XResizeWindow)((fns.tk_display)(tkwin), window, width as u32, height as u32);
    }
}

#[no_mangle]
pub unsafe extern "C" fn axisgl_togl_destroy(
    tkwin: *mut c_void,
    window: u64,
    ctx: *mut c_void,
    cmap: u64,
    fns: *const ToglTkFns,
) {
    if tkwin.is_null() || fns.is_null() {
        return;
    }
    let fns = &*fns;
    if let Some(x) = X11::shared() {
        let dpy = (fns.tk_display)(tkwin);
        if !ctx.is_null() {
            (x.glXDestroyContext)(dpy, ctx);
        }
        if window != 0 {
            (x.XDestroyWindow)(dpy, window);
        }
        if cmap != 0 && cmap != (fns.tk_colormap)(tkwin) {
            (x.XFreeColormap)(dpy, cmap);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg() -> ToglGlxConfig {
        ToglGlxConfig {
            rgba_flag: 1, rgba_red: 1, rgba_green: 1, rgba_blue: 1,
            alpha_flag: 0, alpha_size: 0,
            depth_flag: 1, depth_size: 1,
            double_flag: 1, stencil_flag: 0, stencil_size: 0,
            accum_flag: 0, accum_red: 0, accum_green: 0, accum_blue: 0, accum_alpha: 0,
            aux_number: 0, indirect: 0, private_cmap_flag: 0, share_list: ptr::null_mut(),
        }
    }

    #[test]
    fn rgba_attribute_list_matches_togl_c() {
        assert_eq!(
            visual_attributes(&cfg(), 0),
            vec![GLX_USE_GL, GLX_RGBA, GLX_RED_SIZE, 1, GLX_GREEN_SIZE, 1,
                 GLX_BLUE_SIZE, 1, GLX_DEPTH_SIZE, 1, GLX_DOUBLEBUFFER, 0]
        );
    }

    #[test]
    fn ci_attempt_table_matches_togl_c() {
        let mut c = cfg();
        c.rgba_flag = 0;
        c.double_flag = 0;
        assert_eq!(
            visual_attributes(&c, 6),
            vec![GLX_USE_GL, GLX_BUFFER_SIZE, 8, GLX_DEPTH_SIZE, 1, GLX_DOUBLEBUFFER, 0]
        );
        assert_eq!(
            visual_attributes(&c, 0),
            vec![GLX_USE_GL, GLX_BUFFER_SIZE, 8, GLX_DEPTH_SIZE, 1, 0]
        );
    }

    #[test]
    fn struct_sizes_match_x11_lp64() {
        assert_eq!(std::mem::size_of::<XVisualInfo>(), 64);
        assert_eq!(std::mem::size_of::<XStandardColormap>(), 80);
        assert_eq!(std::mem::size_of::<XSetWindowAttributes>(), 112);
    }
}
