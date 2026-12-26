//! Minimal dynamic loader used so that the crate has no link-time dependency
//! on X11/GLX/GLU.  Symbols are resolved lazily on first use at runtime.

use std::ffi::{c_char, c_void, CStr, CString};
use std::mem::transmute_copy;
use std::ptr;

extern "C" {
    fn dlopen(filename: *const c_char, flags: i32) -> *mut c_void;
    fn dlsym(handle: *mut c_void, symbol: *const c_char) -> *mut c_void;
    fn dlerror() -> *mut c_char;
}

const RTLD_NOW: i32 = 2;
const RTLD_LOCAL: i32 = 0;

pub struct Lib {
    handle: *mut c_void,
}

impl Lib {
    /// Try a list of sonames in order; keeps the first one that loads.
    pub unsafe fn open(names: &[&str]) -> Option<Self> {
        for name in names {
            let c = CString::new(*name).ok()?;
            let h = dlopen(c.as_ptr(), RTLD_NOW | RTLD_LOCAL);
            if !h.is_null() {
                return Some(Lib { handle: h });
            }
        }
        None
    }

    pub unsafe fn sym<T>(&self, name: &str) -> Option<T> {
        let c = CString::new(name).ok()?;
        dlerror();
        let addr = dlsym(self.handle, c.as_ptr());
        if addr.is_null() || !dlerror().is_null() {
            return None;
        }
        Some(transmute_copy::<*mut c_void, T>(&addr))
    }
}

pub unsafe fn cstr(ptr: *const c_char) -> Option<String> {
    if ptr.is_null() {
        return None;
    }
    CStr::from_ptr(ptr).to_str().ok().map(|s| s.to_owned())
}

pub const fn null_ptr() -> *mut c_void {
    ptr::null_mut()
}
