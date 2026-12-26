//! Thin Rust wrapper over the already-migrated `rust_inifile_find` scanner,
//! reproducing `linuxcnc.ini` `find` / `findall` semantics used by GMOCCAPY.

use std::ffi::{c_char, c_int, c_void, CString};

use linuxcnc_inifile::{rust_inifile_find, LINELEN};

extern "C" {
    fn fopen(path: *const c_char, mode: *const c_char) -> *mut c_void;
    fn fclose(stream: *mut c_void) -> c_int;
}

const VALUE_CAP: usize = (LINELEN + 2) * 21;
const ERR_NONE: i32 = 0x00;

pub struct Ini {
    fp: *mut c_void,
}

impl Ini {
    pub fn open(path: &str) -> Option<Self> {
        let p = CString::new(path).ok()?;
        let mode = CString::new("r").ok()?;
        let fp = unsafe { fopen(p.as_ptr(), mode.as_ptr()) };
        if fp.is_null() { None } else { Some(Ini { fp }) }
    }

    fn find_nth(&self, section: &str, tag: &str, num: i32) -> Option<String> {
        let sec = CString::new(section).ok()?;
        let t = CString::new(tag).ok()?;
        let mut buf = vec![0u8; VALUE_CAP];
        let mut lineno = 0i32;
        let err = unsafe {
            rust_inifile_find(
                self.fp,
                t.as_ptr(),
                sec.as_ptr(),
                num,
                buf.as_mut_ptr() as *mut c_char,
                buf.len(),
                &mut lineno,
            )
        };
        if err != ERR_NONE { return None; }
        let end = buf.iter().position(|b| *b == 0).unwrap_or(buf.len());
        String::from_utf8(buf[..end].to_vec()).ok()
    }

    pub fn find(&self, section: &str, tag: &str) -> Option<String> {
        self.find_nth(section, tag, 1)
    }

    pub fn findall(&self, section: &str, tag: &str) -> Vec<String> {
        let mut out = Vec::new();
        let mut num = 1;
        while let Some(v) = self.find_nth(section, tag, num) {
            out.push(v);
            num += 1;
        }
        out
    }
}

impl Drop for Ini {
    fn drop(&mut self) {
        if !self.fp.is_null() {
            unsafe { fclose(self.fp) };
            self.fp = std::ptr::null_mut();
        }
    }
}
