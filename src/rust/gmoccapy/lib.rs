//! Rust port of GMOCCAPY configuration and preference logic.
//! C ABI consumed by `lib/python/gmoccapy_rust.py`.

pub mod config;
pub mod dynlib;
pub mod ini;
pub mod json;
pub mod layout;
pub mod prefs;

use std::ffi::{c_char, CString};

use config::{ConfigError, GetIniInfo};
use json::Json;


unsafe fn to_c_string(s: String) -> *mut c_char {
    match CString::new(s) {
        Ok(c) => c.into_raw(),
        Err(_) => CString::new("null").unwrap().into_raw(),
    }
}

unsafe fn from_c_string(p: *const c_char) -> Option<String> {
    if p.is_null() { return None; }
    std::ffi::CStr::from_ptr(p).to_str().ok().map(|s| s.to_owned())
}

#[no_mangle]
pub unsafe extern "C" fn gmoccapy_ini_new(path: *const c_char, config_dir: *const c_char) -> *mut GetIniInfo {
    let path = match from_c_string(path) { Some(s) => s, None => return std::ptr::null_mut() };
    let dir = from_c_string(config_dir).unwrap_or_default();
    match GetIniInfo::new(&path, &dir) {
        Some(g) => Box::into_raw(Box::new(g)),
        None => std::ptr::null_mut(),
    }
}

#[no_mangle]
pub unsafe extern "C" fn gmoccapy_ini_free(p: *mut GetIniInfo) {
    if !p.is_null() { drop(Box::from_raw(p)); }
}

#[no_mangle]
pub unsafe extern "C" fn gmoccapy_str_free(p: *mut c_char) {
    if !p.is_null() { drop(CString::from_raw(p)); }
}

/// Returns a JSON string; `status`: 0 = ok, 1 = sys.exit(), 2 = Python error.
#[no_mangle]
pub unsafe extern "C" fn gmoccapy_ini_call(
    p: *mut GetIniInfo, method: *const c_char, status: *mut i32,
) -> *mut c_char {
    if p.is_null() {
        if !status.is_null() { *status = 2; }
        return to_c_string("\"ERR:ValueError\"".to_owned());
    }
    let name = from_c_string(method).unwrap_or_default();
    let result = (*p).call(&name);
    let out = match &result {
        Ok(v) => {
            if !status.is_null() { *status = 0; }
            v.to_string()
        }
        Err(e) => {
            if !status.is_null() { *status = if *e == ConfigError::Exit { 1 } else { 2 }; }
            Json::Str(e.tag().to_owned()).to_string()
        }
    };
    to_c_string(out)
}

#[no_mangle]
pub unsafe extern "C" fn gmoccapy_pref_convert(raw: *const c_char, kind: *const c_char) -> *mut c_char {
    let value = from_c_string(raw).zip(from_c_string(kind))
        .and_then(|(text, typ)| prefs::convert(&text, &typ));
    to_c_string(value.unwrap_or(Json::Null).to_string())
}

#[no_mangle]
pub unsafe extern "C" fn gmoccapy_ui_call(method: *const c_char, args_json: *const c_char) -> *mut c_char {
    let method = from_c_string(method).unwrap_or_default();
    let args = from_c_string(args_json)
        .and_then(|s| Json::parse(&s))
        .unwrap_or(Json::Obj(Vec::new()));
    to_c_string(layout::call_layout(&method, &args).to_string())
}
