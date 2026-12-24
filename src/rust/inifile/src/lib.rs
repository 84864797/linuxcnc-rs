// SPDX-License-Identifier: GPL-2.0-only
//! INI scanner ported from src/libnml/inifile/inifile.cc.
//!
//! C++ keeps the `IniFile` class, file open/lock/ownership and the returned
//! pointer contract; the scanning, tag/section matching, duplicate index,
//! backslash continuation and value trimming live here. No allocation and no
//! panics: the same fixed buffers as the original implementation are used.
#![no_std]

mod config;

use core::ffi::{c_char, c_int, c_long, c_void};
use core::ptr;
use core::sync::atomic::{AtomicBool, Ordering};

pub const LINELEN: usize = 255;
const LINE_BUF: usize = LINELEN + 2;
const FGETS_SIZE: usize = LINELEN + 1;
const MAX_EXTEND_LINES: usize = 20;

/// `IniFile::ErrorCode` values.
const ERR_NONE: i32 = 0x00;
const ERR_NOT_OPEN: i32 = 0x01;
const ERR_SECTION_NOT_FOUND: i32 = 0x02;
const ERR_TAG_NOT_FOUND: i32 = 0x04;
const ERR_CONVERSION: i32 = 0x08;
const ERR_OVER_EXTENDED: i32 = 0x20;

extern "C" {
    fn rewind(stream: *mut c_void);
    fn fgets(s: *mut c_char, n: c_int, stream: *mut c_void) -> *mut c_char;
    fn strtol(s: *const c_char, end: *mut *mut c_char, base: c_int) -> c_long;
    fn strtod(s: *const c_char, end: *mut *mut c_char) -> f64;
    fn strcasecmp(a: *const c_char, b: *const c_char) -> c_int;
    fn fprintf(stream: *mut c_void, fmt: *const c_char, ...) -> c_int;
    static mut stderr: *mut c_void;
}

static DOS_WARNED: AtomicBool = AtomicBool::new(false);

/// Bounded strlen.
unsafe fn c_len(p: *const u8, max: usize) -> usize {
    let mut n = 0;
    while n < max && *p.add(n) != 0 {
        n += 1;
    }
    n
}

/// Returns true when the line has an ambiguous carriage return.
unsafe fn check_line_endings(p: *const u8, len: usize) -> bool {
    let mut i = 0;
    while i < len {
        if *p.add(i) == b'\r' {
            let c = if i + 1 < len { *p.add(i + 1) } else { 0 };
            if c == b'\n' || c == 0 {
                if !DOS_WARNED.swap(true, Ordering::Relaxed) {
                    fprintf(
                        stderr,
                        c"inifile: warning: File contains DOS-style line endings.\n".as_ptr(),
                    );
                }
                i += 1;
                continue;
            }
            fprintf(
                stderr,
                c"inifile: error: File contains ambiguous carriage returns\n".as_ptr(),
            );
            return true;
        }
        i += 1;
    }
    false
}

/// `IniFile::SkipWhite`: index of the first non-blank, or None for a blank
/// or comment line.
unsafe fn skip_white(p: *const u8, len: usize) -> Option<usize> {
    let mut i = 0;
    while i < len {
        let c = *p.add(i);
        if c == 0 || c == b';' || c == b'#' {
            return None;
        }
        if c != b' ' && c != b'\t' && c != b'\r' && c != b'\n' {
            return Some(i);
        }
        i += 1;
    }
    None
}

/// `IniFile::AfterEqual` on a slice starting at the tag; returns the index of
/// the first non-blank character after '=' or None.
unsafe fn after_equal(p: *const u8, len: usize) -> Option<usize> {
    let mut i = 0;
    while i < len {
        let c = *p.add(i);
        if c == b'=' {
            let mut j = i + 1;
            while j < len {
                let c = *p.add(j);
                if c == 0 {
                    return None;
                }
                if c != b' ' && c != b'\t' && c != b'\r' && c != b'\n' {
                    return Some(j);
                }
                j += 1;
            }
            return None;
        }
        if c == 0 {
            return None;
        }
        i += 1;
    }
    None
}

/// Strip one trailing newline; returns the resulting length. Mirrors
/// `newLinePos = strlen(line) - 1; ... if (line[newLinePos] == '\n') ...`.
unsafe fn strip_newline(p: *mut u8, slen: usize) -> usize {
    if slen == 0 {
        return 0;
    }
    if *p.add(slen - 1) == b'\n' {
        *p.add(slen - 1) = 0;
        slen - 1
    } else {
        slen
    }
}

/// `IniFile::Find`. On success writes the NUL-terminated value to `out` and
/// returns ERR_NONE. `section` may be null (no section positioning).
/// `lineno` receives the last line number read, also on failure.
#[no_mangle]
pub unsafe extern "C" fn rust_inifile_find(
    fp: *mut c_void,
    tag: *const c_char,
    section: *const c_char,
    num: i32,
    out: *mut c_char,
    out_cap: usize,
    lineno: *mut i32,
) -> i32 {
    if !lineno.is_null() {
        *lineno = 0;
    }
    if fp.is_null() {
        return ERR_NOT_OPEN;
    }
    if tag.is_null() || out.is_null() || out_cap == 0 {
        return ERR_TAG_NOT_FOUND;
    }
    let tag_p = tag as *const u8;
    let tag_len = c_len(tag_p, LINELEN + 1);

    let mut line = [0u8; LINE_BUF];
    let line_p = line.as_mut_ptr();
    let mut eline = [0u8; LINE_BUF * (MAX_EXTEND_LINES + 1)];
    let eline_p = eline.as_mut_ptr();
    let mut line_no: i32 = 0;

    rewind(fp);

    // Locate [section] and position the stream after it.
    if !section.is_null() {
        let sec_p = section as *const u8;
        let sec_len = c_len(sec_p, LINELEN);
        let mut bracket = [0u8; LINE_BUF];
        let bracket_p = bracket.as_mut_ptr();
        let n = core::cmp::min(sec_len, LINELEN - 2);
        *bracket_p = b'[';
        let mut i = 0;
        while i < n {
            *bracket_p.add(1 + i) = *sec_p.add(i);
            i += 1;
        }
        *bracket_p.add(1 + n) = b']';
        *bracket_p.add(2 + n) = 0;
        let blen = n + 2;

        loop {
            let r = fgets(line_p as *mut c_char, FGETS_SIZE as c_int, fp);
            if r.is_null() {
                if !lineno.is_null() {
                    *lineno = line_no;
                }
                return ERR_SECTION_NOT_FOUND;
            }
            let slen = c_len(line_p, LINELEN + 1);
            if check_line_endings(line_p, slen) {
                if !lineno.is_null() {
                    *lineno = line_no;
                }
                return ERR_CONVERSION;
            }
            line_no += 1;
            let sl = strip_newline(line_p, slen);

            let start = match skip_white(line_p, sl) {
                Some(v) => v,
                None => continue,
            };
            let rest_len = sl - start;
            if rest_len < blen {
                continue;
            }
            let mut same = true;
            let mut k = 0;
            while k < blen {
                if *line_p.add(start + k) != *bracket_p.add(k) {
                    same = false;
                    break;
                }
                k += 1;
            }
            if !same {
                continue;
            }
            break;
        }
    }

    let mut extend_ct: usize = 0;
    let mut eline_len: usize = 0;
    let mut remaining = num.max(1);

    loop {
        let r = fgets(line_p as *mut c_char, FGETS_SIZE as c_int, fp);
        if r.is_null() {
            if !lineno.is_null() {
                *lineno = line_no;
            }
            return ERR_TAG_NOT_FOUND;
        }
        let slen = c_len(line_p, LINELEN + 1);
        if check_line_endings(line_p, slen) {
            if !lineno.is_null() {
                *lineno = line_no;
            }
            return ERR_CONVERSION;
        }
        line_no += 1;
        let mut new_line_pos = strip_newline(line_p, slen);

        if new_line_pos > 0 && *line_p.add(new_line_pos - 1) == b'\\' {
            new_line_pos -= 1;
            *line_p.add(new_line_pos) = 0;
            let copy_len = core::cmp::min(new_line_pos, eline.len() - 1 - eline_len);
            let mut k = 0;
            while k < copy_len {
                *eline_p.add(eline_len + k) = *line_p.add(k);
                k += 1;
            }
            eline_len += copy_len;
            *eline_p.add(eline_len) = 0;
            extend_ct += 1;
            if extend_ct > MAX_EXTEND_LINES {
                fprintf(
                    stderr,
                    c"INIFILE lineno=%d:Too many backslash line extends (limit=%d)\n".as_ptr(),
                    line_no as c_int,
                    MAX_EXTEND_LINES as c_int,
                );
                if !lineno.is_null() {
                    *lineno = line_no;
                }
                return ERR_OVER_EXTENDED;
            }
            continue;
        }

        let was_extended = extend_ct > 0;
        if was_extended {
            let copy_len = core::cmp::min(new_line_pos, eline.len() - 1 - eline_len);
            let mut k = 0;
            while k < copy_len {
                *eline_p.add(eline_len + k) = *line_p.add(k);
                k += 1;
            }
            eline_len += copy_len;
            *eline_p.add(eline_len) = 0;
        }
        extend_ct = 0;

        let (content_p, content_len): (*const u8, usize) = if was_extended {
            (eline_p as *const u8, eline_len)
        } else {
            (line_p as *const u8, new_line_pos)
        };

        eline_len = 0; // Next continued key starts a new logical line.
        let start = match skip_white(content_p, content_len) {
            Some(v) => v,
            None => continue,
        };
        if !section.is_null() && *content_p.add(start) == b'[' {
            if !lineno.is_null() {
                *lineno = line_no;
            }
            return ERR_TAG_NOT_FOUND;
        }
        let rest_len = content_len - start;
        if rest_len < tag_len {
            continue;
        }
        let mut same = true;
        let mut k = 0;
        while k < tag_len {
            if *content_p.add(start + k) != *tag_p.add(k) {
                same = false;
                break;
            }
            k += 1;
        }
        if !same {
            continue;
        }
        let tag_end = if start + tag_len < content_len {
            *content_p.add(start + tag_len)
        } else {
            0
        };
        let is_end = tag_end == b' '
            || tag_end == b'\r'
            || tag_end == b'\t'
            || tag_end == b'\n'
            || tag_end == b'=';
        if !is_end {
            continue;
        }
        // --_num > 0: skip this occurrence
        remaining -= 1;
        if remaining > 0 {
            continue;
        }
        let tail = start + tag_len;
        let value_start = match after_equal(content_p.add(tail), content_len - tail) {
            Some(v) => tail + v,
            None => {
                if !lineno.is_null() {
                    *lineno = line_no;
                }
                return ERR_TAG_NOT_FOUND;
            }
        };
        // Eliminate trailing blanks (the original only strips space/tab/CR).
        let mut end = content_len;
        while end > value_start {
            let c = *content_p.add(end - 1);
            if c == b' ' || c == b'\t' || c == b'\r' {
                end -= 1;
            } else {
                break;
            }
        }
        let vlen = end - value_start;
        if vlen + 1 > out_cap {
            if !lineno.is_null() {
                *lineno = line_no;
            }
            return ERR_CONVERSION;
        }
        let out_bytes = out as *mut u8;
        let mut i = 0;
        while i < vlen {
            *out_bytes.add(i) = *content_p.add(value_start + i);
            i += 1;
        }
        *out_bytes.add(vlen) = 0;
        if !lineno.is_null() {
            *lineno = line_no;
        }
        return ERR_NONE;
    }
}

/// `sscanf(s, "%i", &tmp) == 1`. `base = 0` gives strtol the same 0x/0
/// prefix rules as `%i`.
#[no_mangle]
pub unsafe extern "C" fn rust_inifile_parse_int(s: *const c_char, out: *mut i32) -> i32 {
    if s.is_null() || out.is_null() {
        return 0;
    }
    let mut end: *mut c_char = ptr::null_mut();
    let v = strtol(s, &mut end, 0);
    if end == s as *mut c_char {
        return 0;
    }
    let Ok(value) = i32::try_from(v) else { return 0; };
    *out = value;
    1
}

/// `sscanf(s, "%lf", &tmp) == 1`.
#[no_mangle]
pub unsafe extern "C" fn rust_inifile_parse_double(s: *const c_char, out: *mut f64) -> i32 {
    if s.is_null() || out.is_null() {
        return 0;
    }
    let mut end: *mut c_char = ptr::null_mut();
    let v = strtod(s, &mut end);
    if end == s as *mut c_char || !v.is_finite() {
        return 0;
    }
    *out = v;
    1
}

/// Mirrors `IniFile::StrIntPair` (inifile.hh).
#[repr(C)]
struct StrIntPair {
    pstr: *const c_char,
    value: i32,
}

/// Mirrors `IniFile::StrDoublePair` (inifile.hh).
#[repr(C)]
struct StrDoublePair {
    pstr: *const c_char,
    value: f64,
}

/// `while(pPair->pStr != NULL) { if(!strcasecmp(s, pPair->pStr)) ... }`
#[no_mangle]
pub unsafe extern "C" fn rust_inifile_lookup_int(
    pairs: *const c_void,
    s: *const c_char,
    out: *mut i32,
) -> i32 {
    if pairs.is_null() || s.is_null() || out.is_null() {
        return 0;
    }
    let mut p = pairs as *const StrIntPair;
    let mut guard = 0;
    while guard < 1024 && !(*p).pstr.is_null() {
        if strcasecmp(s, (*p).pstr) == 0 {
            *out = (*p).value;
            return 1;
        }
        p = p.add(1);
        guard += 1;
    }
    0
}

#[no_mangle]
pub unsafe extern "C" fn rust_inifile_lookup_double(
    pairs: *const c_void,
    s: *const c_char,
    out: *mut f64,
) -> i32 {
    if pairs.is_null() || s.is_null() || out.is_null() {
        return 0;
    }
    let mut p = pairs as *const StrDoublePair;
    let mut guard = 0;
    while guard < 1024 && !(*p).pstr.is_null() {
        if strcasecmp(s, (*p).pstr) == 0 {
            *out = (*p).value;
            return 1;
        }
        p = p.add(1);
        guard += 1;
    }
    0
}
