// SPDX-License-Identifier: GPL-2.0-only
//! Tests for the INI scanner ported from libnml/inifile/inifile.cc.
use linuxcnc_inifile::*;
use std::ffi::{CStr, CString};
use std::os::raw::c_char;
use std::ptr;

extern "C" {
    fn fopen(path: *const c_char, mode: *const c_char) -> *mut std::ffi::c_void;
    fn fclose(f: *mut std::ffi::c_void) -> i32;
}

extern "C" {
    fn rust_inifile_find(
        fp: *mut std::ffi::c_void,
        tag: *const c_char,
        section: *const c_char,
        num: i32,
        out: *mut c_char,
        out_cap: usize,
        lineno: *mut i32,
    ) -> i32;
}

const ERR_NONE: i32 = 0;
const ERR_SECTION_NOT_FOUND: i32 = 2;
const ERR_TAG_NOT_FOUND: i32 = 4;
const ERR_CONVERSION: i32 = 8;
const ERR_OVER_EXTENDED: i32 = 0x20;

struct TmpFile {
    path: String,
}

impl TmpFile {
    fn new(name: &str, content: &str) -> TmpFile {
        let mut p = std::env::temp_dir();
        p.push(format!("linuxcnc-inifile-test-{}-{}", std::process::id(), name));
        std::fs::write(&p, content).unwrap();
        TmpFile {
            path: p.to_str().unwrap().to_string(),
        }
    }
}

impl Drop for TmpFile {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.path);
    }
}

fn find(path: &str, tag: &str, section: Option<&str>, num: i32) -> (i32, String, i32) {
    let cpath = CString::new(path).unwrap();
    let ctag = CString::new(tag).unwrap();
    let csec = section.map(|s| CString::new(s).unwrap());
    let mut out = [0i8; 257 * 21];
    let mut lineno = -1;
    unsafe {
        let fp = fopen(cpath.as_ptr(), b"r\0".as_ptr() as *const c_char);
        assert!(!fp.is_null());
        let r = rust_inifile_find(
            fp,
            ctag.as_ptr(),
            match csec {
                Some(ref c) => c.as_ptr(),
                None => ptr::null(),
            },
            num,
            out.as_mut_ptr(),
            out.len(),
            &mut lineno,
        );
        fclose(fp);
        let text = if r == ERR_NONE {
            CStr::from_ptr(out.as_ptr()).to_str().unwrap().to_string()
        } else {
            String::new()
        };
        (r, text, lineno)
    }
}

#[test]
fn basic_section_and_tag() {
    let f = TmpFile::new("basic", "[SECTION]\nKEY = value  \nOTHER = 42\n");
    let (r, v, ln) = find(&f.path, "KEY", Some("SECTION"), 1);
    assert_eq!(r, ERR_NONE);
    assert_eq!(v, "value");
    assert_eq!(ln, 2);
    let (r, v, ln) = find(&f.path, "OTHER", Some("SECTION"), 1);
    assert_eq!(r, ERR_NONE);
    assert_eq!(v, "42");
    assert_eq!(ln, 3);
    // no section: first occurrence anywhere
    let (r, v, _) = find(&f.path, "KEY", None, 1);
    assert_eq!(r, ERR_NONE);
    assert_eq!(v, "value");
}

#[test]
fn equals_without_spaces_and_tag_terminators() {
    let f = TmpFile::new("eq", "[S]\nA=1\nB = 2\nC\t= 3\nD =\t4\n");
    for (tag, exp) in [("A", "1"), ("B", "2"), ("C", "3"), ("D", "4")] {
        let (r, v, _) = find(&f.path, tag, Some("S"), 1);
        assert_eq!(r, ERR_NONE, "{tag}");
        assert_eq!(v, exp, "{tag}");
    }
    // tag must be followed by whitespace or '='
    let f2 = TmpFile::new("prefix", "[S]\nXY = 1\nX = 2\n");
    let (r, v, _) = find(&f2.path, "X", Some("S"), 1);
    assert_eq!(r, ERR_NONE);
    assert_eq!(v, "2");
}

#[test]
fn missing_section_and_tag() {
    let f = TmpFile::new("missing", "[A]\nK = 1\n[B]\nK = 2\n");
    let (r, _, _) = find(&f.path, "K", Some("NOPE"), 1);
    assert_eq!(r, ERR_SECTION_NOT_FOUND);
    let (r, _, _) = find(&f.path, "MISSING", Some("A"), 1);
    assert_eq!(r, ERR_TAG_NOT_FOUND);
    // searching for a tag after the next section header fails (original stops at '[')
    let (r, _, _) = find(&f.path, "K", Some("A"), 2);
    assert_eq!(r, ERR_TAG_NOT_FOUND);
}

#[test]
fn duplicate_key_numbering() {
    let f = TmpFile::new("dup", "[S]\nK = one\nK = two\nK = three\n");
    assert_eq!(find(&f.path, "K", Some("S"), 1).1, "one");
    assert_eq!(find(&f.path, "K", Some("S"), 2).1, "two");
    assert_eq!(find(&f.path, "K", Some("S"), 3).1, "three");
    assert_eq!(find(&f.path, "K", Some("S"), 4).0, ERR_TAG_NOT_FOUND);
}

#[test]
fn no_section_search_crosses_section_headers() {
    let f = TmpFile::new("nosection", "[A]\nK = one\n[B]\nK = two\n");
    assert_eq!(find(&f.path, "K", None, 1).1, "one");
    assert_eq!(find(&f.path, "K", None, 2).1, "two");
}

#[test]
fn comments_blank_lines_and_whitespace() {
    let f = TmpFile::new(
        "comments",
        "# comment\n; comment\n\n   KEY   =   spaced value   \n   \t  \n",
    );
    let (r, v, ln) = find(&f.path, "KEY", None, 1);
    assert_eq!(r, ERR_NONE);
    assert_eq!(v, "spaced value");
    assert_eq!(ln, 4);
}

#[test]
fn backslash_line_continuation() {
    let f = TmpFile::new("extend", "[S]\nK = one \\\n two\\\n three\n");
    let (r, v, _) = find(&f.path, "K", Some("S"), 1);
    assert_eq!(r, ERR_NONE);
    assert_eq!(v, "one  two three");
}

#[test]
fn too_many_continuations_rejected() {
    let mut content = String::from("[S]\nK = start");
    for _ in 0..25 {
        content.push_str(" \\\n x");
    }
    content.push('\n');
    let f = TmpFile::new("extend_many", &content);
    let (r, _, _) = find(&f.path, "K", Some("S"), 1);
    assert_eq!(r, ERR_OVER_EXTENDED);
}

#[test]
fn dos_line_endings_warning_but_value_ok() {
    let f = TmpFile::new("dos", "[S]\r\nK = value\r\n");
    let (r, v, _) = find(&f.path, "K", Some("S"), 1);
    assert_eq!(r, ERR_NONE);
    assert_eq!(v, "value");
}

#[test]
fn ambiguous_carriage_return_is_error() {
    let f = TmpFile::new("cr", "[S]\nK = va\rlue\n");
    let (r, _, _) = find(&f.path, "K", Some("S"), 1);
    assert_eq!(r, ERR_CONVERSION);
}

#[test]
fn empty_value_returns_tag_not_found() {
    // AfterEqual returns NULL when nothing follows '='.
    let f = TmpFile::new("empty", "[S]\nK =\nJ = 1\n");
    let (r, _, _) = find(&f.path, "K", Some("S"), 1);
    assert_eq!(r, ERR_TAG_NOT_FOUND);
    let (r, v, _) = find(&f.path, "J", Some("S"), 1);
    assert_eq!(r, ERR_NONE);
    assert_eq!(v, "1");
}

#[test]
fn numeric_prefix_parsing() {
    let mut i = 0i32;
    unsafe {
        assert_eq!(rust_inifile_parse_int(b"10\0".as_ptr() as *const c_char, &mut i), 1);
        assert_eq!(i, 10);
        assert_eq!(rust_inifile_parse_int(b"0x10\0".as_ptr() as *const c_char, &mut i), 1);
        assert_eq!(i, 16);
        assert_eq!(rust_inifile_parse_int(b"010\0".as_ptr() as *const c_char, &mut i), 1);
        assert_eq!(i, 8);
        assert_eq!(rust_inifile_parse_int(b"  -5xyz\0".as_ptr() as *const c_char, &mut i), 1);
        assert_eq!(i, -5);
        assert_eq!(rust_inifile_parse_int(b"junk\0".as_ptr() as *const c_char, &mut i), 0);
    }
    let mut d = 0.0f64;
    unsafe {
        assert_eq!(rust_inifile_parse_double(b"1.25\0".as_ptr() as *const c_char, &mut d), 1);
        assert_eq!(d, 1.25);
        assert_eq!(rust_inifile_parse_double(b"-2e3tail\0".as_ptr() as *const c_char, &mut d), 1);
        assert_eq!(d, -2000.0);
        assert_eq!(rust_inifile_parse_double(b"nope\0".as_ptr() as *const c_char, &mut d), 0);
    }
}

#[repr(C)]
struct IntPair {
    pstr: *const c_char,
    value: i32,
}

#[repr(C)]
struct DoublePair {
    pstr: *const c_char,
    value: f64,
}

#[test]
fn enum_lookup_tables() {
    let a = CString::new("alpha").unwrap();
    let b = CString::new("beta").unwrap();
    let pairs = [
        IntPair { pstr: a.as_ptr(), value: 3 },
        IntPair { pstr: b.as_ptr(), value: 7 },
        IntPair { pstr: ptr::null(), value: 0 },
    ];
    let s = CString::new("BETA").unwrap();
    let mut out = 0i32;
    unsafe {
        assert_eq!(rust_inifile_lookup_int(pairs.as_ptr() as *const _, s.as_ptr(), &mut out), 1);
        assert_eq!(out, 7);
        let missing = CString::new("gamma").unwrap();
        assert_eq!(rust_inifile_lookup_int(pairs.as_ptr() as *const _, missing.as_ptr(), &mut out), 0);
    }
    let c = CString::new("mm").unwrap();
    let d = CString::new("inch").unwrap();
    let dpairs = [
        DoublePair { pstr: c.as_ptr(), value: 1.0 },
        DoublePair { pstr: d.as_ptr(), value: 25.4 },
        DoublePair { pstr: ptr::null(), value: 0.0 },
    ];
    let s2 = CString::new("InCh").unwrap();
    let mut od = 0.0f64;
    unsafe {
        assert_eq!(rust_inifile_lookup_double(dpairs.as_ptr() as *const _, s2.as_ptr(), &mut od), 1);
        assert_eq!(od, 25.4);
    }
}

#[test]
fn missing_key_does_not_match_section_header() {
    let f = TmpFile::new("section_tag", "[S]\n[T]\nK = 1\n");
    let (r, v, _) = find(&f.path, "T", Some("S"), 1);
    // searching for tag "T" while inside section S stops at the next '[' line
    assert_eq!(r, ERR_TAG_NOT_FOUND);
    let _ = v;
}

#[test]
fn numeric_overflow_does_not_modify_destination() {
    let mut i = 7;
    let mut f = 3.0;
    unsafe {
        for text in [c"2147483648", c"-2147483649", c"0x100000000"] {
            assert_eq!(rust_inifile_parse_int(text.as_ptr(), &mut i), 0);
            assert_eq!(i, 7);
        }
        for text in [c"nan", c"-inf", c"1e999"] {
            assert_eq!(rust_inifile_parse_double(text.as_ptr(), &mut f), 0);
            assert_eq!(f, 3.0);
        }
    }
}

#[test]
fn continued_entries_are_independent_and_can_exceed_a_physical_line() {
    let prefix = "x".repeat(200);
    let suffix = "y".repeat(90);
    let text = format!("[S]\nAPP=first\\\n cmd\nAPP={prefix}\\\n{suffix}\n");
    let f = TmpFile::new("long-app", &text);
    assert_eq!(find(&f.path, "APP", Some("S"), 2).1, format!("{prefix}{suffix}"));
    assert_eq!(find(&f.path, "APP", Some("S"), i32::MIN).1, "first cmd");
}
