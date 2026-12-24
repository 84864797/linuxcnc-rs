// SPDX-License-Identifier: GPL-2.0-only
//! Tool table algorithms ported from src/emc/tooldata/tooldata_common.cc.
//!
//! The mmap and NML backends keep the storage and expose three C bridges
//! (`tooldata_bridge_*`). This crate owns the module state (provided by C as
//! `ToolState`), the tool-table line grammar, formatting and the load/save
//! loops. No heap allocation, no Rust global state, no panics.
#![no_std]

use core::ffi::{c_char, c_int, c_long, c_void};
use core::ptr;

pub const CANON_POCKETS_MAX: i32 = 1001;
pub const CANON_TOOL_ENTRY_LEN: usize = 256;

/// Values of `toolidx_t` (tooldata.hh).
pub const IDX_OK: i32 = 0;
pub const IDX_FAIL: i32 = 2;

const DB_NOTUSED: i32 = 0;
const DB_ACTIVE: i32 = 1;

/// Mirrors `struct CANON_TOOL_TABLE` (emctool.h). `offset` holds the nine
/// doubles of `EmcPose`: tran.x, tran.y, tran.z, a, b, c, u, v, w.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct ToolData {
    pub toolno: i32,
    pub pocketno: i32,
    pub offset: [f64; 9],
    pub diameter: f64,
    pub frontangle: f64,
    pub backangle: f64,
    pub orientation: i32,
}

impl ToolData {
    pub const fn empty() -> ToolData {
        ToolData {
            toolno: -1,
            pocketno: -1,
            offset: [0.0; 9],
            diameter: 0.0,
            frontangle: 0.0,
            backangle: 0.0,
            orientation: 0,
        }
    }
}

/// Mirrors the file-static state of tooldata_common.cc. C owns the storage.
#[repr(C)]
pub struct ToolState {
    pub is_random_toolchanger: i32,
    pub nonrandom_idx: i32,
    pub add_init_initialized: i32,
    pub db_mode: i32,
}

extern "C" {
    fn tooldata_bridge_get(data: *mut ToolData, idx: i32) -> i32;
    fn tooldata_bridge_put(data: *const ToolData, idx: i32) -> i32;
    fn tooldata_bridge_reset();
    fn tooldata_bridge_last_index_set(idx: i32);
    fn tooldata_bridge_db_getall() -> i32;

    fn strtol(s: *const c_char, end: *mut *mut c_char, base: c_int) -> c_long;
    fn strtod(s: *const c_char, end: *mut *mut c_char) -> f64;
    fn fopen(path: *const c_char, mode: *const c_char) -> *mut c_void;
    fn fgets(s: *mut c_char, n: c_int, stream: *mut c_void) -> *mut c_char;
    fn fclose(stream: *mut c_void) -> c_int;
    fn ferror(stream: *mut c_void) -> c_int;
    fn fgetc(stream: *mut c_void) -> c_int;
    fn fprintf(stream: *mut c_void, fmt: *const c_char, ...) -> c_int;
    fn printf(fmt: *const c_char, ...) -> c_int;
    fn snprintf(buf: *mut c_char, n: usize, fmt: *const c_char, ...) -> c_int;
    static mut stderr: *mut c_void;
}

#[no_mangle]
pub unsafe extern "C" fn rust_tooldata_entry_init(out: *mut ToolData) {
    if !out.is_null() {
        *out = ToolData::empty();
    }
}

#[no_mangle]
pub unsafe extern "C" fn rust_tooldata_init(state: *mut ToolState, random_toolchanger: i32) {
    if !state.is_null() {
        (*state).is_random_toolchanger = if random_toolchanger != 0 { 1 } else { 0 };
    }
}

#[no_mangle]
pub unsafe extern "C" fn rust_tooldata_set_db(state: *mut ToolState, mode: i32) {
    if !state.is_null() {
        (*state).db_mode = mode;
    }
}

#[no_mangle]
pub unsafe extern "C" fn rust_tooldata_add_init(state: *mut ToolState, nonrandom_start_idx: i32) {
    if !state.is_null() {
        (*state).nonrandom_idx = nonrandom_start_idx;
        (*state).add_init_initialized = 1;
    }
}

/// Bounded length of a NUL-terminated byte string.
unsafe fn str_len(p: *const u8, max: usize) -> usize {
    let mut n = 0;
    while n < max && *p.add(n) != 0 {
        n += 1;
    }
    n
}

/// `strtok_r` over a mutable buffer. `s` is null to continue from `save`.
unsafe fn next_token(s: *mut u8, save: *mut *mut u8, delim: u8) -> *mut u8 {
    let mut p = if s.is_null() { *save } else { s };
    while *p == delim {
        p = p.add(1);
    }
    if *p == 0 {
        *save = p;
        return ptr::null_mut();
    }
    let start = p;
    while *p != 0 && *p != delim {
        p = p.add(1);
    }
    if *p == delim {
        *p = 0;
        *save = p.add(1);
    } else {
        *save = p;
    }
    start
}

/// `%d` prefix parse: matches `sscanf(..., "%d", ...)` for the values used by
/// tool tables (leading whitespace, optional sign, decimal digits).
unsafe fn parse_int(p: *const c_char) -> Option<i32> {
    let mut end: *mut c_char = ptr::null_mut();
    let v = strtol(p, &mut end, 10);
    if end == p as *mut c_char {
        None
    } else {
        i32::try_from(v).ok()
    }
}

/// `%lf` prefix parse via `strtod`, as `sscanf` does.
unsafe fn parse_double(p: *const c_char) -> Option<f64> {
    let mut end: *mut c_char = ptr::null_mut();
    let v = strtod(p, &mut end);
    if end == p as *mut c_char || !v.is_finite() {
        None
    } else {
        Some(v)
    }
}

unsafe fn unexpected() {
    fprintf(
        stderr,
        c"UNEXPECTED %s %d\n".as_ptr(),
        c"rust/tooldata/src/lib.rs".as_ptr(),
        line!() as c_int,
    );
}

unsafe fn parse_into(line: *const c_char, comments: *mut *mut c_char, st: &mut ToolState) -> i32 {
    if line.is_null() {
        return -1;
    }
    if st.add_init_initialized == 0 {
        fprintf(
            stderr,
            c"!!! PROBLEM no init %s\n".as_ptr(),
            c"emc/tooldata/tooldata_common.cc".as_ptr(),
        );
        return -1;
    }
    if *line as u8 == b';' {
        return 0;
    }

    let mut work = [0u8; CANON_TOOL_ENTRY_LEN];
    let base = work.as_mut_ptr();
    let mut i = 0usize;
    while i + 1 < CANON_TOOL_ENTRY_LEN {
        let c = *line.add(i) as u8;
        *base.add(i) = c;
        if c == 0 {
            break;
        }
        i += 1;
    }
    *base.add(CANON_TOOL_ENTRY_LEN - 1) = 0;

    let mut save: *mut u8 = ptr::null_mut();
    let buff = next_token(base, &mut save, b';');
    if buff.is_null() {
        return 0;
    }
    if str_len(buff, CANON_TOOL_ENTRY_LEN) <= 1 {
        return 0;
    }
    let comment = next_token(ptr::null_mut(), &mut save, b'\n');

    let mut toolno: i32 = -1;
    let mut diameter: f64 = 0.0;
    let mut frontangle: f64 = 0.0;
    let mut backangle: f64 = 0.0;
    let mut orientation: i32 = 0;
    let mut offset = [0.0f64; 9];
    let mut idx: i32 = 0;
    let mut realpocket: i32 = 0;
    let mut valid = true;

    let mut tok_save: *mut u8 = ptr::null_mut();
    let mut token = next_token(buff, &mut tok_save, b' ');
    while !token.is_null() {
        let first = *token;
        match (first as u8).to_ascii_uppercase() {
            b'T' => match parse_int(token.add(1) as *const c_char) {
                Some(v) => toolno = v,
                None => valid = false,
            },
            b'P' => match parse_int(token.add(1) as *const c_char) {
                Some(v) => {
                    idx = v;
                    realpocket = idx;
                    let mut skip = false;
                    if st.is_random_toolchanger == 0 {
                        if st.nonrandom_idx <= 0 || st.nonrandom_idx >= CANON_POCKETS_MAX {
                            printf(
                                c"Out-of-range nonrandom_idx=%d. Skipping tool=%d\n".as_ptr(),
                                st.nonrandom_idx as c_int,
                                toolno as c_int,
                            );
                            valid = false;
                            skip = true;
                        } else {
                            idx = st.nonrandom_idx;
                            st.nonrandom_idx += 1;
                        }
                    }
                    if !skip && (idx < 0 || idx >= CANON_POCKETS_MAX) {
                        printf(
                            c"max pocket number is %d. skipping tool %d\n".as_ptr(),
                            CANON_POCKETS_MAX - 1,
                            toolno as c_int,
                        );
                        valid = false;
                    }
                }
                None => valid = false,
            },
            b'D' => match parse_double(token.add(1) as *const c_char) {
                Some(v) => diameter = v,
                None => valid = false,
            },
            b'X' => match parse_double(token.add(1) as *const c_char) {
                Some(v) => offset[0] = v,
                None => valid = false,
            },
            b'Y' => match parse_double(token.add(1) as *const c_char) {
                Some(v) => offset[1] = v,
                None => valid = false,
            },
            b'Z' => match parse_double(token.add(1) as *const c_char) {
                Some(v) => offset[2] = v,
                None => valid = false,
            },
            b'A' => match parse_double(token.add(1) as *const c_char) {
                Some(v) => offset[3] = v,
                None => valid = false,
            },
            b'B' => match parse_double(token.add(1) as *const c_char) {
                Some(v) => offset[4] = v,
                None => valid = false,
            },
            b'C' => match parse_double(token.add(1) as *const c_char) {
                Some(v) => offset[5] = v,
                None => valid = false,
            },
            b'U' => match parse_double(token.add(1) as *const c_char) {
                Some(v) => offset[6] = v,
                None => valid = false,
            },
            b'V' => match parse_double(token.add(1) as *const c_char) {
                Some(v) => offset[7] = v,
                None => valid = false,
            },
            b'W' => match parse_double(token.add(1) as *const c_char) {
                Some(v) => offset[8] = v,
                None => valid = false,
            },
            b'I' => match parse_double(token.add(1) as *const c_char) {
                Some(v) => frontangle = v,
                None => valid = false,
            },
            b'J' => match parse_double(token.add(1) as *const c_char) {
                Some(v) => backangle = v,
                None => valid = false,
            },
            b'Q' => match parse_int(token.add(1) as *const c_char) {
                Some(v) => orientation = v,
                None => valid = false,
            },
            _ => {
                if (first as u8) != b'\n' {
                    valid = false;
                }
            }
        }
        token = next_token(ptr::null_mut(), &mut tok_save, b' ');
    }

    if !valid {
        return -1;
    }

    let mut tdata = ToolData::empty();
    if tooldata_bridge_get(&mut tdata, idx) != IDX_OK {
        unexpected();
        return -1;
    }
    if st.is_random_toolchanger != 0 && tdata.toolno != -1 {
        fprintf(
            stderr,
            c"WARNING: Attempt to assign multiple toolno.s to pocket %d\n".as_ptr(),
            realpocket as c_int,
        );
        fprintf(
            stderr,
            c"         %s %s()\n".as_ptr(),
            c"emc/tooldata/tooldata_common.cc".as_ptr(),
            c"tooldata_read_entry".as_ptr(),
        );
        fprintf(
            stderr,
            c"    WAS: pocket=%3d toolno=%3d\n".as_ptr(),
            tdata.pocketno as c_int,
            tdata.toolno as c_int,
        );
        fprintf(
            stderr,
            c"     IS: pocket=%3d toolno=%3d\n".as_ptr(),
            realpocket as c_int,
            toolno as c_int,
        );
    }
    tdata.toolno = toolno;
    tdata.pocketno = realpocket;
    tdata.offset = offset;
    tdata.diameter = diameter;
    tdata.frontangle = frontangle;
    tdata.backangle = backangle;
    tdata.orientation = orientation;
    if tooldata_bridge_put(&tdata, idx) == IDX_FAIL {
        unexpected();
        return -1;
    }
    if !comments.is_null() && !comment.is_null() {
        let dst = *comments.add(idx as usize);
        if !dst.is_null() {
            let n = str_len(comment, CANON_TOOL_ENTRY_LEN - 1);
            let mut j = 0usize;
            while j < n {
                *dst.add(j) = *comment.add(j) as c_char;
                j += 1;
            }
            *dst.add(n) = 0;
        }
    }
    idx
}

#[no_mangle]
pub unsafe extern "C" fn rust_tooldata_read_entry(
    input_line: *const c_char,
    ttcomments: *mut *mut c_char,
    state: *mut ToolState,
) -> i32 {
    if state.is_null() {
        return -1;
    }
    parse_into(input_line, ttcomments, &mut *state)
}

/// Appends bytes to the caller's formatted-line buffer (strncat semantics,
/// capped at 255 characters plus the NUL).
struct Out {
    p: *mut u8,
    cap: usize,
    len: usize,
    overflow: bool,
}

impl Out {
    unsafe fn new(p: *mut u8, cap: usize) -> Out {
        let mut len = 0usize;
        while len < cap && *p.add(len) != 0 {
            len += 1;
        }
        Out {
            p,
            cap,
            len,
            overflow: false,
        }
    }
    fn push(&mut self, bytes: &[u8]) {
        for &b in bytes {
            if self.len + 1 >= self.cap {
                self.overflow = true;
                break;
            }
            unsafe {
                *self.p.add(self.len) = b;
            }
            self.len += 1;
        }
    }
    unsafe fn finish(&mut self) {
        if self.cap > 0 && self.len < self.cap {
            *self.p.add(self.len) = 0;
        }
    }
}

/// Length of the C string in `buf`; the snprintf result always terminates it.
unsafe fn piece(buf: &[u8]) -> &[u8] {
    let n = str_len(buf.as_ptr(), buf.len());
    &buf[..n]
}

unsafe fn format_line(
    idx: i32,
    ignore_zero_values: bool,
    tdata: *const ToolData,
    comments: *mut *mut c_char,
    out: *mut u8,
    cap: usize,
    st: &ToolState,
    file_record: bool,
) -> bool {
    if tdata.is_null()
        || out.is_null()
        || cap == 0
        || (!comments.is_null() && !(0..CANON_POCKETS_MAX).contains(&idx))
    {
        return false;
    }
    let tdata = &*tdata;
    let mut w = Out::new(out, cap);
    let pocket = if st.is_random_toolchanger != 0 {
        idx
    } else {
        tdata.pocketno
    };
    let mut tmp = [0u8; CANON_TOOL_ENTRY_LEN - 1];
    let tp = tmp.as_mut_ptr() as *mut c_char;
    snprintf(
        tp,
        tmp.len(),
        c"T%-3d P%-3d".as_ptr(),
        tdata.toolno as c_int,
        pocket as c_int,
    );
    w.push(piece(&tmp));

    let items: [(u8, f64); 12] = [
        (b'D', tdata.diameter),
        (b'X', tdata.offset[0]),
        (b'Y', tdata.offset[1]),
        (b'Z', tdata.offset[2]),
        (b'A', tdata.offset[3]),
        (b'B', tdata.offset[4]),
        (b'C', tdata.offset[5]),
        (b'U', tdata.offset[6]),
        (b'V', tdata.offset[7]),
        (b'W', tdata.offset[8]),
        (b'I', tdata.frontangle),
        (b'J', tdata.backangle),
    ];
    for (letter, value) in items {
        if ignore_zero_values && value == 0.0 {
            continue;
        }
        let mut tmp2 = [0u8; 336]; // even DBL_MAX fits with %f
        if !value.is_finite() {
            *out = 0;
            return false;
        }
        let tp2 = tmp2.as_mut_ptr() as *mut c_char;
        if value != 0.0 {
            snprintf(tp2, tmp2.len(), c" %c%+f".as_ptr(), letter as c_int, value);
        } else {
            snprintf(tp2, tmp2.len(), c" %c%.0f".as_ptr(), letter as c_int, value);
        }
        w.push(piece(&tmp2));
    }
    if !ignore_zero_values || tdata.orientation != 0 {
        let mut tmp3 = [0u8; 32];
        let tp3 = tmp3.as_mut_ptr() as *mut c_char;
        snprintf(
            tp3,
            tmp3.len(),
            c" Q%d".as_ptr(),
            tdata.orientation as c_int,
        );
        w.push(piece(&tmp3));
    }
    let cp = if comments.is_null() {
        ptr::null_mut()
    } else {
        *comments.add(idx as usize)
    };
    // A disk record must fit one fgets including the newline. Never shorten
    // numeric fields or allow a long comment to absorb the following record.
    if w.overflow || (file_record && w.len + 2 > cap) {
        *out = 0;
        return false;
    }
    if !cp.is_null() && w.len + 4 <= cap {
        w.push(b" ;");
        let n = str_len(cp.cast(), cap - w.len - 2);
        for j in 0..n {
            let byte = *cp.add(j) as u8;
            if byte == b'\n' || byte == b'\r' {
                break;
            }
            w.push(&[byte]);
        }
    }
    if file_record || !cp.is_null() {
        w.push(b"\n");
    }
    w.finish();
    !w.overflow
}

#[no_mangle]
pub unsafe extern "C" fn rust_tooldata_format_toolline(
    idx: i32,
    ignore_zero_values: i32,
    tdata: *const ToolData,
    ttcomments: *mut *mut c_char,
    formatted_line: *mut c_char,
    formatted_line_len: i32,
    state: *const ToolState,
) {
    if state.is_null() {
        return;
    }
    let cap = if formatted_line_len <= 0 {
        0
    } else {
        formatted_line_len as usize
    };
    format_line(
        idx,
        ignore_zero_values != 0,
        tdata,
        ttcomments,
        formatted_line as *mut u8,
        cap,
        &*state,
        false,
    );
}

#[no_mangle]
pub unsafe extern "C" fn rust_tooldata_find_index(
    table: *const ToolData,
    count: i32,
    toolno: i32,
    random: i32,
    zero_special: i32,
) -> i32 {
    if toolno == -1 {
        return -1;
    }
    if zero_special != 0 && random == 0 && toolno == 0 {
        return 0;
    }
    let n = if count <= 0 {
        0
    } else if count > CANON_POCKETS_MAX {
        CANON_POCKETS_MAX
    } else {
        count
    };
    let mut found: i32 = -1;
    let mut idx: i32 = 0;
    while idx < n && !table.is_null() {
        if (*table.add(idx as usize)).toolno == toolno {
            found = idx;
            if found == 0 {
                idx += 1;
                continue;
            }
            break;
        }
        idx += 1;
    }
    found
}

/// `write_tool_line()` of tooldata_common.cc.
unsafe fn write_tool_line(
    fp: *mut c_void,
    idx: i32,
    comments: *mut *mut c_char,
    st: &ToolState,
) -> bool {
    let mut tdata = ToolData::empty();
    if tooldata_bridge_get(&mut tdata, idx) != IDX_OK {
        return false;
    }
    if tdata.toolno == -1 {
        return true;
    }
    let mut line = [0u8; CANON_TOOL_ENTRY_LEN];
    format_line(
        idx,
        true,
        &tdata,
        comments,
        line.as_mut_ptr(),
        line.len(),
        st,
        true,
    ) && fprintf(fp, c"%s".as_ptr(), line.as_ptr().cast::<c_char>()) >= 0
}

#[no_mangle]
pub unsafe extern "C" fn rust_tooldata_load(
    filename: *const c_char,
    ttcomments: *mut *mut c_char,
    state: *mut ToolState,
) -> i32 {
    if state.is_null() {
        return -1;
    }
    // DB callbacks reenter add_init/read_entry/save with the same state.
    // Do not hold an exclusive reference across that call.
    if (*state).db_mode == DB_ACTIVE {
        if tooldata_bridge_db_getall() != 0 {
            fprintf(
                stderr,
                c"\ntooldata_load: Failed to load tooldata from database\n\n".as_ptr(),
            );
            (*state).db_mode = DB_NOTUSED;
            return -1;
        }
        return 0;
    }
    if filename.is_null() {
        return -1;
    }
    let st = &mut *state;
    let fp = fopen(filename, c"r".as_ptr());
    if fp.is_null() {
        return -1;
    }
    // Check the first read before resetting a live table (e.g. EISDIR).
    let mut line = [0u8; CANON_TOOL_ENTRY_LEN];
    let base = line.as_mut_ptr();
    let mut next = fgets(base.cast(), line.len() as c_int, fp);
    if ferror(fp) != 0 {
        fclose(fp);
        return -1;
    }
    if !ttcomments.is_null() {
        let mut idx = 0i32;
        while idx < CANON_POCKETS_MAX {
            let p = *ttcomments.add(idx as usize);
            if !p.is_null() {
                *p = 0;
            }
            idx += 1;
        }
    }
    tooldata_bridge_reset();

    tooldata_bridge_last_index_set(0);
    st.nonrandom_idx = 1;
    st.add_init_initialized = 1;
    while !next.is_null() {
        let len = str_len(base, line.len());
        if len == line.len() - 1 && *base.add(len - 1) != b'\n' {
            // Never parse the remainder of an oversized line as a second tool.
            let ch = fgetc(fp);
            if ch != -1 && ch != 10 {
                fclose(fp);
                return -1;
            }
        }
        let entry_idx = parse_into(base as *const c_char, ttcomments, st);
        if entry_idx < 0 {
            printf(
                c"File: %s Unrecognized line skipped:\n    %s".as_ptr(),
                filename,
                base as *const c_char,
            );
            next = fgets(base.cast(), line.len() as c_int, fp);
            continue;
        }
        if st.is_random_toolchanger == 0 {
            let mut spindletool = ToolData::empty();
            if tooldata_bridge_get(&mut spindletool, 0) != IDX_OK {
                fclose(fp);
                return -1;
            }
            let mut edata = ToolData::empty();
            if tooldata_bridge_get(&mut edata, entry_idx) != IDX_OK {
                fclose(fp);
                return -1;
            }
            if spindletool.toolno == edata.toolno {
                spindletool = edata;
                if tooldata_bridge_put(&spindletool, 0) == IDX_FAIL {
                    fclose(fp);
                    return -1;
                }
            }
        }
        next = fgets(base.cast(), line.len() as c_int, fp);
    }
    let failed = ferror(fp) != 0;
    if fclose(fp) != 0 || failed {
        -1
    } else {
        0
    }
}

#[no_mangle]
pub unsafe extern "C" fn rust_tooldata_save(
    filename: *const c_char,
    ttcomments: *mut *mut c_char,
    state: *mut ToolState,
) -> i32 {
    if state.is_null() {
        return -1;
    }
    let st = &mut *state;
    let mut name = filename;
    if st.db_mode == DB_ACTIVE {
        if st.is_random_toolchanger == 0 {
            return 0;
        }
        name = c"./db_spindle.tbl".as_ptr();
    } else if name.is_null() || *name == 0 {
        unexpected();
        if name.is_null() {
            return -1;
        }
    }
    let fp = fopen(name, c"w".as_ptr());
    if fp.is_null() {
        return -1;
    }
    let ok = rust_tooldata_write(fp, ttcomments, st) == 0;
    if fclose(fp) != 0 || !ok {
        -1
    } else {
        0
    }
}

/// Write to a caller-owned stream. C++ handles atomic replacement of existing files.
#[no_mangle]
pub unsafe extern "C" fn rust_tooldata_write(
    fp: *mut c_void,
    ttcomments: *mut *mut c_char,
    state: *const ToolState,
) -> i32 {
    if fp.is_null() || state.is_null() {
        return -1;
    }
    let st = &*state;
    let first = if st.is_random_toolchanger != 0 { 0 } else { 1 };
    let end = if st.db_mode == DB_ACTIVE {
        1
    } else {
        CANON_POCKETS_MAX
    };
    let ok = (first..end).all(|idx| write_tool_line(fp, idx, ttcomments, st)) && ferror(fp) == 0;
    if ok {
        0
    } else {
        -1
    }
}

/// Encode a v2.1 database notification. The transport owns the final newline.
#[no_mangle]
pub unsafe extern "C" fn rust_tooldata_db_message(
    kind: i32,
    tool: i32,
    pocket: i32,
    entry: *const ToolData,
    out: *mut u8,
    cap: usize,
) -> i32 {
    if out.is_null() || cap < 5 || entry.is_null() {
        return -1;
    }
    let op = match kind {
        0 => b'l',
        1 => b'u',
        2 => b'p',
        _ => return -1,
    };
    let mut t = if kind == 2 { *entry } else { ToolData::empty() };
    t.toolno = tool;
    t.pocketno = pocket;
    let state = ToolState {
        is_random_toolchanger: 0,
        nonrandom_idx: 0,
        add_init_initialized: 0,
        db_mode: DB_ACTIVE,
    };
    *out = op;
    *out.add(1) = b' ';
    *out.add(2) = 0;
    if format_line(
        pocket,
        kind != 2,
        &t,
        ptr::null_mut(),
        out.add(2),
        cap - 2,
        &state,
        true,
    ) {
        0
    } else {
        -1
    }
}
