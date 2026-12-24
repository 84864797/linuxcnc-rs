// SPDX-License-Identifier: GPL-2.0-only
//! Tests for the tool table algorithms ported from tooldata_common.cc.
//! The storage bridges are mocked here so the line grammar, formatting,
//! load/save loops and index search can be tested without a HAL or mmap.
use linuxcnc_tooldata::*;
use std::ffi::{CStr, CString};
use std::os::raw::c_char;
use std::sync::Mutex;

const POCKETS: usize = CANON_POCKETS_MAX as usize;

struct Table {
    entries: Vec<ToolData>,
    last_index: i32,
}

static TABLE: Mutex<Option<Table>> = Mutex::new(None);

fn init_table() {
    let mut g = TABLE.lock().unwrap();
    *g = Some(Table {
        entries: vec![ToolData::empty(); POCKETS],
        last_index: 0,
    });
    // reset the C-side state that the tests use
    STATE.lock().unwrap().replace(StateBox::new());
}

#[allow(dead_code)]
struct StateBox(ToolState);
impl StateBox {
    fn new() -> StateBox {
        StateBox(ToolState {
            is_random_toolchanger: 0,
            nonrandom_idx: 0,
            add_init_initialized: 0,
            db_mode: 0,
        })
    }
}
static STATE: Mutex<Option<StateBox>> = Mutex::new(None);
static TEST_LOCK: Mutex<()> = Mutex::new(());

fn lock() -> std::sync::MutexGuard<'static, ()> {
    TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner())
}

#[no_mangle]
pub extern "C" fn tooldata_bridge_get(data: *mut ToolData, idx: i32) -> i32 {
    let g = TABLE.lock().unwrap();
    if idx < 0 || idx as usize >= POCKETS {
        return IDX_FAIL;
    }
    if let Some(t) = g.as_ref() {
        unsafe {
            *data = t.entries[idx as usize];
        }
        IDX_OK
    } else {
        IDX_FAIL
    }
}

#[no_mangle]
pub extern "C" fn tooldata_bridge_put(data: *const ToolData, idx: i32) -> i32 {
    let mut g = TABLE.lock().unwrap();
    if idx < 0 || idx as usize >= POCKETS {
        return IDX_FAIL;
    }
    if let Some(t) = g.as_mut() {
        t.entries[idx as usize] = unsafe { *data };
        if idx > t.last_index {
            t.last_index = idx;
        }
        IDX_OK
    } else {
        IDX_FAIL
    }
}

#[no_mangle]
pub extern "C" fn tooldata_bridge_reset() {
    let mut g = TABLE.lock().unwrap();
    if let Some(t) = g.as_mut() {
        for e in t.entries.iter_mut() {
            *e = ToolData::empty();
        }
    }
}

#[no_mangle]
pub extern "C" fn tooldata_bridge_last_index_set(idx: i32) {
    let mut g = TABLE.lock().unwrap();
    if let Some(t) = g.as_mut() {
        t.last_index = idx;
    }
}

#[no_mangle]
pub extern "C" fn tooldata_bridge_db_getall() -> i32 {
    -1
}

fn state() -> *mut ToolState {
    let mut g = STATE.lock().unwrap();
    if g.is_none() {
        *g = Some(StateBox::new());
    }
    let p = g.as_mut().unwrap();
    &mut p.0 as *mut ToolState
}

fn read_entry(line: &str) -> i32 {
    let c = CString::new(line).unwrap();
    unsafe { rust_tooldata_read_entry(c.as_ptr(), std::ptr::null_mut(), state()) }
}

fn entry_at(idx: i32) -> ToolData {
    let mut e = ToolData::empty();
    let r = tooldata_bridge_get(&mut e, idx);
    assert_eq!(r, IDX_OK);
    e
}

fn format(idx: i32, ignore_zero: i32, t: &ToolData, comment: Option<&str>) -> String {
    let mut buf = [0u8; CANON_TOOL_ENTRY_LEN];
    let c = comment.map(|s| CString::new(s).unwrap());
    let mut ptrs: Vec<*mut c_char> = vec![std::ptr::null_mut(); POCKETS as usize];
    if let Some(ref cs) = c {
        ptrs[idx as usize] = cs.as_ptr() as *mut c_char;
    }
    unsafe {
        rust_tooldata_format_toolline(
            idx,
            ignore_zero,
            t,
            ptrs.as_mut_ptr(),
            buf.as_mut_ptr() as *mut c_char,
            CANON_TOOL_ENTRY_LEN as i32,
            state(),
        );
    }
    let s = unsafe { CStr::from_ptr(buf.as_ptr() as *const c_char) };
    s.to_str().unwrap().to_string()
}

#[test]
fn tool_entry_init_defaults() {
    let _g = lock();
    let mut t = ToolData {
        toolno: 1,
        pocketno: 2,
        offset: [3.0; 9],
        diameter: 4.0,
        frontangle: 5.0,
        backangle: 6.0,
        orientation: 7,
    };
    unsafe { rust_tooldata_entry_init(&mut t) };
    assert_eq!(t.toolno, -1);
    assert_eq!(t.pocketno, -1);
    assert_eq!(t.offset, [0.0; 9]);
    assert_eq!(t.diameter, 0.0);
    assert_eq!(t.orientation, 0);
}

#[test]
fn canonical_line_parses_all_fields() {
    let _g = lock();
    init_table();
    unsafe {
        rust_tooldata_init(state(), 1);
        rust_tooldata_add_init(state(), 0);
    }
    let idx = read_entry("T7 P3 D1.5 X2 Y3 Z4 A5 B6 C7 U8 V9 W10 I11 J12 Q13 ; my comment\n");
    assert_eq!(idx, 3);
    let e = entry_at(3);
    assert_eq!(e.toolno, 7);
    assert_eq!(e.pocketno, 3);
    assert_eq!(e.diameter, 1.5);
    assert_eq!(e.offset, [2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0]);
    assert_eq!(e.frontangle, 11.0);
    assert_eq!(e.backangle, 12.0);
    assert_eq!(e.orientation, 13);
}

#[test]
fn comment_text_and_leading_semicolon() {
    let _g = lock();
    init_table();
    unsafe {
        rust_tooldata_init(state(), 1);
        rust_tooldata_add_init(state(), 0);
    }
    let mut buf = vec![0u8; 16];
    let mut ptrs = vec![std::ptr::null_mut::<c_char>(); POCKETS];
    ptrs[4] = buf.as_mut_ptr() as *mut c_char;
    let line = CString::new("T1 P4 ;hello world\n").unwrap();
    let idx = unsafe { rust_tooldata_read_entry(line.as_ptr(), ptrs.as_mut_ptr(), state()) };
    assert_eq!(idx, 4);
    let stored = unsafe { CStr::from_ptr(ptrs[4] as *const c_char) };
    assert_eq!(stored.to_str().unwrap(), "hello world");
    // Leading ';' is ignored and does not disturb the table.
    let comment = CString::new("; just a comment").unwrap();
    let before = entry_at(4);
    let r = unsafe { rust_tooldata_read_entry(comment.as_ptr(), std::ptr::null_mut(), state()) };
    assert_eq!(r, 0);
    let e = entry_at(4);
    assert_eq!(e.toolno, before.toolno);
}

#[test]
fn blank_and_invalid_lines() {
    let _g = lock();
    init_table();
    unsafe {
        rust_tooldata_init(state(), 1);
        rust_tooldata_add_init(state(), 0);
    }
    assert_eq!(read_entry("\n"), 0);
    assert_eq!(read_entry(" \n"), 0);
    assert_eq!(read_entry("T12 Zbad\n"), -1);
    assert_eq!(read_entry("T12 unknown\n"), -1);
}

#[test]
fn nonrandom_pocket_assignment_uses_counter() {
    let _g = lock();
    init_table();
    unsafe {
        rust_tooldata_init(state(), 0);
        rust_tooldata_add_init(state(), 1);
    }
    // P values are ignored for a nonrandom toolchanger: pockets count 1,2,3.
    assert_eq!(read_entry("T5 P50\n"), 1);
    assert_eq!(entry_at(1).toolno, 5);
    assert_eq!(entry_at(1).pocketno, 50);
    assert_eq!(read_entry("T6 P60\n"), 2);
    assert_eq!(entry_at(2).toolno, 6);
    assert_eq!(entry_at(2).pocketno, 60);
    // Counter advanced before the parse; a line with a malformed token still
    // consumes no further pocket when it fails on that token? It fails the
    // whole line and the counter is only advanced when P is seen.
    assert_eq!(read_entry("T7 Pbad\n"), -1);
    assert_eq!(read_entry("T8 P0\n"), 3);
    assert_eq!(entry_at(3).toolno, 8);
    assert_eq!(entry_at(3).pocketno, 0);
}

#[test]
fn random_toolchanger_uses_pocket_from_line() {
    let _g = lock();
    init_table();
    unsafe {
        rust_tooldata_init(state(), 1);
        rust_tooldata_add_init(state(), 0);
    }
    assert_eq!(read_entry("T5 P50\n"), 50);
    assert_eq!(entry_at(50).toolno, 5);
    assert_eq!(entry_at(50).pocketno, 50);
    assert_eq!(read_entry("T5 P51\n"), 51);
    assert_eq!(entry_at(51).toolno, 5);
}

#[test]
fn pocket_out_of_range_is_rejected() {
    let _g = lock();
    init_table();
    unsafe {
        rust_tooldata_init(state(), 1);
        rust_tooldata_add_init(state(), 0);
    }
    assert_eq!(read_entry("T1 P1001\n"), -1);
    assert_eq!(read_entry("T1 P-1\n"), -1);
}

#[test]
fn format_matches_the_original_spacing() {
    let _g = lock();
    init_table();
    unsafe { rust_tooldata_init(state(), 1) };
    let mut t = ToolData::empty();
    t.toolno = 1;
    t.pocketno = 2;
    t.diameter = 1.5;
    t.offset = [1.0, -2.0, 0.0, 0.25, -0.5, 10.0, 0.0, 0.0, 3.0];
    t.orientation = 3;
    let s = format(7, 1, &t, None);
    assert_eq!(
        s,
        "T1   P7   D+1.500000 X+1.000000 Y-2.000000 A+0.250000 B-0.500000 C+10.000000 W+3.000000 Q3"
    );
    // ignore_zero_values=0 also prints the zero fields with %.0f.
    let s = format(7, 0, &t, None);
    assert_eq!(
        s,
        "T1   P7   D+1.500000 X+1.000000 Y-2.000000 Z0 A+0.250000 B-0.500000 C+10.000000 U0 V0 W+3.000000 I0 J0 Q3"
    );
    // Comment is appended as " ;<comment>\n".
    let s = format(7, 1, &t, Some(" end mill"));
    assert!(s.ends_with(" ; end mill\n"), "{s}");
    // toolno/pocketno width padding
    let mut t2 = ToolData::empty();
    t2.toolno = 123;
    t2.pocketno = -5;
    let s = format(0, 1, &t2, None);
    assert_eq!(s, "T123 P0  ");
}

#[test]
fn find_index_matches_both_backend_rules() {
    let _g = lock();
    let mut tbl = vec![ToolData::empty(); 4];
    for (i, t) in tbl.iter_mut().enumerate() {
        t.toolno = -1;
        t.pocketno = i as i32;
    }
    tbl[0].toolno = 0;
    tbl[1].toolno = 5;
    tbl[2].toolno = 5;
    tbl[3].toolno = 9;
    let base = tbl.as_ptr();
    unsafe {
        // mmap: last_index=3 (count 4), random flag 0; toolno 0 returns pocket 0
        assert_eq!(rust_tooldata_find_index(base, 4, -1, 0, 1), -1);
        assert_eq!(rust_tooldata_find_index(base, 4, 0, 0, 1), 0);
        // nonrandom search for 5 prefers the first non-zero pocket
        assert_eq!(rust_tooldata_find_index(base, 4, 5, 0, 1), 1);
        assert_eq!(rust_tooldata_find_index(base, 4, 9, 0, 1), 3);
        // random: toolno 0 scans the table like any other
        assert_eq!(rust_tooldata_find_index(base, 4, 0, 1, 1), 0);
        // nml: no zero special case, scans the whole given count
        assert_eq!(rust_tooldata_find_index(base, 4, 0, 1, 0), 0);
        assert_eq!(rust_tooldata_find_index(base, 2, 9, 1, 0), -1);
        assert_eq!(rust_tooldata_find_index(base, 3, 9, 1, 0), -1);
        assert_eq!(rust_tooldata_find_index(base, 4, 9, 1, 0), 3);
    }
}

#[test]
fn load_and_save_roundtrip() {
    let _g = lock();
    init_table();
    unsafe {
        rust_tooldata_init(state(), 0);
    }
    let dir = std::env::temp_dir().join(format!(
        "linuxcnc-tooldata-test-{}",
        std::process::id()
    ));
    let _ = std::fs::create_dir_all(&dir);
    let path = dir.join("tool.tbl");
    std::fs::write(
        &path,
        "T1 P1 D0.125 X1 Y2 Z3 ; first tool\n\
         T2 P2 D0.250 ; second\n\
         ; a comment\n\
         bogus line\n",
    )
    .unwrap();

    let cpath = CString::new(path.to_str().unwrap()).unwrap();
    let mut comments: Vec<*mut c_char> = vec![std::ptr::null_mut(); POCKETS];
    let comment_store: Vec<Box<[u8; CANON_TOOL_ENTRY_LEN]>> = (0..POCKETS)
        .map(|_| Box::new([0u8; CANON_TOOL_ENTRY_LEN]))
        .collect();
    for (i, c) in comments.iter_mut().enumerate() {
        *c = comment_store[i].as_ptr() as *mut c_char;
    }

    let r = unsafe { rust_tooldata_load(cpath.as_ptr(), comments.as_mut_ptr(), state()) };
    assert_eq!(r, 0);
    let e1 = entry_at(1);
    assert_eq!(e1.toolno, 1);
    assert_eq!(e1.diameter, 0.125);
    assert_eq!(e1.offset[0], 1.0);
    let e2 = entry_at(2);
    assert_eq!(e2.toolno, 2);
    assert_eq!(e2.diameter, 0.25);
    let c1 = unsafe { CStr::from_ptr(comments[1] as *const c_char) };
    assert_eq!(c1.to_str().unwrap(), " first tool");
    let c2 = unsafe { CStr::from_ptr(comments[2] as *const c_char) };
    assert_eq!(c2.to_str().unwrap(), " second");

    let out = dir.join("out.tbl");
    let cout = CString::new(out.to_str().unwrap()).unwrap();
    let r = unsafe { rust_tooldata_save(cout.as_ptr(), comments.as_mut_ptr(), state()) };
    assert_eq!(r, 0);
    let saved = std::fs::read_to_string(&out).unwrap();
    assert!(saved.contains("T1   P1   D+0.125000 X+1.000000 Y+2.000000 Z+3.000000 ; first tool"),
            "{saved}");
    assert!(saved.contains("T2   P2   D+0.250000 ; second"), "{saved}");
    assert!(!saved.contains("bogus"));
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn table_comment_does_not_affect_tool_fields() {
    let _g = lock();
    init_table();
    unsafe {
        rust_tooldata_init(state(), 1);
        rust_tooldata_add_init(state(), 0);
    }
    assert_eq!(read_entry("T3 P7 ; just a comment\n"), 7);
    let e = entry_at(7);
    assert_eq!(e.toolno, 3);
    assert_eq!(e.pocketno, 7);
}

#[test]
fn layout_matches_canon_tool_table() {
    let _g = lock();
    assert_eq!(std::mem::size_of::<ToolData>(), 112);
    assert_eq!(std::mem::align_of::<ToolData>(), 8);
    assert_eq!(std::mem::size_of::<ToolState>(), 16);
    assert_eq!(std::mem::offset_of!(ToolData, toolno), 0);
    assert_eq!(std::mem::offset_of!(ToolData, pocketno), 4);
    assert_eq!(std::mem::offset_of!(ToolData, offset), 8);
    assert_eq!(std::mem::offset_of!(ToolData, diameter), 80);
    assert_eq!(std::mem::offset_of!(ToolData, frontangle), 88);
    assert_eq!(std::mem::offset_of!(ToolData, backangle), 96);
    assert_eq!(std::mem::offset_of!(ToolData, orientation), 104);
}

#[test]
fn invalid_numbers_and_failed_io() {
    let _guard = lock();
    init_table();
    unsafe {
        rust_tooldata_init(state(), 1);
        rust_tooldata_add_init(state(), 0);
    }
    assert_eq!(read_entry("T10 P0"), 0);
    for bad in ["T99 P4294967296", "T99 P0 Xinf", "T99 P0 Dnan", "T99 P0 Z1e999"] {
        assert_eq!(read_entry(bad), -1);
        assert_eq!(entry_at(0).toolno, 10);
    }
    unsafe {
        assert_eq!(rust_tooldata_load(c".".as_ptr(), std::ptr::null_mut(), state()), -1);
        assert_eq!(entry_at(0).toolno, 10);
        assert_eq!(rust_tooldata_save(c"/dev/full".as_ptr(), std::ptr::null_mut(), state()), -1);
    }
}

#[test]
fn comment_cannot_swallow_next_tool() {
    let _guard = lock();
    init_table();
    unsafe { rust_tooldata_init(state(), 1); }
    let mut t = ToolData::empty();
    t.toolno = 1;
    t.offset[0] = 1.0;
    let line = format(1, 1, &t, Some(&"a".repeat(235)));
    assert!(line.ends_with('\n'));
    assert_eq!(line.len(), 255);
}

#[test]
fn db_messages_have_one_terminator_and_preserve_physical_pockets() {
    let mut data = ToolData::empty();
    data.diameter = 2.0;
    let mut out = [0u8; 276];
    for (kind, op) in [(0, 'l'), (1, 'u'), (2, 'p')] {
        let rc = unsafe { rust_tooldata_db_message(kind, 17, 3000, &data, out.as_mut_ptr(), out.len()) };
        assert_eq!(rc, 0);
        let msg = CStr::from_bytes_until_nul(&out).unwrap().to_str().unwrap();
        assert!(msg.starts_with(&format!("{op} T17  P3000")));
        assert_eq!(msg.contains("D+2.000000"), kind == 2);
        assert!(msg.ends_with('\n'));
        assert_eq!(msg.matches('\n').count(), 1);
    }
}
