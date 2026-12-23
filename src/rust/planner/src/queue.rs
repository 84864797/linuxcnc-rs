// SPDX-License-Identifier: GPL-2.0-only
//! Port of emc/tp/tcq.c (Proctor, Shackleford, Radek).
//! The caller owns the storage. C supplies sizeof(TC_STRUCT) so Rust
//! never has to mirror its geometry union, state tags or synchronized IO.
use core::ptr::{self, null_mut};

const HISTORY: i32 = 200;
const MARGIN: i32 = HISTORY + 20;

/// Publish a prepared tail replacement and up to two additions under the
/// caller's exclusive queue ownership. Never overwrite reverse history.
/// # Safety
/// The queue and all non-null records must be valid and disjoint, with
/// width equal to the C trajectory record size.
#[no_mangle]
pub unsafe extern "C" fn planner_publish(
    q: &mut Queue,
    tail: *const u8,
    arc: *const u8,
    next: *const u8,
    width: usize,
) -> i32 {
    let count = if arc.is_null() { 1 } else { 2 };
    if !q.valid()
        || next.is_null()
        || width == 0
        || q.full != 0
        || q.len < 0
        || q.history < 0
        || q.len > q.size - count
        || q.history > q.size - count - q.len
        || !(0..q.size).contains(&q.end)
        || (!tail.is_null() && q.len == 0)
    {
        return -1;
    }
    if !tail.is_null() {
        ptr::copy_nonoverlapping(tail, q.slot(q.previous(q.end), width), width);
    }
    if !arc.is_null() {
        ptr::copy_nonoverlapping(arc, q.slot(q.end, width), width);
        q.end = q.advance(q.end, 1);
    }
    ptr::copy_nonoverlapping(next, q.slot(q.end, width), width);
    q.end = q.advance(q.end, 1);
    q.len += count;
    q.full = (q.end == q.start) as i32;
    0
}

#[repr(C)]
pub struct Queue {
    data: *mut u8,
    size: i32,
    len: i32,
    history: i32,
    start: i32,
    end: i32,
    reverse_end: i32,
    full: i32,
}

impl Queue {
    fn valid(&self) -> bool {
        !self.data.is_null() && self.size > 0
    }
    fn advance(&self, index: i32, n: i32) -> i32 {
        let tail = self.size - index;
        if n >= tail {
            n - tail
        } else {
            index + n
        }
    }
    fn previous(&self, index: i32) -> i32 {
        if index == 0 {
            self.size - 1
        } else {
            index - 1
        }
    }
    unsafe fn slot(&self, i: i32, width: usize) -> *mut u8 {
        self.data.add(i as usize * width)
    }
}

/// Writable forward slots before the same full-queue condition as tcqPut.
pub(crate) unsafe fn available_records(queue: *const Queue) -> i32 {
    match queue.as_ref() {
        Some(q) if q.valid() && q.full == 0 && (0..q.size).contains(&q.len) => q.size - q.len,
        _ => 0,
    }
}

// FFI contract for all calls: q is null or a valid TC_QUEUE_STRUCT. Create
// may receive uninitialized storage. Mutations require exclusive access.
// For width-bearing calls the adapter must supply the actual TC_STRUCT size.
#[no_mangle]
pub unsafe extern "C" fn tcqCreate(q: *mut Queue, size: i32, data: *mut u8) -> i32 {
    if q.is_null() || size < 1 || data.is_null() {
        return -1;
    }
    q.write(Queue {
        data,
        size,
        len: 0,
        history: 0,
        start: 0,
        end: 0,
        reverse_end: 0,
        full: 0,
    });
    0
}
#[no_mangle]
pub unsafe extern "C" fn tcqInit(q: *mut Queue) -> i32 {
    if q.is_null() {
        return -1;
    }
    tcqCreate(q, (*q).size, (*q).data)
}
#[no_mangle]
pub unsafe extern "C" fn tcqDelete(q: *mut Queue) -> i32 {
    if !q.is_null() {
        (*q).data = null_mut();
    }
    0
}
#[no_mangle]
pub unsafe extern "C" fn planner_put(q: *mut Queue, segment: *const u8, width: usize) -> i32 {
    if q.is_null() || segment.is_null() || width == 0 {
        return -1;
    }
    let q = &mut *q;
    if !q.valid() || q.full != 0 {
        return -1;
    }
    ptr::copy(segment, q.slot(q.end, width), width);
    q.len += 1;
    q.end = q.advance(q.end, 1);
    q.full = (q.end == q.start) as i32;
    0
}
#[no_mangle]
pub unsafe extern "C" fn tcqPopBack(q: *mut Queue) -> i32 {
    if q.is_null() {
        return -1;
    }
    let q = &mut *q;
    if !q.valid() || q.len < 1 {
        return -1;
    }
    q.end = q.previous(q.end);
    q.len -= 1;
    // tcq.c deliberately retained here: even a full queue keeps allFull.
    0
}
#[no_mangle]
pub unsafe extern "C" fn tcqPop(q: *mut Queue) -> i32 {
    if q.is_null() {
        return -1;
    }
    let q = &mut *q;
    if !q.valid() || (q.len < 1 && q.full == 0) {
        return -1;
    }
    q.start = q.advance(q.start, 1);
    q.full = 0;
    q.len -= 1;
    if q.history < HISTORY {
        q.history += 1
    } else {
        q.reverse_end = q.advance(q.reverse_end, 1);
    }
    0
}
#[no_mangle]
pub unsafe extern "C" fn tcqRemove(q: *mut Queue, n: i32) -> i32 {
    if n <= 0 {
        return 0;
    }
    if q.is_null() {
        return -1;
    }
    let q = &mut *q;
    if !q.valid() || (q.start == q.end && q.full == 0) || n > q.len {
        return -1;
    }
    q.start = q.advance(q.start, n);
    q.full = 0;
    q.len -= n;
    0
}
#[no_mangle]
pub unsafe extern "C" fn tcqBackStep(q: *mut Queue) -> i32 {
    if q.is_null() {
        return -1;
    }
    let q = &mut *q;
    if !q.valid() || q.start == q.reverse_end {
        return -1;
    }
    q.start = q.previous(q.start);
    q.len += 1;
    q.history -= 1;
    0
}
#[no_mangle]
pub unsafe extern "C" fn tcqLen(q: *const Queue) -> i32 {
    q.as_ref().filter(|q| q.valid()).map_or(-1, |q| q.len)
}
#[no_mangle]
pub unsafe extern "C" fn tcqFull(q: *const Queue) -> i32 {
    if q.is_null() || !(*q).valid() {
        return 1;
    }
    let q = &*q;
    if q.size <= MARGIN {
        q.full
    } else {
        (q.len >= q.size - MARGIN) as i32
    }
}
#[no_mangle]
pub unsafe extern "C" fn planner_item(q: *const Queue, n: i32, width: usize) -> *mut u8 {
    if n < 0 || n >= tcqLen(q) || width == 0 {
        return null_mut();
    }
    let q = &*q;
    // Keep the standalone object free of rustc 1.63's remainder panic path.
    match n.checked_rem(q.size) {
        Some(offset) => q.slot(q.advance(q.start, offset), width),
        None => null_mut(),
    }
}
#[no_mangle]
pub unsafe extern "C" fn planner_last(q: *const Queue, width: usize) -> *mut u8 {
    if q.is_null() || !(*q).valid() || (*q).len == 0 || width == 0 {
        return null_mut();
    }
    let q = &*q;
    q.slot(q.previous(q.end), width)
}

#[test]
fn reverse_margin_and_wrap() {
    let mut space = [0u8; 256];
    let mut raw = core::mem::MaybeUninit::<Queue>::uninit();
    unsafe {
        let q = raw.as_mut_ptr();
        assert_eq!(tcqCreate(q, 256, space.as_mut_ptr()), 0);
        for i in 0..600 {
            assert_eq!(planner_put(q, &(i as u8), 1), 0);
            assert_eq!(tcqPop(q), 0);
        }
        for i in (400..600).rev() {
            assert_eq!(tcqBackStep(q), 0);
            assert_eq!(*planner_item(q, 0, 1), i as u8);
        }
        assert_eq!(tcqBackStep(q), -1);
        assert_eq!(tcqFull(q), 1);
        assert_eq!(tcqRemove(q, 165), 0);
        assert_eq!(tcqFull(q), 0);
        assert_eq!(tcqDelete(q), 0);
        assert_eq!(tcqLen(q), -1);
    }
}
