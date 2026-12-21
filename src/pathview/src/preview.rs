// SPDX-License-Identifier: GPL-2.0-or-later
//! CPU preview operations. No interpreter, Python or GL context on worker threads.
use super::{Block, FULL, LIMIT, XYZ};

// Native records from the preview-only gcode module. The Python bytes
// payload need not be aligned. Keep the exact operation order of Translated.
#[no_mangle]
pub unsafe extern "C" fn pv_linear(
    dst: *mut [u64; FULL],
    input: *const u8,
    n: usize,
    state: *const [f64; 25],
    cursor: *mut [f64; 9],
    skip: i32,
) -> i32 {
    if n == 0
        || n > LIMIT
        || input.is_null()
        || state.is_null()
        || cursor.is_null()
        || (skip == 0 && dst.is_null())
    {
        return 0;
    }
    let m = &*state;
    let prev = &mut *cursor;
    for i in 0..n {
        let raw = std::ptr::read_unaligned(input.add(i * 80) as *const [u64; 10]);
        let mut pt = [0.; 9];
        for j in 0..9 {
            pt[j] = f64::from_bits(raw[j + 1]) + m[j];
        }
        if m[18] != 0. {
            let (x, y) = (pt[0], pt[1]);
            pt[0] = x * m[19] - y * m[20];
            pt[1] = x * m[20] + y * m[19];
        }
        for j in 0..9 {
            pt[j] += m[j + 9];
        }
        if skip == 0 {
            let row = &mut *dst.add(i);
            row[0] = raw[0];
            for j in 0..9 {
                row[j + 1] = prev[j].to_bits();
                row[j + 10] = pt[j].to_bits();
            }
            for j in 0..4 {
                row[j + 19] = m[j + 21].to_bits();
            }
        }
        *prev = pt;
    }
    1
}

// Accumulate by group, preserving addition order across block boundaries.
#[no_mangle]
pub unsafe extern "C" fn pv_metrics(
    block: *const Block,
    rapid: i32,
    speed: f64,
    out: *mut [f64; 2],
) -> i32 {
    if block.is_null() || out.is_null() || !speed.is_finite() || speed <= 0. {
        return 0;
    }
    let b = &*block;
    let end = if b.stride == XYZ { 4 } else { 10 };
    for row in b.words.chunks_exact(b.stride) {
        let delta = |i: usize| f64::from_bits(row[i + 1]) - f64::from_bits(row[i + end]);
        let (x, y, z) = (delta(0), delta(1), delta(2));
        let length = (x * x + y * y + z * z).sqrt();
        let rate = if rapid != 0 {
            speed
        } else {
            speed.min(f64::from_bits(row[b.stride - 4]))
        };
        if rate <= 0. {
            return 0;
        }
        (*out)[0] += length;
        (*out)[1] += length / rate;
    }
    1
}

// Python omits repeated starts only for the same immutable endpoint object.
// A staging buffer is transferred exclusively to this call on flush.
#[no_mangle]
pub unsafe extern "C" fn pv_finish_moves(
    rows: *mut [u64; FULL],
    n: usize,
    links: *const u8,
) -> *mut Block {
    if rows.is_null() || links.is_null() || n == 0 || n > LIMIT {
        return std::ptr::null_mut();
    }
    let data = std::slice::from_raw_parts_mut(rows, n);
    for i in 1..n {
        if *links.add(i) != 0 {
            let (prev, next) = data.split_at_mut(i);
            next[0][1..10].copy_from_slice(&prev[i - 1][10..19]);
        }
    }
    super::pv_block_new(rows, n)
}

// Expand a polyline into the staging block using one set of modal values.
// Caller provides n+1 independent nine-axis points, and n writable rows.
#[no_mangle]
pub unsafe extern "C" fn pv_chain(
    dst: *mut [u64; FULL],
    points: *const [u64; 9],
    n: usize,
    line: i64,
    modal: *const [u64; 4],
) -> i32 {
    if dst.is_null() || points.is_null() || modal.is_null() || n == 0 || n > LIMIT {
        return 0;
    }
    let pairs = std::slice::from_raw_parts(points, n + 1).windows(2);
    for (row, pair) in std::slice::from_raw_parts_mut(dst, n).iter_mut().zip(pairs) {
        row[0] = line as u64;
        row[1..10].copy_from_slice(&pair[0]);
        row[10..19].copy_from_slice(&pair[1]);
        row[19..].copy_from_slice(&*modal);
    }
    1
}

// Accumulate into four XYZ triples, preserving gcode.calc_extents ordering,
// comparison semantics and the caller's choice of final endpoint.
#[no_mangle]
pub unsafe extern "C" fn pv_bounds(
    block: *const Block,
    transform: *const [f64; 4],
    last: i32,
    out: *mut [f64; 12],
) -> i32 {
    if block.is_null() || out.is_null() {
        return 0;
    }
    let b = &*block;
    let dst = &mut *out;
    let update = |dst: &mut [f64; 12], p: &[u64], offset: &[u64]| {
        let mut xyz = [
            f64::from_bits(p[0]),
            f64::from_bits(p[1]),
            f64::from_bits(p[2]),
        ];
        if let Some(&[c, s, ox, oy]) = transform.as_ref() {
            let x = xyz[0] - ox;
            let y = xyz[1] - oy;
            xyz[0] = x * c - y * s + ox;
            xyz[1] = x * s + y * c + oy;
        }
        for i in 0..3 {
            let v = xyz[i];
            let t = v + f64::from_bits(offset[i]);
            if v < dst[i] {
                dst[i] = v
            }
            if v > dst[i + 3] {
                dst[i + 3] = v
            }
            if t < dst[i + 6] {
                dst[i + 6] = t
            }
            if t > dst[i + 9] {
                dst[i + 9] = t
            }
        }
    };
    for row in b.words.chunks_exact(b.stride) {
        update(dst, &row[1..4], &row[b.stride - 3..]);
    }
    if last != 0 {
        let row = &b.words[b.words.len() - b.stride..];
        let end = if b.stride == XYZ { 4 } else { 10 };
        update(dst, &row[end..end + 3], &row[b.stride - 3..]);
    }
    1
}

#[cfg(any(test, target_os = "linux"))]
#[derive(Debug, PartialEq)]
enum Event {
    Begin(Option<i32>),
    Vertex([f64; 3]),
    End,
}

// Match pydraw_lines: bitwise continuity and separate strips on selection
// changes. Only compact XYZ blocks with identity geometry are eligible.
#[cfg(any(test, target_os = "linux"))]
fn strips(b: &Block, selection: bool, mut emit: impl FnMut(Event)) -> bool {
    if b.stride != XYZ || b.low < i32::MIN as i64 || b.high > i32::MAX as i64 {
        return false;
    }
    let mut prev = None;
    let mut name = -1;
    let vertex = |p: &[u64]| {
        Event::Vertex([
            f64::from_bits(p[0]),
            f64::from_bits(p[1]),
            f64::from_bits(p[2]),
        ])
    };
    for r in b.words.chunks_exact(XYZ) {
        let line = r[0] as i32;
        let change = selection && line != name;
        if prev != Some(&r[1..4]) || change {
            if prev.is_some() {
                emit(Event::End)
            }
            emit(Event::Begin(if change { Some(line) } else { None }));
            name = line;
            emit(vertex(&r[1..4]));
        }
        emit(vertex(&r[4..7]));
        prev = Some(&r[4..7]);
    }
    if prev.is_some() {
        emit(Event::End)
    }
    true
}

#[cfg(target_os = "linux")]
#[no_mangle]
pub unsafe extern "C" fn pv_draw_xyz(block: *const Block, selection: i32) -> i32 {
    #[link(name = "GL")]
    extern "C" {
        fn glBegin(mode: u32);
        fn glEnd();
        fn glLoadName(name: u32);
        fn glVertex3dv(p: *const f64);
    }
    if block.is_null() {
        return 0;
    }
    strips(&*block, selection != 0, |e| match e {
        Event::Begin(name) => {
            if let Some(n) = name {
                glLoadName(n as u32)
            }
            glBegin(0x0003); // GL_LINE_STRIP
        }
        Event::Vertex(v) => glVertex3dv(v.as_ptr()),
        Event::End => glEnd(),
    }) as i32
}

#[test]
fn strips_and_chains() {
    let mut rows = [[0; FULL]; 3];
    let mut points = [[0; 9]; 4];
    for (i, p) in points.iter_mut().enumerate() {
        p[0] = (i as f64).to_bits()
    }
    unsafe {
        assert_eq!(
            pv_chain(rows.as_mut_ptr(), points.as_ptr(), 3, 7, &[0; 4]),
            1
        )
    }
    rows[2][0] = 8;
    let events = |rows: &[[u64; FULL]], sel| {
        let mut v = Vec::new();
        strips(&super::encode(rows).unwrap(), sel, |e| v.push(e));
        v
    };
    assert_eq!(events(&rows, false).len(), 6);
    let sel = events(&rows, true);
    assert_eq!(sel[0], Event::Begin(Some(7)));
    assert_eq!(sel[4], Event::End);
    assert_eq!(sel[5], Event::Begin(Some(8)));
    assert_eq!(sel[6], Event::Vertex([2., 0., 0.]));
    rows[1][2] = (-0.0f64).to_bits();
    assert_eq!(events(&rows, false).len(), 9);
    rows[1][6] = 1;
    assert!(events(&rows, false).is_empty());
}
