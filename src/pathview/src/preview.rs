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

// Geometry is evaluated in configured order, including repeated and signed axes.
#[cfg(any(test, target_os = "linux"))]
struct Geometry<'a> {
    axes: &'a [u8],
    origin: [f64; 3],
    rotation_mask: u32,
    respect_offsets: bool,
}

#[cfg(any(test, target_os = "linux"))]
impl Geometry<'_> {
    fn vertex(&self, point: &[f64; 9]) -> [f64; 3] {
        let mut vertex = [0.; 3];
        let mut sign = 1.;
        for axis in self.axes {
            match axis {
                b'-' => { sign = -1.; continue; }
                b'X' => vertex[0] += point[0] * sign,
                b'Y' => vertex[1] += point[1] * sign,
                b'Z' => vertex[2] += point[2] * sign,
                b'U' => vertex[0] += point[6] * sign,
                b'V' => vertex[1] += point[7] * sign,
                b'W' => vertex[2] += point[8] * sign,
                b'A'..=b'C' => {
                    let rotary = usize::from(axis - b'A');
                    if self.rotation_mask & (1 << (rotary + 3)) != 0 {
                        let (x, y) = [(1, 2), (0, 2), (0, 1)][rotary];
                        let angle = point[rotary + 3] * sign * std::f64::consts::PI / 180.;
                        let (sin, cos) = angle.sin_cos();
                        let (mut a, mut b) = (vertex[x], vertex[y]);
                        if self.respect_offsets {
                            a -= self.origin[x];
                            b -= self.origin[y];
                        }
                        (vertex[x], vertex[y]) = (a * cos - b * sin, a * sin + b * cos);
                    }
                }
                _ => continue,
            }
            sign = 1.;
        }
        vertex
    }
}

#[cfg(any(test, target_os = "linux"))]
fn endpoints(row: &[u64], width: usize) -> ([f64; 9], [f64; 9]) {
    let mut start = [0.; 9];
    let mut end = [0.; 9];
    for i in 0..width {
        start[i] = f64::from_bits(row[1+i]);
        end[i] = f64::from_bits(row[1+width+i]);
    }
    (start, end)
}

#[cfg(any(test, target_os = "linux"))]
fn line_points(start: [f64; 9], end: [f64; 9], mut emit: impl FnMut([f64; 9], bool)) {
    if start[3..6] == end[3..6] {
        emit(end, true);
        return;
    }
    let delta = (3..6).map(|axis| (end[axis] - start[axis]).abs()).fold(0., f64::max);
    let steps = (delta / 10.).max(10.).ceil() as i32;
    for i in 1..=steps {
        let fraction = f64::from(i) / f64::from(steps);
        let point = std::array::from_fn(|j| fraction * end[j] + (1. - fraction) * start[j]);
        emit(point, i == steps);
    }
}

// Match pydraw_lines: bitwise continuity and separate strips on selection changes.
#[cfg(any(test, target_os = "linux"))]
fn strips(b: &Block, selection: bool, geometry: Option<&Geometry>, mut emit: impl FnMut(Event)) -> bool {
    if (geometry.is_none() && b.stride != XYZ) || b.low < i32::MIN as i64 || b.high > i32::MAX as i64 {
        return false;
    }
    let width = if b.stride == XYZ { 3 } else { 9 };
    let mut prev = None;
    let mut name = -1;
    let vertex = |point: &[f64; 9]| {
        Event::Vertex(match geometry {
            Some(geometry) => geometry.vertex(point),
            None => [point[0], point[1], point[2]],
        })
    };
    for row in b.words.chunks_exact(b.stride) {
        let line = row[0] as i32;
        let change = selection && line != name;
        let (start, end) = endpoints(row, width);
        if prev != Some(&row[1..1+width]) || change {
            if prev.is_some() {
                emit(Event::End);
            }
            emit(Event::Begin(if change { Some(line) } else { None }));
            name = line;
            emit(vertex(&start));
        }
        line_points(start, end, |point, _| emit(vertex(&point)));
        prev = Some(&row[1+width..1+2*width]);
    }
    if prev.is_some() {
        emit(Event::End);
    }
    true
}

#[cfg(target_os = "linux")]
fn draw_event(event: Event) {
    #[link(name = "GL")]
    extern "C" {
        fn glBegin(mode: u32);
        fn glEnd();
        fn glLoadName(name: u32);
        fn glVertex3dv(p: *const f64);
    }
    unsafe {
        match event {
            Event::Begin(name) => {
                if let Some(n) = name {
                    glLoadName(n as u32);
                }
                glBegin(0x0003); // GL_LINE_STRIP
            }
            Event::Vertex(v) => glVertex3dv(v.as_ptr()),
            Event::End => glEnd(),
        }
    }
}

#[cfg(target_os = "linux")]
#[no_mangle]
pub unsafe extern "C" fn pv_draw_xyz(block: *const Block, selection: i32) -> i32 {
    if block.is_null() {
        return 0;
    }
    strips(&*block, selection != 0, None, draw_event) as i32
}

/// # Safety
/// The context must be current and axes must contain len bytes.
#[cfg(target_os = "linux")]
#[no_mangle]
pub unsafe extern "C" fn pv_draw_geometry(
    block: *const Block, selection: i32, axes: *const u8, len: usize, origin: &[f64; 3],
    rotation_mask: u32, respect_offsets: i32,
) -> i32 {
    if block.is_null() || axes.is_null() {
        return 0;
    }
    let geometry = Geometry {
        axes: std::slice::from_raw_parts(axes, len),
        origin: *origin,
        rotation_mask,
        respect_offsets: respect_offsets != 0,
    };
    strips(&*block, selection != 0, Some(&geometry), draw_event) as i32
}

/// Draw the matching segments in the caller's GL_LINES primitive, and
/// accumulate the unprojected endpoints for the selection center.
///
/// # Safety
/// The current GL context and all supplied buffers must be valid.
#[cfg(target_os = "linux")]
#[no_mangle]
pub unsafe extern "C" fn pv_highlight(
    block: &Block, line: i64, axes: *const u8, len: usize, origin: &[f64; 3],
    rotation_mask: u32, respect_offsets: i32, sum: &mut [f64; 4],
) {
    if line < block.low || line > block.high {
        return;
    }
    let geometry = Geometry {
        axes: std::slice::from_raw_parts(axes, len),
        origin: *origin,
        rotation_mask,
        respect_offsets: respect_offsets != 0,
    };
    let width = if block.stride == XYZ { 3 } else { 9 };
    let vertex = |point: [f64; 9]| draw_event(Event::Vertex(geometry.vertex(&point)));
    for row in block.words.chunks_exact(block.stride) {
        if row[0] as i64 != line {
            continue;
        }
        let (start, end) = endpoints(row, width);
        vertex(start);
        line_points(start, end, |point, last| {
            vertex(point);
            if !last {
                vertex(point);
            }
        });
        for i in 0..3 {
            sum[i] += start[i];
            sum[i] += end[i];
        }
        sum[3] += 2.;
    }
}

#[repr(C)]
pub struct Dwell {
    line: i32,
    plane: i32,
    position: [f64; 3],
    color: [f64; 3],
}

/// # Safety
/// A current GL context and count initialized dwell records are required.
#[cfg(target_os = "linux")]
#[no_mangle]
pub unsafe extern "C" fn pv_draw_dwells(
    dwells: *const Dwell, count: usize, alpha: f64, selection: i32, lathe: i32,
) {
    #[link(name = "GL")]
    extern "C" {
        fn glBegin(mode: u32);
        fn glEnd();
        fn glLoadName(name: u32);
        fn glVertex3f(x: f32, y: f32, z: f32);
        fn glColor4d(r: f64, g: f64, b: f64, a: f64);
    }
    let delta = 0.015625;
    if selection == 0 {
        glBegin(0x0001); // GL_LINES
    }
    for dwell in std::slice::from_raw_parts(dwells, count) {
        if selection == 1 {
            glLoadName(dwell.line as u32);
            glBegin(0x0001);
        } else {
            glColor4d(dwell.color[0], dwell.color[1], dwell.color[2], alpha);
        }
        let (x, y) = if lathe == 1 || dwell.plane == 1 {
            (0, 2)
        } else if dwell.plane == 0 {
            (0, 1)
        } else {
            (1, 2)
        };
        let corners = if x == 1 {
            [(-1., -1.), (1., 1.), (1., -1.), (-1., 1.)]
        } else {
            [(-1., -1.), (1., 1.), (-1., 1.), (1., -1.)]
        };
        for index in [0, 1, 2, 3, 1, 0, 3, 2] {
            let mut point = dwell.position;
            point[x] += delta * corners[index].0;
            point[y] += delta * corners[index].1;
            glVertex3f(point[0] as f32, point[1] as f32, point[2] as f32);
        }
        if selection == 1 {
            glEnd();
        }
    }
    if selection == 0 {
        glEnd();
    }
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
        strips(&super::encode(rows).unwrap(), sel, None, |e| v.push(e));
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


#[test]
fn rotary_and_foam_geometry_preserve_selection_and_interpolation() {
    let point = |x: f64, a: f64, u: f64, v: f64| [x, 2., 0., a, 0., 0., u, v, 0.];
    let mut row = [0; FULL];
    row[0] = 42;
    let start = point(3., 0., 7., 8.);
    let end = point(3., 90., 7., 8.);
    for i in 0..9 {
        row[i+1] = start[i].to_bits();
        row[i+10] = end[i].to_bits();
    }
    let block = super::encode(&[row]).unwrap();
    let mut geometry = Geometry {
        axes: b"XYA-U",
        origin: [0., 1., 0.],
        rotation_mask: 8,
        respect_offsets: true,
    };
    let mut events = Vec::new();
    assert!(strips(&block, true, Some(&geometry), |e| events.push(e)));
    assert_eq!(events[0], Event::Begin(Some(42)));
    assert_eq!(events.len(), 13);
    let Event::Vertex(last) = events[11] else { panic!("missing endpoint") };
    assert_eq!((last[0], last[2]), (-4., 1.));
    assert!(last[1].abs() < 1e-14);
    geometry.axes = b"UV";
    assert_eq!(geometry.vertex(&end), [7., 8., 0.]);
}
