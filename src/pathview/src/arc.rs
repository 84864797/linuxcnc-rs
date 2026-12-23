// SPDX-License-Identifier: GPL-2.0-or-later
//! Tessellate RS274 preview arcs in the same coordinate system as linear moves.
use std::f64::consts::{PI, TAU};

type Point = [f64; 9];

#[repr(C)]
pub struct Arc {
    start: Point,
    g5x: Point,
    g92: Point,
    rotation: [f64; 2],
    end: Point,
    center: [f64; 2],
    length_units: f64,
    plane: i32,
    turns: i32,
    division: i32,
}

fn rotate(x: f64, y: f64, cosine: f64, sine: f64) -> (f64, f64) {
    (x * cosine - y * sine, x * sine + y * cosine)
}

impl Arc {
    fn transform(&self, mut point: Point) -> Point {
        for (value, offset) in point.iter_mut().zip(self.g92) {
            *value += offset;
        }
        (point[0], point[1]) = rotate(point[0], point[1], self.rotation[0], self.rotation[1]);
        for (value, offset) in point.iter_mut().zip(self.g5x) {
            *value += offset;
        }
        point
    }

    fn generate(&self, mut emit: impl FnMut(usize, Point), capacity: usize) -> usize {
        let (x, y, z) = match self.plane {
            1 => (0, 1, 2),
            3 => (2, 0, 1),
            _ => (1, 2, 0),
        };
        let mut start = self.start;
        for (value, offset) in start.iter_mut().zip(self.g5x) {
            *value -= offset;
        }
        let (cosine, sine) = (self.rotation[0], self.rotation[1]);
        (start[0], start[1]) = (
            start[0] * cosine + start[1] * sine,
            -start[0] * sine + start[1] * cosine,
        );
        for (value, offset) in start.iter_mut().zip(self.g92) {
            *value -= offset;
        }
        let mut end = self.end;
        (end[x], end[y], end[z]) = (self.end[0], self.end[1], self.end[2]);

        let [cx, cy] = self.center;
        let (mut tx, mut ty) = (start[x] - cx, start[y] - cy);
        let first = ty.atan2(tx);
        let mut last = (end[y] - cy).atan2(end[x] - cx);
        let closed = (start[x] - end[x]).hypot(start[y] - end[y])
            * (25.4 * self.length_units) < 1e-8;
        if self.turns < 0 {
            if first < last {
                last -= TAU;
            }
            if closed {
                last -= TAU;
            }
            if self.turns < -1 {
                last += TAU * f64::from(self.turns + 1);
            }
        } else {
            if first > last {
                last += TAU;
            }
            if closed {
                last += TAU;
            }
            if self.turns > 1 {
                last += TAU * f64::from(self.turns - 1);
            }
        }
        let segments = f64::from(self.division) * (first - last).abs() / PI;
        if !segments.is_finite() || segments > f64::from(i32::MAX) {
            return 0;
        }
        let steps = (segments as usize).max(3);
        if capacity == 0 {
            return steps;
        }
        if capacity < steps {
            return 0;
        }
        let step = 1. / steps as f64;
        let (ds, dc) = ((last - first) * step).sin_cos();
        let delta = std::array::from_fn::<_, 9, _>(|i| end[i] - start[i]);
        for index in 0..steps - 1 {
            let f = (index + 1) as f64 * step;
            (tx, ty) = rotate(tx, ty, dc, ds);
            let mut point = std::array::from_fn(|i| start[i] + delta[i] * f);
            point[x] = tx + cx;
            point[y] = ty + cy;
            emit(index, self.transform(point));
        }
        emit(steps - 1, self.transform(end));
        steps
    }
}

/// Return the required count when called without an output buffer.
///
/// # Safety
/// A non-null output pointer must have room for capacity nine-axis points.
#[no_mangle]
pub unsafe extern "C" fn pv_arc(arc: &Arc, output: *mut Point, capacity: usize) -> usize {
    arc.generate(|index, point| output.add(index).write(point), if output.is_null() { 0 } else { capacity })
}
