// SPDX-License-Identifier: GPL-2.0-only
//! Plan a junction in caller-owned scratch records, before publishing either move.
use super::{
    trim::{Junction, Pair},
    *,
};
use crate::{
    blend::{tolerances, Blend},
    path::{Feed, Segment},
};
use core::ffi::c_void;

#[repr(C)]
pub struct Limits {
    velocity: Point,
    acceleration: Point,
    gap_cycles: i32,
    depth: i32,
}

impl Limits {
    // Max component of a unit tangent along a line or anywhere in a plane.
    fn project(&self, direction: Point, plane: bool, mut v: f64, mut a: f64) -> (f64, f64) {
        for i in 0..3 {
            let d = direction[i];
            let factor = if plane {
                root((1. - d * d).max(0.))
            } else {
                d.max(-d)
            };
            if factor > 0. && self.velocity[i] > 0. {
                v = v.min(self.velocity[i] / factor);
                a = a.min(self.acceleration[i] / factor);
            }
        }
        (v, a)
    }
}

/// # Safety
/// Geometry must match the snapshot's motion type and remain immutable.
#[no_mangle]
pub unsafe extern "C" fn planner_limit(
    s: &mut Segment,
    geometry: *const c_void,
    limits: &Limits,
) -> i32 {
    let (direction, plane, radius) = match Curve::read(s.c.motion, geometry) {
        Some(Curve::Straight(l)) if l.zero == 0 => (l.unit, false, 0.),
        Some(Curve::Circular(c)) if c.radius > 0. && s.c.ratio > 0. && s.c.ratio < 1. => {
            (c.normal, true, c.radius)
        }
        _ => return -1,
    };
    let squared = norm2(direction);
    if !(squared > 1. - 1e-10 && squared < 1. + 1e-10) {
        return -1;
    }
    let (mut speed, acc) = limits.project(direction, plane, s.maximum, s.c.max_accel);
    if plane {
        let normal = acc * root(1. - s.c.ratio * s.c.ratio);
        speed = speed.min(root(normal * radius));
    }
    if !(speed > 0. && acc > 0.) {
        return -1;
    }
    s.maximum = speed;
    s.c.max_accel = acc;
    0
}

#[repr(C)]
pub struct Choice {
    pub arc: Arc,
    pub speed: f64,
    pub acceleration: f64,
}

#[derive(Clone, Copy)]
enum Curve {
    Straight(Line),
    Circular(Circle),
}
impl Curve {
    unsafe fn read(kind: i32, p: *const c_void) -> Option<Self> {
        match kind {
            1 => Some(Self::Straight((*p.cast::<Line9>()).xyz)),
            2 => {
                let c = (*p.cast::<Circle9>()).xyz;
                if c.spiral != 0. || norm2(c.helix) != 0. {
                    return None;
                }
                Some(Self::Circular(c))
            }
            _ => None,
        }
    }
    fn endpoint(self, end: bool) -> Option<(Point, Point)> {
        match self {
            Self::Straight(l) => Some((if end { l.end } else { l.start }, l.unit)),
            Self::Circular(c) => {
                let p = c.at_angle(if end { c.angle } else { 0. })?;
                Some((p, unit(cross(c.normal, sub(p, c.center)))?))
            }
        }
    }
    fn available(self) -> f64 {
        match self {
            Self::Straight(l) => l.length,
            Self::Circular(c) => c.angle,
        }
    }
    fn resize(self, trim: f64, end: bool) -> Option<Self> {
        let left = self.available() - trim;
        match self {
            Self::Straight(l) => Some(Self::Straight(l.resized(left, end)?)),
            Self::Circular(c) => Some(Self::Circular(c.resized(left, end)?)),
        }
    }
    unsafe fn write(self, p: *mut c_void) -> Option<f64> {
        match self {
            Self::Straight(l) => {
                (*p.cast::<Line9>()).xyz = l;
                Some(l.length)
            }
            Self::Circular(c) => {
                let f = c.fit()?;
                let dst = &mut *p.cast::<Circle9>();
                dst.xyz = c;
                dst.fit = f;
                Some(f.length)
            }
        }
    }
}

fn generate(a: Curve, b: Curve, mut j: Junction, plan: &Blend) -> Option<(Curve, Arc, Curve)> {
    let (t1, t2, arc) = match (a, b) {
        (Curve::Straight(l), Curve::Straight(r)) => (
            plan.trim,
            plan.trim,
            Arc::from_lines(&l, &r, plan, false).ok()?,
        ),
        _ => {
            let mut pair = Pair::ArcArc;
            if let Curve::Circular(c) = a {
                if norm2(cross(c.normal, j.binormal)) > 1e-18 {
                    return None;
                }
                j.center1 = c.center;
                j.radius1 = c.radius;
                j.convex1 = (dot(c.normal, j.binormal) > 0.) as i32;
            } else {
                pair = Pair::LineArc;
            }
            if let Curve::Circular(c) = b {
                if norm2(cross(c.normal, j.binormal)) > 1e-18 {
                    return None;
                }
                j.center2 = c.center;
                j.radius2 = c.radius;
                j.convex2 = (dot(c.normal, j.binormal) > 0.) as i32;
            } else {
                pair = Pair::ArcLine;
            }
            let (t, arc) = j.planar_fillet(pair, [a.available() * 0.5, b.available() * 0.5])?;
            (t.first, t.second, arc)
        }
    };
    let left = a.resize(t1, false)?;
    let right = b.resize(t2, true)?;
    for (curve, end, point) in [(left, true, arc.start), (right, false, arc.end)] {
        let (p, t) = curve.endpoint(end)?;
        if !(norm2(sub(p, point)) <= 1e-18 && dot(t, arc.direction(!end)?) >= 1. - 1e-9) {
            return None;
        }
    }
    Some((left, arc, right))
}

/// Select the fastest feasible transition. Ties retain the earlier mode.
fn select(parabolic: f64, tangent: f64, arc: f64) -> i32 {
    if arc > parabolic && arc > tangent {
        2
    } else if tangent > parabolic {
        1
    } else {
        0
    }
}

/// # Safety
/// a,b and the matching geometry unions must be distinct writable scratch copies.
/// Return -1 for stop, 0 for parabolic, 1 for tangent or 2 for a new arc.
#[no_mangle]
pub unsafe extern "C" fn planner_join(
    a: &mut Segment,
    b: &mut Segment,
    pa: *mut c_void,
    pb: *mut c_void,
    feed: Feed,
    period: f64,
    limits: &Limits,
    out: &mut Choice,
) -> i32 {
    let (left, right) = match (Curve::read(a.c.motion, pa), Curve::read(b.c.motion, pb)) {
        (Some(l), Some(r)) => (l, r),
        _ => return -1,
    };
    let ((p, u), (q, v)) = match (left.endpoint(true), right.endpoint(false)) {
        (Some(l), Some(r)) => (l, r),
        _ => return -1,
    };
    if !(norm2(sub(p, q)) <= 1e-18) {
        return -1;
    }
    let d = dot(u, v).clamp(-1., 1.);
    if d <= -0.9993908270190958 {
        return -1;
    }
    let speed = a
        .speed(feed)
        .min(b.speed(feed))
        .min(a.c.length / (period * 1.02))
        .min(b.c.length / (period * 1.02));
    let acc = a.c.max_accel.min(b.c.max_accel);
    if !(speed > 0. && acc > 0. && period > 0.) {
        return -1;
    }
    if norm2(sub(u, v)) < 1e-20 {
        out.speed = speed;
        return 1;
    }
    let binormal = match unit(cross(u, v)) {
        Some(n) => n,
        None => return -1,
    };
    let (speed, acc) = limits.project(binormal, true, speed, acc);
    let theta = acos(-d) * 0.5;
    let (tol, _) = tolerances(a.tolerance, a.c.length, b.tolerance, b.c.length);
    let mut plan = Blend {
        l1: a.c.length * 0.5,
        l2: b.c.length * 0.5,
        tolerance: tol,
        requested: a.requested.min(b.requested),
        goal: speed,
        acceleration: acc,
        normal_accel: acc * root(0.75),
        theta,
        phi: core::f64::consts::PI - 2. * theta,
        ..Default::default()
    };
    let candidate = if plan.compute() {
        generate(
            left,
            right,
            Junction {
                point: p,
                first: u,
                second: v,
                normal: sub(v, u),
                binormal,
                radius: plan.radius,
                tolerance: tol,
                ..Default::default()
            },
            &plan,
        )
    } else {
        None
    };
    let arc_speed = candidate.map_or(0., |(l, arc, r)| {
        let length = |v: Curve| match v {
            Curve::Straight(line) => line.length,
            Curve::Circular(c) => c.angle * c.radius,
        };
        let sample = length(l).min(length(r)).min(arc.length()) / (period * 1.02);
        plan.speed.min(sample).min(root(
            2. * acc * length(r) * if b.c.motion == 2 { b.c.ratio } else { 1. },
        ))
    });
    let mut x = *a;
    let mut y = *b;
    x.junction_dot = d;
    y.c.blend_prev = 1;
    x.blend_limits(&mut y, feed);
    let parabolic = sin(theta) * (x.blend_speed + y.blend_speed) * 0.25;
    // With explicit axis budgets, avoid superposing two moves or a velocity jump.
    let mode = if limits.velocity[0] > 0. {
        if arc_speed > 0. {
            2
        } else {
            -1
        }
    } else {
        select(parabolic, a.kink_speed.min(speed), arc_speed)
    };
    if mode == 1 {
        out.speed = a.kink_speed.min(speed);
    }
    if mode == 2 {
        if let Some((l, arc, r)) = candidate {
            if let (Some(first), Some(second)) = (l.write(pa), r.write(pb)) {
                a.c.length = first;
                b.c.length = second;
                *out = Choice {
                    arc,
                    speed: arc_speed,
                    acceleration: acc,
                };
                return 2;
            }
        }
        return -1;
    }
    mode
}

#[test]
fn preference_order() {
    assert_eq!(select(1., 1., 1.), 0);
    assert_eq!(select(1., 2., 2.), 1);
    assert_eq!(select(1., 2., 3.), 2);
}
