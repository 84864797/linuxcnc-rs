// SPDX-License-Identifier: GPL-2.0-only
//! Blend centre correction and trim amounts from emc/tp/blendmath.c.
use super::{acos, add, cross, dot, norm2, root, scale, sq, sub, unit, Arc, Point};

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Junction {
    pub point: Point,
    pub binormal: Point,
    pub normal: Point,
    pub first: Point,
    pub second: Point,
    pub center1: Point,
    pub center2: Point,
    pub radius1: f64,
    pub radius2: f64,
    pub radius: f64,
    pub tolerance: f64,
    pub convex1: i32,
    pub convex2: i32,
}

#[repr(C)]
#[derive(Clone, Copy)]
#[cfg_attr(test, derive(Debug))]
pub struct Trim {
    pub center: Point,
    /// Distance for lines, angle in radians for circles.
    pub first: f64,
    pub second: f64,
}

#[derive(Clone, Copy, PartialEq)]
pub enum Pair {
    LineArc,
    ArcLine,
    ArcArc,
}

fn angle(p: Point, c: Point, origin: Point) -> Option<f64> {
    let u = unit(sub(p, origin))?;
    let v = unit(sub(c, origin))?;
    Some(unsafe { acos(dot(v, u).clamp(-1., 1.)) })
}

impl Junction {
    fn offset(&self, r: f64, convex: i32) -> f64 {
        (if convex != 0 {
            -self.radius
        } else {
            self.radius
        }) + r
    }
    fn mixed(&self, line_first: bool) -> Option<Trim> {
        let (u, origin, d) = if line_first {
            (
                self.first,
                self.center2,
                self.offset(self.radius2, self.convex2),
            )
        } else {
            (
                self.second,
                self.center1,
                self.offset(self.radius1, self.convex1),
            )
        };
        let n = unit(cross(self.binormal, u))?;
        let delta = sub(origin, self.point);
        let x = dot(delta, u);
        let y = dot(delta, n);
        let b = 2. * x;
        let c = sq(x) - sq(d) + sq(self.radius - y);
        let disc = sq(b) - 4. * c;
        if disc < 0. {
            return None;
        }
        let mag = |v: f64| v.max(-v);
        let distance = mag((-b + root(disc)) / 2.).min(mag((-b - root(disc)) / 2.));
        let shift = add(
            scale(u, if line_first { -distance } else { distance }),
            scale(n, self.radius),
        );
        if root(norm2(shift)) - self.radius > self.tolerance {
            return None;
        }
        let center = add(self.point, shift);
        let phi = angle(self.point, center, origin)?;
        let (first, second) = if line_first {
            (distance, phi)
        } else {
            (phi, distance)
        };
        Some(Trim {
            center,
            first,
            second,
        })
    }
    fn arcs(&self) -> Option<Trim> {
        let d1 = self.offset(self.radius1, self.convex1);
        let d2 = self.offset(self.radius2, self.convex2);
        let delta = sub(self.center2, self.center1);
        let axis = unit(delta)?;
        let length = root(norm2(delta));
        let x = (-sq(d1) + sq(d2) - sq(length)) / (-2. * length);
        let y = root(sq(d1) - sq(x));
        let mut n = cross(self.binormal, axis);
        if dot(self.normal, n) < 0. {
            n = scale(n, -1.);
        }
        let along = scale(axis, x);
        let mut across = scale(unit(n)?, y);
        // Of the two intersections, use the one nearest the original corner.
        let base = add(sub(self.center1, self.point), along);
        if root(norm2(sub(base, across))) < root(norm2(add(base, across))) {
            across = scale(across, -1.);
        }
        let center = add(self.center1, add(along, across));
        if root(norm2(sub(center, self.point))) - self.radius > self.tolerance {
            return None;
        }
        Some(Trim {
            center,
            first: angle(self.point, center, self.center1)?,
            second: angle(self.point, center, self.center2)?,
        })
    }
    pub fn trim(&self, pair: Pair) -> Option<Trim> {
        if !(self.radius > 0. && self.tolerance >= 0. && self.tolerance.is_finite()) {
            return None;
        }
        let t = if pair == Pair::ArcArc {
            self.arcs()?
        } else {
            self.mixed(pair == Pair::LineArc)?
        };
        if t.center.iter().all(|v| v.is_finite()) && t.first.is_finite() && t.second.is_finite() {
            Some(t)
        } else {
            None
        }
    }
    /// Reconstruct a planar fillet for ordinary circular segments (no helix or spiral).
    /// Limits are available lengths for lines and remaining angles for arcs.
    pub fn planar_fillet(&self, pair: Pair, limits: [f64; 2]) -> Option<(Trim, Arc)> {
        let t = self.trim(pair)?;
        if !(t.first < limits[0] && t.second < limits[1]) {
            return None;
        }
        let project =
            |origin: Point, r: f64| Some(add(origin, scale(unit(sub(t.center, origin))?, r)));
        let start = if pair == Pair::LineArc {
            sub(self.point, scale(self.first, t.first))
        } else {
            project(self.center1, self.radius1)?
        };
        let end = if pair == Pair::ArcLine {
            add(self.point, scale(self.second, t.second))
        } else {
            project(self.center2, self.radius2)?
        };
        let tangent = unit(cross(self.binormal, sub(start, t.center)))?;
        let arc = Arc::from_points(start, end, t.center, tangent, self.binormal, 0.).ok()?;
        let eps = 1e-10 * self.radius.max(1.);
        if !(-eps..=eps).contains(&(arc.radius - self.radius))
            || !(-eps..=eps).contains(&arc.spiral)
        {
            return None;
        }
        Some((t, arc))
    }
}

impl super::Line {
    pub fn resized(mut self, length: f64, keep_end: bool) -> Option<Self> {
        if self.zero != 0 || !length.is_finite() || length <= f64::EPSILON {
            return None;
        }
        if keep_end {
            self.start = add(scale(self.unit, -length), self.end);
        } else {
            self.end = add(self.start, scale(self.unit, length));
        }
        self.length = length;
        Some(self)
    }
}

impl super::Circle {
    pub fn resized(mut self, angle: f64, keep_end: bool) -> Option<Self> {
        if !angle.is_finite()
            || angle <= f64::EPSILON
            || self.angle <= 0.
            || norm2(self.helix) > 1e-6
        {
            return None;
        }
        if keep_end {
            self.tangent = sub(self.at_angle(self.angle - angle)?, self.center);
            self.perpendicular = cross(self.normal, self.tangent);
            self.radius = root(norm2(self.tangent));
        }
        self.spiral *= angle / self.angle;
        self.angle = angle;
        Some(self)
    }
}

/// # Safety
/// A non-null line must be initialized and exclusively writable.
#[no_mangle]
pub unsafe extern "C" fn pmCartLineStretch(
    line: *mut super::Line,
    length: f64,
    keep_end: i32,
) -> i32 {
    if let Some(l) = line.as_mut() {
        if let Some(value) = l.resized(length, keep_end != 0) {
            *l = value;
            return 0;
        }
    }
    -1
}

/// # Safety
/// A non-null circle must be initialized and exclusively writable.
#[no_mangle]
pub unsafe extern "C" fn pmCircleStretch(
    circle: *mut super::Circle,
    angle: f64,
    keep_end: i32,
) -> i32 {
    if let Some(c) = circle.as_mut() {
        if let Some(value) = c.resized(angle, keep_end != 0) {
            *c = value;
            return 0;
        }
    }
    -1
}

/// # Safety
/// Input and writable result must be valid disjoint snapshots.
#[no_mangle]
pub unsafe extern "C" fn planner_trim(j: &Junction, kind: i32, out: *mut Trim) -> i32 {
    let pair = match kind {
        0 => Pair::LineArc,
        1 => Pair::ArcLine,
        2 => Pair::ArcArc,
        _ => return -1,
    };
    match j.trim(pair) {
        Some(t) => {
            out.write(t);
            0
        }
        None => -1,
    }
}

#[test]
fn trimmed_segments_meet_the_fillet() {
    use super::{Circle, Line};
    let j = Junction {
        first: [1., 0., 0.],
        second: [0., 1., 0.],
        binormal: [0., 0., 1.],
        normal: [-1., 1., 0.],
        center1: [0., 4., 0.],
        center2: [-4., 0., 0.],
        radius1: 4.,
        radius2: 4.,
        convex1: 1,
        convex2: 1,
        radius: 0.2,
        tolerance: 0.3,
        ..Default::default()
    };
    let angle = core::f64::consts::FRAC_PI_2;
    let a = Circle {
        center: j.center1,
        normal: j.binormal,
        tangent: [-4., 0., 0.],
        perpendicular: [0., -4., 0.],
        radius: 4.,
        angle,
        ..Default::default()
    };
    let b = Circle {
        center: j.center2,
        tangent: [4., 0., 0.],
        perpendicular: [0., 4., 0.],
        ..a
    };
    for pair in [Pair::LineArc, Pair::ArcLine, Pair::ArcArc] {
        let (t, arc) = j.planar_fillet(pair, [angle, angle]).unwrap();
        let start = if pair == Pair::LineArc {
            Line::between([-2., 0., 0.], j.point)
                .resized(2. - t.first, false)
                .unwrap()
                .end
        } else {
            let c = a.resized(angle - t.first, false).unwrap();
            c.at_angle(c.angle).unwrap()
        };
        let end = if pair == Pair::ArcLine {
            Line::between(j.point, [0., 2., 0.])
                .resized(2. - t.second, true)
                .unwrap()
                .start
        } else {
            b.resized(angle - t.second, true)
                .unwrap()
                .at_angle(0.)
                .unwrap()
        };
        assert!(norm2(sub(start, arc.point(0.).unwrap())) < 1e-24);
        assert!(norm2(sub(end, arc.point(arc.length()).unwrap())) < 1e-24);
    }
}

#[test]
fn planar_limits_and_tolerance() {
    let mut j = Junction {
        first: [1., 0., 0.],
        second: [0., 1., 0.],
        binormal: [0., 0., 1.],
        normal: [-1., 1., 0.],
        center1: [0., 4., 0.],
        center2: [-4., 0., 0.],
        radius1: 4.,
        radius2: 4.,
        convex1: 1,
        convex2: 1,
        radius: 0.2,
        tolerance: 0.3,
        ..Default::default()
    };
    for pair in [Pair::LineArc, Pair::ArcLine, Pair::ArcArc] {
        let (t, a) = j.planar_fillet(pair, [1., 1.]).unwrap();
        assert!(a.length() > 0. && t.first > 0. && t.second > 0.);
        assert!(j.planar_fillet(pair, [t.first, 1.]).is_none());
        assert!(j.planar_fillet(pair, [1., t.second]).is_none());
        assert!(Junction { tolerance: 0., ..j }.trim(pair).is_none());
    }
    j.center2 = j.center1;
    assert!(j.trim(Pair::ArcArc).is_none());
}
