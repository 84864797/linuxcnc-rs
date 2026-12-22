// SPDX-License-Identifier: GPL-2.0-only
//! Interpolation from LinuxCNC posemath, blendmath and spherical_arc.
//! Geometry is supplied in the same local basis as the C planner.
extern "C" {
    fn sqrt(x: f64) -> f64;
    fn sin(x: f64) -> f64;
    fn cos(x: f64) -> f64;
    fn acos(x: f64) -> f64;
}
pub mod trim;
pub mod junction;
type Point = [f64; 3];
fn root(x: f64) -> f64 {
    if x > 0. {
        unsafe { sqrt(x) }
    } else {
        0.
    }
}
fn sq(x: f64) -> f64 {
    x * x
}
fn norm2(p: Point) -> f64 {
    sq(p[0]) + sq(p[1]) + sq(p[2])
}
fn scale(p: Point, k: f64) -> Point {
    [p[0] * k, p[1] * k, p[2] * k]
}
fn add(p: Point, q: Point) -> Point {
    [p[0] + q[0], p[1] + q[1], p[2] + q[2]]
}
fn sub(p: Point, q: Point) -> Point {
    [p[0] - q[0], p[1] - q[1], p[2] - q[2]]
}
fn cross(a: Point, b: Point) -> Point {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn dot(a: Point, b: Point) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Line {
    pub start: Point,
    pub end: Point,
    pub unit: Point,
    pub length: f64,
    pub zero: i32,
}
impl Line {
    pub fn between(start: Point, end: Point) -> Self {
        let delta = [end[0] - start[0], end[1] - start[1], end[2] - start[2]];
        let length = root(norm2(delta));
        let zero = delta.iter().all(|&x| x > -1e-8 && x < 1e-8);
        let unit = if zero {
            [1., 0., 0.]
        } else {
            delta.map(|x| x / length)
        };
        Self {
            start,
            end,
            unit,
            length,
            zero: zero as i32,
        }
    }
    pub fn point(&self, d: f64) -> Point {
        if self.zero != 0 {
            self.end
        } else {
            add(self.start, scale(self.unit, d))
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Circle {
    pub center: Point,
    pub normal: Point,
    pub tangent: Point,
    pub perpendicular: Point,
    pub helix: Point,
    pub radius: f64,
    pub angle: f64,
    pub spiral: f64,
}
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Fit {
    pub quadratic: f64,
    pub linear: f64,
    pub length: f64,
    pub inward: i32,
}
impl Circle {
    pub fn fit(&self) -> Option<Fit> {
        if !(self.angle > 0. && self.radius > 0.) {
            return None;
        }
        let inward = self.spiral < 0.;
        let mut k = self.spiral / self.angle;
        let mut r = self.radius;
        if inward {
            k = -k;
            r += self.spiral;
        }
        let start = root(sq(r) + sq(k));
        let end = root(sq(r + k * self.angle) + sq(k));
        let b = (end - start) / (2. * self.angle);
        let fit = Fit {
            quadratic: b,
            linear: start,
            length: b * sq(self.angle) + start * self.angle,
            inward: inward as i32,
        };
        let error = self.parameter(&fit, 1.)? - self.angle;
        if error > 1e-6 || error < -1e-6 {
            None
        } else {
            Some(fit)
        }
    }
    fn parameter(&self, fit: &Fit, t: f64) -> Option<f64> {
        let t = if fit.inward != 0 { 1. - t } else { t };
        let c = -(t * fit.length);
        let d = sq(fit.linear) - 4. * fit.quadratic * c;
        if d < 0. {
            return None;
        }
        let angle = 2. * c / (-fit.linear - root(d));
        let result = if fit.inward != 0 {
            self.angle - angle
        } else {
            angle
        };
        if result.is_finite() {
            Some(result)
        } else {
            None
        }
    }
    pub fn point(&self, fit: &Fit, progress: f64) -> Option<Point> {
        let length = root(sq(fit.length) + norm2(self.helix));
        if length == 0. || self.angle == 0. {
            return None;
        }
        let angle = self.parameter(fit, progress / length)?;
        self.at_angle(angle)
    }
    fn at_angle(&self, angle: f64) -> Option<Point> {
        let radius = add(
            scale(self.tangent, unsafe { cos(angle) }),
            scale(self.perpendicular, unsafe { sin(angle) }),
        );
        let norm = root(norm2(radius));
        if norm == 0. {
            return None;
        }
        let unit = [radius[0] / norm, radius[1] / norm, radius[2] / norm];
        let t = angle / self.angle;
        let radial = add(radius, scale(unit, t * self.spiral));
        Some(add(self.center, add(radial, scale(self.helix, t))))
    }
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Arc {
    pub start: Point,
    pub end: Point,
    pub center: Point,
    pub r_start: Point,
    pub r_end: Point,
    pub tangent: Point,
    pub binormal: Point,
    pub radius: f64,
    pub spiral: f64,
    pub angle: f64,
    pub sine: f64,
    pub lead: f64,
}
impl Arc {
    /// arcInitFromPoints, with the tangent and plane supplied by the junction.
    pub fn from_points(
        start: Point,
        end: Point,
        center: Point,
        tangent: Point,
        binormal: Point,
        lead: f64,
    ) -> Result<Self, i32> {
        let r_start = sub(start, center);
        let r_end = sub(end, center);
        let radius = root(norm2(r_start));
        let other = root(norm2(r_end));
        if radius < 1e-12 || other < 1e-12 {
            return Err(-6);
        }
        let d = dot(scale(r_start, 1. / radius), scale(r_end, 1. / other));
        let angle = unsafe { acos(d) };
        if !angle.is_finite() || angle < 1e-6 || angle >= core::f64::consts::PI {
            return Err(-5);
        }
        Ok(Self {
            start,
            end,
            center,
            r_start,
            r_end,
            tangent,
            binormal,
            radius,
            spiral: other - radius,
            angle,
            sine: unsafe { sin(angle) },
            lead,
        })
    }
    /// Convert a planned fillet to the arc and retained incoming line.
    pub fn from_lines(
        a: &Line,
        b: &Line,
        blend: &crate::blend::Blend,
        consume: bool,
    ) -> Result<Self, i32> {
        if a.zero != 0
            || b.zero != 0
            || a.end != b.start
            || !(blend.trim > 0. && blend.trim <= a.length && blend.trim <= b.length)
        {
            return Err(-5);
        }
        let normal = unit(sub(b.unit, a.unit)).ok_or(-5)?;
        let binormal = unit(cross(a.unit, b.unit)).ok_or(-5)?;
        let distance = blend.radius / unsafe { sin(blend.theta) };
        let center = add(scale(normal, distance), a.end);
        let start = add(scale(a.unit, -blend.trim), a.end);
        let end = add(scale(b.unit, blend.trim), a.end);
        Self::from_points(
            start,
            end,
            center,
            a.unit,
            binormal,
            if consume { a.length - blend.trim } else { 0. },
        )
    }
    pub fn length(&self) -> f64 {
        self.radius * self.angle + self.lead
    }
    pub fn direction(&self, at_end: bool) -> Option<Point> {
        let r = if at_end { self.r_end } else { self.r_start };
        unit(add(
            scale(unit(r)?, self.spiral / self.angle),
            cross(self.binormal, r),
        ))
    }
    pub fn point(&self, progress: f64) -> Option<Point> {
        let d = progress - self.lead;
        if d <= 0. && self.lead > 0. {
            return Some(add(scale(self.tangent, d), self.start));
        }
        if self.radius == 0. || self.sine == 0. {
            return None;
        }
        let angle = d / self.radius;
        let a = unsafe { sin(self.angle - angle) } / self.sine;
        let b = unsafe { sin(angle) } / self.sine;
        Some(add(
            self.center,
            add(scale(self.r_start, a), scale(self.r_end, b)),
        ))
    }
}

/// # Safety
/// The two lines must be initialized and disjoint from the output arc.
#[no_mangle]
pub unsafe extern "C" fn planner_fillet(
    a: &Line,
    b: &Line,
    radius: f64,
    trim: f64,
    theta: f64,
    consume: i32,
    out: *mut Arc,
) -> i32 {
    let plan = crate::blend::Blend {
        radius,
        trim,
        theta,
        ..Default::default()
    };
    match Arc::from_lines(a, b, &plan, consume != 0) {
        Ok(arc) => {
            out.write(arc);
            0
        }
        Err(code) => code,
    }
}

#[no_mangle]
pub extern "C" fn arcTangent(arc: &Arc, out: &mut Point, at_end: i32) -> i32 {
    match arc.direction(at_end != 0) {
        Some(t) => {
            *out = t;
            0
        }
        None => -5,
    }
}

#[no_mangle]
pub extern "C" fn arcLength(arc: &Arc, out: &mut f64) -> i32 {
    *out = arc.length();
    0
}

#[test]
fn reject_degenerate_fillet() {
    let a = Line::between([0.; 3], [1., 0., 0.]);
    let b = Line::between(a.end, [2., 0., 0.]);
    let plan = crate::blend::Blend {
        radius: 0.1,
        trim: 0.1,
        theta: 0.5,
        ..Default::default()
    };
    assert!(Arc::from_lines(&a, &b, &plan, false).is_err());
    assert!(Arc::from_points(a.start, a.end, a.start, a.unit, b.unit, 0.).is_err());
    assert!(Arc::from_points(a.end, [-1., 0., 0.], a.start, a.unit, b.unit, 0.).is_err());
}

/// # Safety
/// Input is an initialized PmCircle and output a writable SpiralArcLengthFit.
#[no_mangle]
pub unsafe extern "C" fn findSpiralArcLengthFit(c: *const Circle, out: *mut Fit) -> i32 {
    match (*c).fit() {
        Some(f) => {
            out.write(f);
            0
        }
        None => -1,
    }
}
/// # Safety
/// Caller supplies a valid PmCircle, fit and writable, disjoint XYZ output.
#[no_mangle]
pub unsafe extern "C" fn planner_circle(
    c: *const Circle,
    f: *const Fit,
    d: f64,
    out: *mut Point,
) -> i32 {
    match (*c).point(&*f, d) {
        Some(p) => {
            out.write(p);
            0
        }
        None => -1,
    }
}
/// # Safety
/// Caller supplies an initialized PmCartLine and writable XYZ output.
#[no_mangle]
pub unsafe extern "C" fn pmCartLinePoint(l: *const Line, d: f64, out: *mut Point) -> i32 {
    out.write((*l).point(d));
    0
}
/// # Safety
/// Caller supplies an initialized SphericalArc and writable XYZ output.
#[no_mangle]
pub unsafe extern "C" fn arcPoint(a: *const Arc, d: f64, out: *mut Point) -> i32 {
    match (*a).point(d) {
        Some(p) => {
            out.write(p);
            0
        }
        None => -1,
    }
}

fn unit(p: Point) -> Option<Point> {
    let n = root(norm2(p));
    if n > 0. {
        Some(p.map(|x| x / n))
    } else {
        None
    }
}

/// # Safety
/// Geometry must match the motion type of the corresponding segment.
pub(crate) unsafe fn accel_vector(
    s: &crate::path::Segment,
    data: *const core::ffi::c_void,
    start: bool,
) -> Option<Point> {
    match s.c.motion {
        1 => Some((*data.cast::<Line9>()).xyz.unit),
        3 => Some(scale(
            (*data.cast::<Tap>()).xyz.unit,
            if start { 1. } else { -1. },
        )),
        2 => {
            let c = &(*data.cast::<Circle9>()).xyz;
            let p = c.at_angle(if start { 0. } else { c.angle })?;
            let r = add(p, scale(c.center, -1.));
            let n = c.normal;
            let tan = unit([
                n[1] * r[2] - n[2] * r[1],
                n[2] * r[0] - n[0] * r[2],
                n[0] * r[1] - n[1] * r[0],
            ])?;
            if !start {
                return Some(tan);
            }
            let inward = unit(add(c.center, scale(p, -1.)))?;
            unit(add(
                scale(tan, s.c.overall()),
                scale(inward, sq(0.5 * s.requested) / c.radius),
            ))
        }
        _ => None,
    }
}

#[repr(C)]
struct Line9 {
    xyz: Line,
    abc: Line,
    uvw: Line,
}
#[repr(C)]
struct Circle9 {
    xyz: Circle,
    abc: Line,
    uvw: Line,
    fit: Fit,
}
#[repr(C)]
struct Arc9 {
    xyz: Arc,
    abc: Point,
    uvw: Point,
}
#[repr(C)]
#[derive(Default)]
pub struct Tap {
    pub xyz: Line,
    pub aux: Line,
    abc: Point,
    uvw: Point,
    pub reversal: f64,
    pub scale: f64,
    pub spindle_revs: f64,
    pub state: i32,
}

/// Interpolate a segment at the current distance, start or endpoint.
/// The rigid tap state is an input, not a spindle command.
/// # Safety
/// data must point to the initialized tc_types.h geometry matching kind.
/// out must point to an exclusive EmcPose and is untouched on failure.
#[no_mangle]
pub unsafe extern "C" fn planner_pose(
    kind: i32,
    which: i32,
    progress: f64,
    target: f64,
    data: *const core::ffi::c_void,
    out: *mut [Point; 3],
) -> i32 {
    if data.is_null() || out.is_null() {
        return -1;
    }
    let d = match which {
        0 => progress,
        2 => target,
        _ => 0.,
    };
    let at = |l: &Line| l.point(d * l.length / target);
    let pose = match kind {
        1 => {
            let g = &*data.cast::<Line9>();
            [at(&g.xyz), at(&g.abc), at(&g.uvw)]
        }
        2 => {
            let g = &*data.cast::<Circle9>();
            match g.xyz.point(&g.fit, d) {
                Some(p) => [p, at(&g.abc), at(&g.uvw)],
                None => return -1,
            }
        }
        3 => {
            let g = &*data.cast::<Tap>();
            let line = if g.state > 2 { &g.aux } else { &g.xyz };
            [line.point(d), g.abc, g.uvw]
        }
        4 => {
            let g = &*data.cast::<Arc9>();
            match g.xyz.point(d) {
                Some(p) => [p, g.abc, g.uvw],
                None => return -1,
            }
        }
        _ => return -1,
    };
    out.write(pose);
    0
}

#[test]
fn inward_and_outward_helix() {
    for spiral in [-0.5, 0., 0.5] {
        let c = Circle {
            radius: 1.,
            tangent: [1., 0., 0.],
            perpendicular: [0., 1., 0.],
            helix: [0., 0., 2.],
            angle: core::f64::consts::FRAC_PI_2,
            spiral,
            ..Circle::default()
        };
        let f = c.fit().unwrap();
        let p = c.point(&f, root(sq(f.length) + 4.)).unwrap();
        assert!(p[0].abs() < 1e-12 && (p[1] - 1. - spiral).abs() < 1e-12);
        assert!((p[2] - 2.).abs() < 1e-12);
    }
    assert!(Circle::default().fit().is_none());
}
