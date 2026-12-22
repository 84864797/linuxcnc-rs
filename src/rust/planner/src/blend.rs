// SPDX-License-Identifier: GPL-2.0-only
//! Port of the scalar blend calculations in tc.c and blendmath.c
//! (Robert W. Ellenberg). Input geometry is supplied by the caller.
extern "C" {
    fn sin(x: f64) -> f64;
    fn cos(x: f64) -> f64;
    fn tan(x: f64) -> f64;
    fn sqrt(x: f64) -> f64;
}

fn root(x: f64) -> f64 {
    if x > 0. {
        unsafe { sqrt(x) }
    } else {
        0.
    }
}

pub fn tolerances(t1: f64, l1: f64, t2: f64, l2: f64) -> (f64, f64) {
    let cap1 = l1 * 0.25;
    let cap2 = l2 * 0.25;
    let a = if t1 == 0. { cap1 } else { t1 };
    let b = if t2 == 0. { cap2 } else { t2 };
    let nominal = a.min(b);
    (nominal.min(cap1).min(cap2), nominal)
}

/// # Safety
/// Both outputs must be writable doubles.
#[no_mangle]
pub unsafe extern "C" fn planner_tolerance(
    t1: f64,
    l1: f64,
    t2: f64,
    l2: f64,
    limit: *mut f64,
    nominal: *mut f64,
) {
    let (a, b) = tolerances(t1, l1, t2, l2);
    *limit = a;
    *nominal = b;
}

#[repr(C)]
#[derive(Default)]
#[cfg_attr(test, derive(Debug))]
pub struct Blend {
    pub tolerance: f64,
    pub l1: f64,
    pub l2: f64,
    pub requested: f64,
    pub acceleration: f64,
    pub theta: f64,
    pub phi: f64,
    pub normal_accel: f64,
    pub goal: f64,
    pub radius: f64,
    pub trim: f64,
    pub speed: f64,
    pub actual: f64,
    pub arc_length: f64,
}

impl Blend {
    pub fn compute(&mut self) -> bool {
        let theta = self.theta;
        let h = self.tolerance / (1. - unsafe { sin(theta) });
        let d = self.l1.min(self.l2).min(unsafe { cos(theta) } * h);
        let tangent = unsafe { tan(theta) };
        let radius = tangent * d;
        self.speed = root(self.normal_accel * radius).min(self.goal);
        let a = self.acceleration * 0.5;
        let time = root(2. * a * d).min(self.speed) / a;
        let equivalent = (time * self.speed / self.phi).min(radius);
        self.radius = (self.speed * self.speed / self.normal_accel).max(equivalent);
        self.trim = self.radius / tangent;
        self.actual = if self.speed > self.requested {
            self.requested
        } else {
            self.speed
        };
        self.arc_length = self.radius * self.phi;
        !(self.radius < 1e-12 || self.arc_length < 1e-6)
    }
}

/// # Safety
/// p must reference an initialized blend snapshot, exclusively owned.
#[no_mangle]
pub unsafe extern "C" fn planner_blend(p: *mut Blend) -> i32 {
    if (*p).compute() {
        0
    } else {
        -1
    }
}

/// # Safety
/// remaining must reference a writable double. A non-linear segment, IO
/// change, previous blend or spindle wait disallows consumption.
#[no_mangle]
pub unsafe extern "C" fn planner_consume(
    linear: i32,
    io: i32,
    prev: i32,
    wait: i32,
    length: f64,
    trim: f64,
    speed: f64,
    period: f64,
    cycles: i32,
    remaining: *mut f64,
) -> i32 {
    *remaining = 0.;
    if linear == 0 || io != 0 || prev != 0 || wait != 0 {
        return 0;
    }
    let left = length - trim;
    if left / speed < (cycles as f64) * period {
        *remaining = left;
        1
    } else {
        0
    }
}

#[test]
fn tolerance_and_short_lines() {
    assert_eq!(tolerances(0., 4., 2., 0.5), (0.125, 1.));
    let mut b = Blend {
        tolerance: 0.01,
        l1: 5.,
        l2: 3.,
        requested: 0.1,
        acceleration: 100.,
        theta: core::f64::consts::FRAC_PI_4,
        phi: core::f64::consts::FRAC_PI_2,
        normal_accel: 80.,
        goal: 2.,
        ..Blend::default()
    };
    assert!(b.compute());
    assert_eq!(b.actual, 0.1);
    assert!(b.trim <= b.l2);
    b.l2 = 1e-15;
    assert!(!b.compute());
    for (io, prev, wait) in [(0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1)] {
        let mut rem = 0.;
        let used =
            unsafe { planner_consume(1, io, prev, wait, 0.501, 0.5, 1., 0.001, 4, &mut rem) };
        assert_eq!(used, (io + prev + wait == 0) as i32);
        assert_eq!(rem > 0., used == 1);
    }
}
