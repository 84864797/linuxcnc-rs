// SPDX-License-Identifier: GPL-2.0-only
// Port of emc/kinematics/cubic.c, derived from Fred Proctor and Will Shackleford.
// Preserve cubic.h layout, including C int flags and optional outputs.
#[repr(C)]
#[derive(Default, Clone, Copy)]
#[cfg_attr(test, derive(Debug))]
pub struct Coeff {
    pub a: f64,
    pub b: f64,
    pub c: f64,
    pub d: f64,
}

#[repr(C)]
#[derive(Default, Clone, Copy)]
#[cfg_attr(test, derive(Debug))]
pub struct Cubic {
    configured: i32,
    segment: f64,
    rate: i32,
    time: f64,
    step: f64,
    x: [f64; 4],
    wp: [f64; 2],
    vel: [f64; 2],
    filled: i32,
    need: i32,
    coeff: Coeff,
}

impl Cubic {
    fn configure(&mut self, flag: i32) {
        self.configured |= flag;
        if self.configured == 3 {
            self.step = self.segment / self.rate as f64;
        }
    }
    fn add(&mut self, p: f64) -> i32 {
        if self.configured != 3 || self.need == 0 {
            return -1;
        }
        self.x = if self.filled == 0 {
            [p; 4]
        } else {
            [self.x[1], self.x[2], self.x[3], p]
        };
        self.filled = 1;
        let [w, x, y, z] = self.x;
        let dt = self.segment;
        self.wp = [(w + 4. * x + y) / 6., (x + 4. * y + z) / 6.];
        self.vel = [(y - w) / (2. * dt), (z - x) / (2. * dt)];
        let [v, u] = self.vel;
        let b = 3. * (self.wp[1] - self.wp[0]) / (dt * dt) - (2. * v + u) / dt;
        let a = (u - v) / (3. * (dt * dt)) - (2. * b) / (3. * dt);
        self.coeff = Coeff {
            a,
            b,
            c: v,
            d: self.wp[0],
        };
        self.time = 0.;
        self.need = 0;
        0
    }
}

// C ABI: initialized, exclusively owned CUBIC_STRUCT except for cubicInit,
// which also accepts uninitialized storage. Null optional outputs are allowed.
#[no_mangle]
pub unsafe extern "C" fn cubicInit(p: *mut Cubic) -> i32 {
    if p.is_null() {
        return -1;
    }
    p.write(Cubic {
        need: 1,
        ..Cubic::default()
    });
    0
}
#[no_mangle]
pub unsafe extern "C" fn cubicDrain(p: *mut Cubic) -> i32 {
    if p.is_null() {
        return -1;
    }
    let s = &mut *p;
    s.x = [0.; 4];
    s.wp = [0.; 2];
    s.vel = [0.; 2];
    s.filled = 0;
    s.need = 1;
    s.coeff = Coeff::default();
    0
}
#[no_mangle]
pub unsafe extern "C" fn cubicSetSegmentTime(p: *mut Cubic, t: f64) -> i32 {
    if p.is_null() || t <= 0. {
        return -1;
    }
    (*p).segment = t;
    (*p).configure(1);
    0
}
#[no_mangle]
pub unsafe extern "C" fn cubicSetInterpolationRate(p: *mut Cubic, r: i32) -> i32 {
    if p.is_null() || r <= 0 {
        return -1;
    }
    (*p).rate = r;
    (*p).configure(2);
    0
}
#[no_mangle]
pub unsafe extern "C" fn cubicGetSegmentTime(p: *const Cubic) -> f64 {
    p.as_ref().map_or(0., |s| s.segment)
}
#[no_mangle]
pub unsafe extern "C" fn cubicGetInterpolationRate(p: *const Cubic) -> i32 {
    p.as_ref().map_or(0, |s| s.rate)
}
#[no_mangle]
pub unsafe extern "C" fn cubicGetInterpolationIncrement(p: *const Cubic) -> f64 {
    p.as_ref().map_or(0., |s| s.step)
}
#[no_mangle]
pub unsafe extern "C" fn cubicGetCubicCoeff(p: *const Cubic) -> Coeff {
    p.as_ref()
        .filter(|s| s.filled != 0)
        .map_or(Coeff::default(), |s| s.coeff)
}
#[no_mangle]
pub unsafe extern "C" fn cubicFilled(p: *const Cubic) -> i32 {
    p.as_ref().map_or(0, |s| s.filled)
}
#[no_mangle]
pub unsafe extern "C" fn cubicNeedNextPoint(p: *const Cubic) -> i32 {
    p.as_ref().map_or(0, |s| s.need)
}
#[no_mangle]
pub unsafe extern "C" fn cubicAddPoint(p: *mut Cubic, x: f64) -> i32 {
    p.as_mut().map_or(-1, |s| s.add(x))
}
#[no_mangle]
pub unsafe extern "C" fn cubicOffset(p: *mut Cubic, x: f64) -> i32 {
    if p.is_null() || (*p).configured != 3 {
        return -1;
    }
    let s = &mut *p;
    for a in &mut s.x {
        *a += x
    }
    for a in &mut s.wp {
        *a += x
    }
    s.coeff.d += x;
    0
}
#[no_mangle]
pub unsafe extern "C" fn cubicInterpolate(
    p: *mut Cubic,
    x: *mut f64,
    v: *mut f64,
    acc: *mut f64,
    j: *mut f64,
) -> f64 {
    if p.is_null() || (*p).configured != 3 {
        return 0.;
    }
    let s = &mut *p;
    if s.need != 0 {
        s.add(s.x[3]);
    }
    let Coeff { a, b, c, d } = s.coeff;
    let t = s.time;
    let pos = a * (t * t * t) + b * (t * t) + c * t + d;
    if !x.is_null() {
        *x = pos
    }
    if !v.is_null() {
        *v = 3. * a * (t * t) + 2. * b * t + c
    }
    if !acc.is_null() {
        *acc = 6. * a * t + 2. * b
    }
    if !j.is_null() {
        *j = 6. * a
    }
    s.time += s.step;
    let delta = s.segment - s.time;
    if delta < 0.5 * s.step && delta > -0.5 * s.step {
        s.need = 1;
    }
    pos
}

#[test]
fn constant_and_drain() {
    let mut c = Cubic::default();
    unsafe {
        cubicInit(&mut c);
        assert_eq!(cubicAddPoint(&mut c, 1.), -1);
        cubicSetInterpolationRate(&mut c, 4);
        cubicSetSegmentTime(&mut c, 0.004);
        assert_eq!(cubicAddPoint(&mut c, 2.), 0);
        assert_eq!(cubicAddPoint(&mut c, 9.), -1);
        let none = core::ptr::null_mut();
        for _ in 0..4 {
            assert_eq!(cubicInterpolate(&mut c, none, none, none, none), 2.)
        }
        assert_eq!(c.need, 1);
        cubicDrain(&mut c);
        assert_eq!(c.filled, 0);
        assert_eq!(c.step, 0.001);
    }
}
