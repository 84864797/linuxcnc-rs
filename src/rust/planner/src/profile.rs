// SPDX-License-Identifier: GPL-2.0-only
//! Scalar cycle math from emc/tp/tp.c, tc.c and blendmath.c.
//! The caller snapshots feed-scaled target velocities. The planner does
//! not read a spindle, write IO, switch segments or command an axis.
extern "C" {
    fn sqrt(v: f64) -> f64;
}
const VEL_EPS: f64 = 1e-8;
const TIME_EPS: f64 = 1e-12;
const TANGENT: i32 = 3;
const PARABOLIC: i32 = 2;

fn bounded(v: f64, lo: f64, hi: f64) -> f64 {
    if v > hi {
        hi
    } else if v < lo {
        lo
    } else {
        v
    }
}

#[derive(Clone, Copy, Default)]
#[cfg_attr(test, derive(Debug))]
#[repr(C)]
pub struct Cycle {
    pub period: f64,
    pub length: f64,
    pub progress: f64,
    pub velocity: f64,
    pub target: f64,
    pub next_target: f64,
    pub final_velocity: f64,
    pub max_accel: f64,
    pub ratio: f64,
    pub kink: f64,
    pub previous_kink: f64,
    pub blend_start: f64,
    pub motion: i32,
    pub termination: i32,
    pub blend_prev: i32,
    pub blending: i32,
    pub ramp: i32,
    pub reverse: i32,
    pub stepping: i32,
    pub final_decel: i32,
    pub accel: f64,
    pub desired: f64,
}

impl Cycle {
    pub(crate) fn remaining(&self) -> f64 {
        if self.reverse != 0 {
            -(0. - self.progress)
        } else {
            self.length - self.progress
        }
    }
    pub(crate) fn exit_speed(&self) -> f64 {
        if self.stepping != 0 || self.reverse != 0 || self.termination != TANGENT {
            0.
        } else {
            self.final_velocity.min(self.target.min(self.next_target))
        }
    }
    pub(crate) fn overall(&self) -> f64 {
        let mut scale = 1. - self.kink.max(self.previous_kink);
        if self.blend_prev != 0 || self.termination == PARABOLIC {
            scale *= 0.5;
        }
        self.max_accel * scale
    }
    pub(crate) fn limit(&self) -> f64 {
        let mut a = self.overall();
        if matches!(self.motion, 2 | 4) {
            a *= self.ratio;
        }
        a
    }
    fn trapezoid(&self, exit: f64, a: f64) -> (f64, f64) {
        let h = a * self.period * 0.5;
        let d = exit * exit + a * (2. * self.remaining() - self.velocity * self.period) + h * h;
        let mut desired = -h;
        if d > h * h {
            desired += unsafe { sqrt(d) };
        }
        let v = bounded(desired, -self.target, self.target);
        let acceleration = (v - self.velocity) / self.period.max(TIME_EPS);
        (bounded(acceleration, -a, a), desired)
    }
    fn ramp_acceleration(&self, exit: f64, a: f64) -> (f64, f64) {
        let average = (self.velocity + exit) / 2.;
        let dt = if average > VEL_EPS {
            (self.remaining() / average).max(1e-16)
        } else {
            1e-16
        };
        (bounded((exit - self.velocity) / dt, -a, a), exit)
    }
    pub fn step(&mut self) {
        if self.blending == 0 {
            self.blend_start = self.velocity;
        }
        let exit = self.exit_speed();
        let a = self.limit();
        self.step_resolved(exit, a, self.ramp != 0 && self.termination == TANGENT);
    }

    fn step_resolved(&mut self, exit: f64, a: f64, tangent_ramp: bool) {
        let (acc, desired) = if tangent_ramp && exit >= VEL_EPS {
            self.ramp_acceleration(exit, a)
        } else {
            self.trapezoid(exit, a)
        };
        self.accel = acc;
        self.desired = desired;
        let v = self.velocity + acc * self.period;
        if v < 0. {
            // Only snap near the endpoint. A pause mid-segment must not jump.
            if self.remaining() < self.velocity * self.period {
                self.progress = if self.reverse != 0 { 0. } else { self.length };
            }
            self.velocity = 0.;
        } else {
            let dx = (v + self.velocity) * 0.5 * self.period;
            let signed = if self.reverse != 0 { -dx } else { dx };
            self.progress = bounded(self.progress + signed, 0., self.length);
            self.velocity = v;
        }
        let err = desired - self.velocity;
        self.final_decel = (err > -VEL_EPS && err < VEL_EPS && acc < 0.) as i32;
    }
}

/// # Safety
/// The adapter passes a single initialized, exclusively owned cycle snapshot.
#[no_mangle]
pub unsafe extern "C" fn planner_step(state: *mut Cycle) {
    if let Some(state) = state.as_mut() {
        state.step();
    }
}

/// Advance one segment using the resolved C planner limits.
pub(crate) fn step_resolved(
    period: f64,
    length: f64,
    target: f64,
    exit: f64,
    accel_limit: f64,
    tangent_ramp: i32,
    reverse: i32,
    progress: &mut f64,
    velocity: &mut f64,
    final_decel: &mut i32,
) -> f64 {
    let mut cycle = Cycle {
        period,
        length,
        target,
        progress: *progress,
        velocity: *velocity,
        reverse,
        ..Cycle::default()
    };
    cycle.step_resolved(exit, accel_limit, tangent_ramp != 0);
    *progress = cycle.progress;
    *velocity = cycle.velocity;
    *final_decel = cycle.final_decel;
    cycle.accel
}

#[test]
fn stop_reverse_and_tangent() {
    let mut c = Cycle {
        period: 0.001,
        length: 1.,
        progress: 0.5,
        velocity: 1.,
        max_accel: 10.,
        target: 3.,
        next_target: 2.,
        final_velocity: 4.,
        termination: TANGENT,
        ramp: 1,
        ..Cycle::default()
    };
    assert_eq!(c.exit_speed(), 2.);
    c.step();
    assert_eq!(c.desired, 2.);
    c.reverse = 1;
    assert_eq!(c.exit_speed(), 0.);
    let old = c.progress;
    c.step();
    assert!(c.progress < old);
    c.target = 0.;
    for _ in 0..200 {
        c.step();
    }
    assert!(c.progress > 0.);
    assert_eq!(c.velocity, 0.);
}

#[test]
fn circle_and_parabolic_limits() {
    let c = Cycle {
        motion: 2,
        termination: PARABOLIC,
        max_accel: 100.,
        ratio: 0.5,
        previous_kink: 0.25,
        kink: 0.5,
        ..Cycle::default()
    };
    assert_eq!(c.limit(), 12.5);
}
