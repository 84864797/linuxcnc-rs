// SPDX-License-Identifier: GPL-2.0-only
//! Motion kernels for standalone tests and the USPACE motmod build.
//! The update loop uses no heap, locks, logging or OS calls.
#![cfg_attr(not(test), no_std)]
#![allow(non_snake_case)]
mod admission;
mod axis;
mod bounds;
mod cubic;
mod dispatch;
mod command;
mod config;
mod feed;
mod jog;
mod joint;
mod joint_io;
mod mode;
mod output;
mod position;
mod probe;
mod servo;
mod setup;
mod spindle;
mod wheel;
pub use cubic::*;

extern "C" {
    fn sqrt(x: f64) -> f64;
}

// Port of emc/motion/simple_tp.c (jmkasunich, 2004).
#[repr(C)]
#[derive(Clone, Copy, Default)]
#[cfg_attr(test, derive(Debug))]
pub struct SimpleTp {
    pub pos_cmd: f64,
    pub max_vel: f64,
    pub max_acc: f64,
    pub enable: i32,
    pub curr_pos: f64,
    pub curr_vel: f64,
    pub active: i32,
}

impl SimpleTp {
    pub fn update(&mut self, period: f64) {
        let dv = self.max_acc * period;
        let tiny = dv * period * 0.001;
        self.active = 0;
        let mut v = 0.;
        if self.enable != 0 {
            let e = self.pos_cmd - self.curr_pos;
            if e > tiny {
                v = -dv + unsafe { sqrt(2. * self.max_acc * e + dv * dv) };
                self.active = 1;
            } else if e < -tiny {
                v = dv - unsafe { sqrt(-2. * self.max_acc * e + dv * dv) };
                self.active = 1;
            }
        } else {
            self.pos_cmd = self.curr_pos;
        }
        if v > self.max_vel {
            v = self.max_vel
        } else if v < -self.max_vel {
            v = -self.max_vel
        }
        if v > self.curr_vel + dv {
            self.curr_vel += dv;
        } else if v < self.curr_vel - dv {
            self.curr_vel -= dv;
        } else {
            self.curr_vel = v;
        }
        if self.curr_vel != 0. {
            self.active = 1;
        }
        self.curr_pos += self.curr_vel * period;
    }
}

/// # Safety
/// tp must reference one exclusively owned, initialized simple_tp_t.
#[no_mangle]
pub unsafe extern "C" fn simple_tp_update(tp: *mut SimpleTp, period: f64) {
    if let Some(tp) = tp.as_mut() {
        tp.update(period)
    }
}

#[test]
fn braking_and_reversal() {
    let mut p = SimpleTp {
        max_vel: 2.,
        max_acc: 10.,
        enable: 1,
        pos_cmd: 1.,
        ..SimpleTp::default()
    };
    for i in 0..2000 {
        if i == 100 {
            p.enable = 0
        }
        if i == 220 {
            assert_eq!(p.active, 0);
            p.enable = 1;
            p.pos_cmd = -1.;
        }
        let old = p.curr_vel;
        p.update(0.001);
        assert!((p.curr_vel - old).abs() <= 0.010000001);
        assert!(p.curr_vel.abs() <= 2.);
    }
    assert!((p.curr_pos + 1.).abs() <= 1.1e-8);
    assert_eq!(p.active, 0);
}
