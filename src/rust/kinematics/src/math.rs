// SPDX-License-Identifier: GPL-2.0-only
//! Stable ordering of elementary arithmetic across compiler targets.
extern "C" {
    fn sin(x: f64) -> f64;
    fn cos(x: f64) -> f64;
}

pub fn sin_degs(degrees: f64) -> f64 {
    unsafe { sin(degrees * (core::f64::consts::PI / 180.0)) }
}

pub fn cos_degs(degrees: f64) -> f64 {
    unsafe { cos(degrees * (core::f64::consts::PI / 180.0)) }
}
