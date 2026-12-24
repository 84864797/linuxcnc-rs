// SPDX-License-Identifier: GPL-2.0-only
//! Stable ordering of elementary arithmetic across compiler targets.
extern "C" {
    fn sin(x: f64) -> f64;
    fn cos(x: f64) -> f64;
}

pub fn sin_radians(radians: f64) -> f64 {
    unsafe { sin(radians) }
}

pub fn cos_radians(radians: f64) -> f64 {
    unsafe { cos(radians) }
}

pub fn sin_degs(degrees: f64) -> f64 {
    sin_radians(degrees * (core::f64::consts::PI / 180.0))
}

pub fn cos_degs(degrees: f64) -> f64 {
    cos_radians(degrees * (core::f64::consts::PI / 180.0))
}
