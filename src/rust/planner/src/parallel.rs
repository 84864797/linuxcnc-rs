// SPDX-License-Identifier: GPL-2.0-only
// Meson blendmath ABI. The tolerance is the squared chord length.
#![no_std]
#[no_mangle]
pub extern "C" fn pmCartCartParallel(a: &[f64; 3], b: &[f64; 3], tolerance: f64) -> i32 {
    let [x, y, z] = [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    (x * x + y * y + z * z < tolerance) as i32
}
#[no_mangle]
pub extern "C" fn pmCartCartAntiParallel(a: &[f64; 3], b: &[f64; 3], tolerance: f64) -> i32 {
    pmCartCartParallel(a, &[-b[0], -b[1], -b[2]], tolerance)
}
