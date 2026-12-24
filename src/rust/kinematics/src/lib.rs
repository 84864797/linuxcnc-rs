// SPDX-License-Identifier: GPL-2.0-only
#![no_std]
mod math;
pub mod trt;
use trt::*;

// C supplies disjoint stack arrays in XYZABCUVW and XYZ rotation,
// XYZ offset, tool offset order. No address survives the call.
macro_rules! transform {
    ($name:ident, $compute:ident) => {
        #[no_mangle]
        pub extern "C" fn $name(axes: &mut [f64; 9], params: &[f64; 7]) {
            let [rx, ry, rz, dx, dy, dz, tool] = *params;
            *axes = $compute(
                *axes,
                Pins {
                    rot: [rx, ry, rz],
                    offset: [dx, dy, dz],
                    tool,
                },
            );
        }
    };
}

transform!(trt_ac_forward, ac_forward);
transform!(trt_ac_inverse, ac_inverse);
transform!(trt_bc_forward, bc_forward);
transform!(trt_bc_inverse, bc_inverse);
