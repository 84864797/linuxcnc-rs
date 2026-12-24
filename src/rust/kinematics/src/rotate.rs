// SPDX-License-Identifier: GPL-2.0-only
//! Memory-free calculation of rotatekins.c. C rotates the XY plane about the
//! C axis. All angles are degrees; lengths are in the machine's units.

/// The upstream forward code negates the C angle before converting to
/// radians and applies `x*cos - y*sin` / `x*sin + y*cos`. The group order
/// `angle * PI / 180` is kept so the result matches the C formula.
fn xy_rotation(angle: f64) -> (f64, f64) {
    let radians = angle * core::f64::consts::PI / 180.0;
    (
        crate::math::sin_radians(radians),
        crate::math::cos_radians(radians),
    )
}

pub fn rotate_forward(joints: [f64; 9]) -> [f64; 9] {
    let (sin, cos) = xy_rotation(-joints[5]);
    [
        joints[0] * cos - joints[1] * sin,
        joints[0] * sin + joints[1] * cos,
        joints[2],
        joints[3],
        joints[4],
        joints[5],
        joints[6],
        joints[7],
        joints[8],
    ]
}

pub fn rotate_inverse(pos: [f64; 9]) -> [f64; 9] {
    let (sin, cos) = xy_rotation(pos[5]);
    [
        pos[0] * cos - pos[1] * sin,
        pos[0] * sin + pos[1] * cos,
        pos[2],
        pos[3],
        pos[4],
        pos[5],
        pos[6],
        pos[7],
        pos[8],
    ]
}
