// SPDX-License-Identifier: GPL-2.0-only
//! Memory-free calculation of corexykins.c. Joints 0 and 1 move the two
//! belt-driven axes. The remaining joints pass through in XYZABCUVW order.

/// Forward keeps the upstream `0.5 * (a + b)` and `0.5 * (a - b)` grouping so
/// the result matches the C formula under the same floating point order.
pub fn corexy_forward(joints: [f64; 9]) -> [f64; 9] {
    [
        0.5 * (joints[0] + joints[1]),
        0.5 * (joints[0] - joints[1]),
        joints[2],
        joints[3],
        joints[4],
        joints[5],
        joints[6],
        joints[7],
        joints[8],
    ]
}

pub fn corexy_inverse(pos: [f64; 9]) -> [f64; 9] {
    [
        pos[0] + pos[1],
        pos[0] - pos[1],
        pos[2],
        pos[3],
        pos[4],
        pos[5],
        pos[6],
        pos[7],
        pos[8],
    ]
}
