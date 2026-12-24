// SPDX-License-Identifier: GPL-2.0-only
//! Memory-free calculation of 5axiskins.c, the XYZBCW bridge mill.
//! C keeps the joint mapping and HAL pin; the spherical pivot offset is
//! computed here from the current pivot length.

/// `s2r`: spherical to cartesian. `r` is the radius, `t` the azimuthal angle
/// projected on XY and `p` the polar angle from Z, both in degrees.
///
/// The upstream macro is `TO_RAD = (PM_PI/180.)`, so the conversion multiplies
/// by the pre-divided constant before scaling. Keeping that order and the
/// left-to-right `r * sin(p) * cos(t)` grouping matters for bit-exact results.
fn s2r(r: f64, t: f64, p: f64) -> [f64; 3] {
    let to_rad = core::f64::consts::PI / 180.0;
    let t = to_rad * t;
    let p = to_rad * p;
    let (sin_p, cos_p) = (crate::math::sin_radians(p), crate::math::cos_radians(p));
    let (sin_t, cos_t) = (crate::math::sin_radians(t), crate::math::cos_radians(t));
    [r * sin_p * cos_t, r * sin_p * sin_t, r * cos_p]
}

/// Forward maps joint values in XYZABCUVW order to pose values. The optional
/// A/U/V entries are already zeroed by the C caller when the axis is absent.
pub fn bridge_forward(joints: [f64; 9], pivot_length: f64) -> [f64; 9] {
    let [jx, jy, jz, a, jb, jc, u, v, jw] = joints;
    let r = s2r(pivot_length + jw, jc, 180.0 - jb);
    [
        jx + r[0],
        jy + r[1],
        jz + pivot_length + r[2],
        a,
        jb,
        jc,
        u,
        v,
        jw,
    ]
}

/// Inverse maps pose values in XYZABCUVW order to joint values. The C caller
/// still expands duplicates with position_to_mapped_joints.
pub fn bridge_inverse(pose: [f64; 9], pivot_length: f64) -> [f64; 9] {
    let [px, py, pz, a, pb, pc, u, v, pw] = pose;
    let r = s2r(pivot_length + pw, pc, 180.0 - pb);
    [
        px - r[0],
        py - r[1],
        pz - pivot_length - r[2],
        a,
        pb,
        pc,
        u,
        v,
        pw,
    ]
}
