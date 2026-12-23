// SPDX-License-Identifier: GPL-2.0-only
//! Memory-free calculation of trtfuncs.c. Both pairs keep the table sign.
//! All angles are degrees; lengths and offsets are in the machine's units.
#![allow(non_snake_case)]
use crate::ffi::EmcPose;
use crate::math::{cos_degs, sin_degs};
use core::ffi::c_int;

#[derive(Clone, Copy)]
pub struct Pins {
    pub rot: [f64; 3],
    pub offset: [f64; 3],
    pub tool: f64,
}

/// Slot mapping uses the upstream letter order X,Y,Z,A,B,C,U,V,W.
#[derive(Clone, Copy)]
pub(crate) struct JointMap {
    slots: [u8; 16],
    len: u8,
}

impl JointMap {
    pub fn from_axes(axes: &[i32; 16], max_joints: c_int) -> Option<Self> {
        if !(1..=16).contains(&max_joints) { return None; }
        let mut slots = [0xff; 16];
        for (dst, &axis) in slots.iter_mut().zip(&axes[..max_joints as usize]) {
            if axis >= 0 {
                *dst = u8::try_from(axis).ok().filter(|&axis| axis < 9)?;
            }
        }
        Some(Self { slots, len: max_joints as u8 })
    }
    pub fn count(&self) -> usize { usize::from(self.len) }
    pub fn principal(&self, axis: usize) -> Option<usize> {
        self.slots[..self.count()].iter().position(|&slot| slot == axis as u8)
    }
    /// First value for each letter, including duplicated letters.
    pub fn forward(self, joints: &[f64]) -> Option<[f64; 9]> {
        if joints.len() != self.count() { return None; }
        let mut value = [0.; 9];
        for (joint, &letter) in joints.iter().zip(&self.slots[..self.count()]) {
            if letter < 9 { value[usize::from(letter)] = *joint; }
        }
        Some(value)
    }
    /// Assign the final computed position to each joint having a mapped letter.
    /// Other slots are intentionally left untouched, as in the original helper.
    /// Alias between the destination and pose is rejected by the ABI adapter.
    pub fn write(self, target: &mut [f64], pose: EmcPose) {
        let value = [pose.tran[0], pose.tran[1], pose.tran[2], pose.a, pose.b, pose.c, pose.u, pose.v, pose.w];
        for (joint, &letter) in target.iter_mut().zip(&self.slots[..self.count()]) {
            if letter < 9 { *joint = value[usize::from(letter)]; }
        }
    }
}

/// Forward contains a table translation. Keeping the upstream summation order
/// matters when offsets cancel large coordinates.
pub fn ac_forward(values: [f64; 9], p: Pins) -> [f64; 9] {
    let (x, y, z) = (values[0], values[1], values[2]);
    let (sa, ca) = (sin_degs(values[3]), cos_degs(values[3]));
    let (sc, cc) = (sin_degs(values[5]), cos_degs(values[5]));
    let [rx, py, pz] = p.rot;
    let [_, oy, oz] = p.offset;
    let oz = oz + p.tool;
    let x = cc * (x - rx) + sc * ca * (y - oy - py) + sc * sa * (z - oz - pz)
        + sc * oy + rx;
    let y = -sc * (values[0] - rx) + cc * ca * (values[1] - oy - py)
        + cc * sa * (values[2] - oz - pz) + cc * oy + py;
    let z = -sa * (values[1] - oy - py) + ca * (values[2] - oz - pz) + oz + pz;
    [x, y, z, values[3], values[4], values[5], values[6], values[7], values[8]]
}

pub fn bc_forward(values: [f64; 9], p: Pins) -> [f64; 9] {
    let (x, y, z) = (values[0], values[1], values[2]);
    let (sb, cb) = (sin_degs(values[4]), cos_degs(values[4]));
    let (sc, cc) = (sin_degs(values[5]), cos_degs(values[5]));
    let [px, py, pz] = p.rot;
    let [ox, _, oz] = p.offset;
    let oz = oz + p.tool;
    let x = cc * cb * (x - ox - px) + sc * (y - py) - cc * sb * (z - oz - pz)
        + cc * ox + px;
    let y = -sc * cb * (values[0] - ox - px) + cc * (values[1] - py)
        + sc * sb * (values[2] - oz - pz) - sc * ox + py;
    let z = sb * (values[0] - ox - px) + cb * (values[2] - oz - pz) + oz + pz;
    [x, y, z, values[3], values[4], values[5], values[6], values[7], values[8]]
}

pub fn ac_inverse(values: [f64; 9], p: Pins) -> [f64; 9] {
    let (x, y, z) = (values[0], values[1], values[2]);
    let (sa, ca) = (sin_degs(values[3]), cos_degs(values[3]));
    let (sc, cc) = (sin_degs(values[5]), cos_degs(values[5]));
    let [px, py, pz] = p.rot;
    let [_, oy, oz] = p.offset;
    let oz = oz + p.tool;
    let px1 = cc * (x - px) - sc * (y - py) + px;
    let py1 = sc * ca * (x - px) + cc * ca * (y - py) - sa * (z - pz)
        - ca * oy + sa * oz + oy + py;
    let pz1 = sc * sa * (x - px) + cc * sa * (y - py) + ca * (z - pz)
        - sa * oy - ca * oz + oz + pz;
    [px1, py1, pz1, values[3], values[4], values[5], values[6], values[7], values[8]]
}

pub fn bc_inverse(values: [f64; 9], p: Pins) -> [f64; 9] {
    let (x, y, z) = (values[0], values[1], values[2]);
    let (sb, cb) = (sin_degs(values[4]), cos_degs(values[4]));
    let (sc, cc) = (sin_degs(values[5]), cos_degs(values[5]));
    let [px, py, pz] = p.rot;
    let [ox, _, oz] = p.offset;
    let oz = oz + p.tool;
    let dpx = -cb * ox - sb * oz + ox;
    let dpz = sb * ox - cb * oz + oz;
    let px1 = cc * cb * (x - px) - sc * cb * (y - py) + sb * (z - pz) + dpx + px;
    let py1 = sc * (x - px) + cc * (y - py) + py;
    let pz1 = -cc * sb * (x - px) + sc * sb * (y - py) + cb * (z - pz) + dpz + pz;
    [px1, py1, pz1, values[3], values[4], values[5], values[6], values[7], values[8]]
}

pub(crate) fn separate(a: *const f64, a_count: usize, b: *const f64, b_count: usize) -> bool {
    let end = |p: *const f64, count: usize| {
        (p as usize).checked_add(count.checked_mul(core::mem::size_of::<f64>())?)
    };
    match (a as usize, b as usize) {
        (0, _) | (_, 0) => false,
        (a, b) if a == b => false,
        (a, b) => end(a as *const f64, a_count).map_or(false, |e| e <= b)
            || end(b as *const f64, b_count).map_or(false, |e| e <= a),
    }
}

impl EmcPose {
    pub fn values(&self) -> [f64; 9] {
        [self.tran[0], self.tran[1], self.tran[2], self.a, self.b, self.c, self.u, self.v, self.w]
    }
}

/// An optional A/B value is not forwarded if that axis has no joint. For AC,
/// position A is always forwarded (BC's optional A maps from pose A). The
/// opposite tilt is read only when such a joint exists.
pub(crate) fn map_optional_inverse(values: [f64; 9], map: JointMap, ac: bool) -> EmcPose {
    EmcPose {
        tran: [values[0], values[1], values[2]],
        a: if ac || map.principal(3).is_some() { values[3] } else { 0.0 },
        b: if !ac || map.principal(4).is_some() { values[4] } else { 0.0 },
        c: values[5],
        u: if map.principal(6).is_some() { values[6] } else { 0.0 },
        v: if map.principal(7).is_some() { values[7] } else { 0.0 },
        w: if map.principal(8).is_some() { values[8] } else { 0.0 },
    }
}
