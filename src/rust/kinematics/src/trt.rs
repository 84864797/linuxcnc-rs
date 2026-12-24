// SPDX-License-Identifier: GPL-2.0-only
//! Memory-free calculation of trtfuncs.c. Both pairs keep the table sign.
//! All angles are degrees; lengths and offsets are in the machine's units.
use crate::math::{cos_degs, sin_degs};
#[derive(Clone, Copy)]
pub struct Pins {
    pub rot: [f64; 3],
    pub offset: [f64; 3],
    pub tool: f64,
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
    let x = cc * (x - rx) + sc * ca * (y - oy - py) + sc * sa * (z - oz - pz) + sc * oy + rx;
    let y = -sc * (values[0] - rx)
        + cc * ca * (values[1] - oy - py)
        + cc * sa * (values[2] - oz - pz)
        + cc * oy
        + py;
    let z = -sa * (values[1] - oy - py) + ca * (values[2] - oz - pz) + oz + pz;
    [
        x, y, z, values[3], values[4], values[5], values[6], values[7], values[8],
    ]
}

pub fn bc_forward(values: [f64; 9], p: Pins) -> [f64; 9] {
    let (x, y, z) = (values[0], values[1], values[2]);
    let (sb, cb) = (sin_degs(values[4]), cos_degs(values[4]));
    let (sc, cc) = (sin_degs(values[5]), cos_degs(values[5]));
    let [px, py, pz] = p.rot;
    let [ox, _, oz] = p.offset;
    let oz = oz + p.tool;
    let x = cc * cb * (x - ox - px) + sc * (y - py) - cc * sb * (z - oz - pz) + cc * ox + px;
    let y =
        -sc * cb * (values[0] - ox - px) + cc * (values[1] - py) + sc * sb * (values[2] - oz - pz)
            - sc * ox
            + py;
    let z = sb * (values[0] - ox - px) + cb * (values[2] - oz - pz) + oz + pz;
    [
        x, y, z, values[3], values[4], values[5], values[6], values[7], values[8],
    ]
}

pub fn ac_inverse(values: [f64; 9], p: Pins) -> [f64; 9] {
    let (x, y, z) = (values[0], values[1], values[2]);
    let (sa, ca) = (sin_degs(values[3]), cos_degs(values[3]));
    let (sc, cc) = (sin_degs(values[5]), cos_degs(values[5]));
    let [px, py, pz] = p.rot;
    let [_, oy, oz] = p.offset;
    let oz = oz + p.tool;
    let px1 = cc * (x - px) - sc * (y - py) + px;
    let py1 = sc * ca * (x - px) + cc * ca * (y - py) - sa * (z - pz) - ca * oy + sa * oz + oy + py;
    let pz1 = sc * sa * (x - px) + cc * sa * (y - py) + ca * (z - pz) - sa * oy - ca * oz + oz + pz;
    [
        px1, py1, pz1, values[3], values[4], values[5], values[6], values[7], values[8],
    ]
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
    [
        px1, py1, pz1, values[3], values[4], values[5], values[6], values[7], values[8],
    ]
}
