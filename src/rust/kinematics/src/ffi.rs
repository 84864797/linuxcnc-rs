// SPDX-License-Identifier: GPL-2.0-only
//! LinuxCNC's exported kinematics functions. No allocation or logging on this path.
use crate::trt::{ac_forward, ac_inverse, bc_forward, bc_inverse, map_optional_inverse, separate, JointMap, Pins};
use core::ffi::{c_char, c_int, c_ulong};
use core::mem::{offset_of, size_of};

// Preserve the original ABI width. Neither TRT model reads or changes these flags.
type ForwardFlags = c_ulong;
type InverseFlags = c_ulong;

// The C plugin non-zeroed arrays hold all sixteen slots. The mapping helper
// reads only the first `max_joints` entries.
const MAX_JOINTS: usize = 16;
const MAX_AXES: usize = 9;

/// Module-coordinate parsing shared with `kinematics.h` / `kins_util.c`.
/// `axes` is writable for at least sixteen `c_int`s. The original mapping helper
/// is still called by switchkins for the separate identity mode.
/// # Safety
/// `coordinates` must be NUL-terminated or null. No other pointer is retained.
#[no_mangle]
pub unsafe extern "C" fn linuxcnc_rs_trt_map(
    coordinates: *const c_char,
    max_joints: c_int,
    allow_duplicates: bool,
    axes: *mut i32,
) -> c_int {
    if axes.is_null() || max_joints <= 0 || max_joints as usize > MAX_JOINTS {
        return -1;
    }
    let capacity = max_joints as usize;
    let output = core::slice::from_raw_parts_mut(axes, MAX_JOINTS);
    output.fill(-1);
    if coordinates.is_null() {
        for (i, axis) in output.iter_mut().take(MAX_AXES.min(capacity)).enumerate() {
            *axis = i as i32;
        }
        return 0;
    }
    let mut count = 0;
    let mut prefix = [0_u32; MAX_AXES];
    for i in 0..=MAX_JOINTS {
        let byte = *coordinates.wrapping_add(i) as u8;
        if byte == 0 { break; }
        if i == MAX_JOINTS { return -1; }
        if matches!(byte, b' ' | b'\t') { continue; }
        let Some(letter) = (*b"XYZABCUVW").iter().position(|&c| c == byte | 0x20) else {
            return -1;
        };
        if count >= capacity || (!allow_duplicates && prefix[letter] != 0) {
            return -1;
        }
        prefix[letter] = 1;
        output[count] = letter as i32;
        count += 1;
    }
    if count == 0 { -1 } else { 0 }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct EmcPose {
    pub tran: [f64; 3],
    pub a: f64,
    pub b: f64,
    pub c: f64,
    pub u: f64,
    pub v: f64,
    pub w: f64,
}

/// Per-instance data stored in the C plugin, not another global table.
/// `mapping` has the mapping for the first `max_joints` entries and is filled
/// in place by `linuxcnc_rs_trt_map`. Pin pointers refer to the corresponding
/// three-element rotation vector, three-element offset vector and tool offset.
/// `initialized` is set nonzero only after the pins and mapping are complete.
#[repr(C)]
pub struct Module {
    pub mapping: [c_int; MAX_JOINTS],
    pub max_joints: c_int,
    pub initialized: c_int,
    pub rot: *const f64,
    pub offset: *const f64,
    pub tool: *const f64,
}

impl Module {
    /// # Safety
    /// Called by one owner, with established pins and a complete mapping table.
    unsafe fn inputs(&self) -> Option<(JointMap, Pins)> {
        if self.initialized != 1
            || !(1..=16_i32).contains(&self.max_joints)
            || self.rot.is_null() || self.offset.is_null() || self.tool.is_null() {
            return None;
        }
        let rot = self.rot;
        let off = self.offset;
        let tool = self.tool;
        let (rx, ry, rz) = (rot.read(), rot.add(1).read(), rot.add(2).read());
        let (ox, oy, oz) = (off.read(), off.add(1).read(), off.add(2).read());
        let map = JointMap::from_axes(&self.mapping, self.max_joints)?;
        let pins = Pins { rot: [rx, ry, rz], offset: [ox, oy, oz], tool: tool.read() };
        Some((map, pins))
    }
}

/// Forward: `joints` and `pos` are disjoint, even for partially overlapping
/// arrays. No scratch storage is touched.
/// # Safety
/// Both supplied arrays cover at least `max_joints` doubles. The flags pointers
/// retain the original C signatures and are not read or written by TRT.
#[no_mangle]
pub unsafe extern "C" fn xyzacKinematicsForward(
    module: *const Module, joints: *const f64, pos: *mut EmcPose,
    _fflags: *const ForwardFlags, _iflags: *mut InverseFlags,
) -> c_int {
    let Some((map, pins)) = module.as_ref().and_then(|m| m.inputs()) else { return -1; };
    let Some(target) = pos.as_mut() else { return -1; };
    // The original evaluates values[4] and values[5] before one store. Preserve
    // the addressable-pose case and reject partial overlap, which cannot be
    // handled by a harmless Rust slice during writes.
    if !separate(joints, map.count(), pos as *const _, size_of::<EmcPose>()) { return -1; }
    let input = core::slice::from_raw_parts(joints, map.count());
    let Some(read) = map.forward(input) else { return -1; };
    *target = emc_from_vector(ac_forward(read, pins));
    0
}

/// Inverse: the output array is distinct from the pose inputs. Updates include
/// every mapped slot and optional axes, including duplicate coordinate letters.
/// # Safety
/// `pos` matches `EmcPose`; `joints` covers `max_joints` doubles and does not
/// overlap the pose. Flags require the original ABI types and are neither used
/// nor modified. Missing/null pin data or unmapped inputs return -1.
#[no_mangle]
pub unsafe extern "C" fn xyzacKinematicsInverse(
    module: *const Module, pos: *const EmcPose, joints: *mut f64,
    _iflags: *const InverseFlags, _fflags: *mut ForwardFlags,
) -> c_int {
    unsafe { inverse(module, pos, joints, true) }
}

/// See `xyzacKinematicsForward`.
/// # Safety
/// Same boundary as `xyzacKinematicsForward`, using the XYZBC geometry.
#[no_mangle]
pub unsafe extern "C" fn xyzbcKinematicsForward(
    module: *const Module, joints: *const f64, pos: *mut EmcPose,
    _fflags: *const ForwardFlags, _iflags: *mut InverseFlags,
) -> c_int {
    let Some((map, pins)) = module.as_ref().and_then(|m| m.inputs()) else { return -1; };
    let Some(target) = pos.as_mut() else { return -1; };
    let input = core::slice::from_raw_parts(joints, map.count());
    let Some(read) = map.forward(input) else { return -1; };
    *target = emc_from_vector(bc_forward(read, pins));
    0
}

/// See `xyzacKinematicsInverse`.
/// # Safety
/// The same boundary applies, without a hard-coded AC axis remapping.
#[no_mangle]
pub unsafe extern "C" fn xyzbcKinematicsInverse(
    module: *const Module, pos: *const EmcPose, joints: *mut f64,
    _iflags: *const InverseFlags, _fflags: *mut ForwardFlags,
) -> c_int {
    unsafe { inverse(module, pos, joints, false) }
}

unsafe fn inverse(
module: *const Module, pos: *const EmcPose, joints: *mut f64, ac: bool) -> c_int {
    let Some((map, pins)) = module.as_ref().and_then(|m| m.inputs()) else { return -1; };
    if pos.is_null() || joints.is_null()
        || !separate(joints, map.count(), pos as *const _, size_of::<EmcPose>()) {
        return -1;
    }
    let pose = pos.read();
    let values = if ac { ac_inverse(pose.values(), pins) }
        else { bc_inverse(pose.values(), pins) };
    let pose = map_optional_inverse(values, map, ac);
    let dest = core::slice::from_raw_parts_mut(joints, map.count());
    map.write(dest, pose);
    0
}

fn emc_from_vector(values: [f64; 9]) -> EmcPose {
    EmcPose { tran: [values[0], values[1], values[2]], a: values[3], b: values[4], c: values[5],
        u: values[6], v: values[7], w: values[8] }
}

/// Compare the Rust wrapper with offsets reported by the current C headers.
/// # Safety
/// These are integer values only; no memory is read or retained.
#[no_mangle]
pub extern "C" fn linuxcnc_rs_trt_layout(
    module: usize, mapping: usize, joints: usize, pins: usize, pose: usize,
    length: usize, pose_length: usize, flags_length: usize,
) -> c_int {
    let is_layout = module == size_of::<Module>() && mapping == offset_of!(Module, mapping)
        && joints == offset_of!(Module, max_joints) && pins == offset_of!(Module, rot)
        && pose == size_of::<EmcPose>() && length == size_of::<f64>()
        && pose_length == offset_of!(EmcPose, w) + length
        && flags_length == size_of::<c_ulong>();
    if is_layout { 0 } else { -1 }
}
