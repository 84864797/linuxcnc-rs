// SPDX-License-Identifier: GPL-2.0-only
//! Coordinate-letter to joint-number mapping shared by identity kinematics and
//! the plugins that reuse `kins_util.c`.
//!
//! The map is fixed capacity and lives in C (`struct kins_map` in
//! `src/emc/kinematics/kins_util.c`, allocated once per plugin). Rust only
//! fills or reads it through the `AxisMap` view; no Rust global state is
//! involved and the realtime path does not parse strings or allocate.

/// Axis letter indices: X=0, Y=1, Z=2, A=3, B=4, C=5, U=6, V=7, W=8.
pub const AXES: usize = 9;
/// `EMCMOT_MAX_JOINTS` used for every fixed-size joint array.
pub const MAX_JOINTS: usize = 16;
/// `MAX_COORDINATES_CHARS` from the original C implementation.
pub const MAX_COORDINATES_CHARS: usize = 32;

/// Error codes shared with the C caller. `MAP_OK` is success; the others are
/// one per `rtapi_print_msg` branch in `map_coordinates_to_jnumbers()`.
pub const MAP_OK: i32 = 0;
pub const MAP_ERR_TOO_LONG: i32 = -1;
pub const MAP_ERR_ALTERED: i32 = -2;
pub const MAP_ERR_BAD_MAX_JOINTS: i32 = -3;
pub const MAP_ERR_BAD_CHAR: i32 = -4;
pub const MAP_ERR_TOO_MANY: i32 = -5;
pub const MAP_ERR_MISSING: i32 = -6;
pub const MAP_ERR_DUPLICATES: i32 = -7;
pub const MAP_ERR_INVALID_ARGUMENT: i32 = -8;

/// Fixed-capacity mapping state. Layout must match `struct kins_map` in
/// `src/emc/kinematics/kins_util.c`; both sides are checked at build time.
#[repr(C)]
pub struct AxisMap {
    /// First joint listed for each axis letter, or -1 when not configured.
    pub principal: [i32; AXES],
    /// Axis letter for every joint, or -1 when the joint is unmapped.
    pub joint_axis: [i32; MAX_JOINTS],
    /// Bit per axis letter that has at least one joint.
    pub configured: u32,
    /// Number of joints parsed from the coordinates string.
    pub njoints: i32,
    /// 1 after a successful `map_coordinates`.
    pub initialized: i32,
    /// Length of `used`, 0 while no coordinates have been recorded.
    pub used_len: i32,
    /// Canonical coordinates string, NUL-terminated.
    pub used: [u8; MAX_COORDINATES_CHARS + 1],
}

/// Why `map_coordinates` failed. `BadChar` carries the offending byte and
/// `Duplicates` the axis letter index.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum MapError {
    TooLong,
    Altered,
    BadMaxJoints,
    BadChar(u8),
    TooMany,
    Missing,
    Duplicates(usize),
}

impl MapError {
    /// Error code used across the C boundary.
    pub fn code(self) -> i32 {
        match self {
            MapError::TooLong => MAP_ERR_TOO_LONG,
            MapError::Altered => MAP_ERR_ALTERED,
            MapError::BadMaxJoints => MAP_ERR_BAD_MAX_JOINTS,
            MapError::BadChar(_) => MAP_ERR_BAD_CHAR,
            MapError::TooMany => MAP_ERR_TOO_MANY,
            MapError::Missing => MAP_ERR_MISSING,
            MapError::Duplicates(_) => MAP_ERR_DUPLICATES,
        }
    }
}

/// Axis letter index for an ASCII bytes: X Y Z A B C U V W in either case.
/// Whitespace (space and tab) is recognized separately by the parser.
fn axis_index(byte: u8) -> Option<usize> {
    let letter = match byte {
        b'x' | b'X' => 0,
        b'y' | b'Y' => 1,
        b'z' | b'Z' => 2,
        b'a' | b'A' => 3,
        b'b' | b'B' => 4,
        b'c' | b'C' => 5,
        b'u' | b'U' => 6,
        b'v' | b'V' => 7,
        b'w' | b'W' => 8,
        _ => return None,
    };
    Some(letter)
}

impl AxisMap {
    /// Empty mapping: no axis configured, nothing initialized.
    pub const fn new() -> AxisMap {
        AxisMap {
            principal: [-1; AXES],
            joint_axis: [-1; MAX_JOINTS],
            configured: 0,
            njoints: 0,
            initialized: 0,
            used_len: 0,
            used: [0; MAX_COORDINATES_CHARS + 1],
        }
    }

    /// Parse a coordinates string and build the mapping, writing the joint to
    /// axis table into `axis_for_joint`.
    ///
    /// Mirrors `map_coordinates_to_jnumbers()`: the first call records the
    /// coordinates, later calls must match case-insensitively. Only a
    /// successful parse sets `initialized`; on failure the previous mapping and
    /// `used` stay as they were, exactly like the C version. The shift of joint
    /// indices is bounded, so an over-long string is rejected before any
    /// out-of-range write (the C version wrote one entry past the array first).
    pub fn map_coordinates(
        &mut self,
        coordinates: &[u8],
        max_joints: i32,
        allow_duplicates: bool,
        axis_for_joint: &mut [i32; MAX_JOINTS],
    ) -> Result<(), MapError> {
        if coordinates.len() > MAX_COORDINATES_CHARS {
            return Err(MapError::TooLong);
        }
        if self.used_len == 0 {
            let len = coordinates.len();
            match self.used.get_mut(..len) {
                Some(slot) => slot.copy_from_slice(coordinates),
                None => return Err(MapError::TooLong),
            }
            match self.used.get_mut(len) {
                Some(slot) => *slot = 0,
                None => return Err(MapError::TooLong),
            }
            self.used_len = len as i32;
        } else if self.used_len as usize != coordinates.len()
            || !self
                .used
                .get(..coordinates.len())
                .is_some_and(|stored| stored.eq_ignore_ascii_case(coordinates))
        {
            return Err(MapError::Altered);
        }
        if max_joints <= 0 || max_joints > MAX_JOINTS as i32 {
            return Err(MapError::BadMaxJoints);
        }

        *axis_for_joint = [-1; MAX_JOINTS];
        let mut dups = [0u8; AXES];
        let mut jno = 0usize;
        let mut found = false;
        for &byte in coordinates {
            found = false;
            let axis = match byte {
                b' ' | b'\t' => continue,
                _ => match axis_index(byte) {
                    Some(axis) => axis,
                    None => return Err(MapError::BadChar(byte)),
                },
            };
            // The C loop wrote axis_for_joint[jno] before checking the limit,
            // which overflows the 16-entry array for a 17th joint. Refuse the
            // same input without writing past the array.
            if jno >= MAX_JOINTS {
                return Err(MapError::TooMany);
            }
            match axis_for_joint.get_mut(jno) {
                Some(slot) => *slot = axis as i32,
                None => return Err(MapError::TooMany),
            }
            match dups.get_mut(axis) {
                Some(count) => *count = count.wrapping_add(1),
                None => return Err(MapError::TooMany),
            }
            jno += 1;
            if jno > max_joints as usize {
                return Err(MapError::TooMany);
            }
            found = true;
        }
        if !found {
            return Err(MapError::Missing);
        }
        if !allow_duplicates {
            for (axis, &count) in dups.iter().enumerate() {
                if count > 1 {
                    return Err(MapError::Duplicates(axis));
                }
            }
        }

        // First joint listed for a letter becomes the principal joint; every
        // joint for the letter is recorded in joint_axis.
        let assigned = jno;
        let limit = core::cmp::min(max_joints as usize, MAX_JOINTS);
        for (joint, &axis) in axis_for_joint.iter().enumerate().take(limit) {
            if axis < 0 {
                continue;
            }
            let axis = axis as usize;
            let Some(principal) = self.principal.get_mut(axis) else {
                continue;
            };
            if *principal == -1 {
                *principal = joint as i32;
            }
            if let Some(slot) = self.joint_axis.get_mut(joint) {
                *slot = axis as i32;
            }
            self.configured |= 1u32 << axis;
        }
        self.njoints = assigned as i32;
        self.initialized = 1;
        Ok(())
    }

    /// Effective joint limit for a call: `max_joints` clamped to the fixed
    /// capacity. Negative values behave like zero, as in the C loops.
    fn limit(max_joints: i32) -> usize {
        if max_joints <= 0 {
            0
        } else if max_joints as usize > MAX_JOINTS {
            MAX_JOINTS
        } else {
            max_joints as usize
        }
    }

    /// Axes with at least one joint below `max_joints`; these are the only
    /// pose fields the baseline reads or writes for that call.
    pub fn axis_mask(&self, max_joints: i32) -> u32 {
        if self.initialized == 0 {
            return 0;
        }
        if max_joints >= self.njoints {
            return self.configured;
        }
        self.for_principals(Self::limit(max_joints), |_, _| {})
    }

    // The first joint has the smallest index, so it alone decides whether
    // an axis falls inside a caller's prefix. No duplicate slots are read.
    fn for_principals(&self, limit: usize, mut visit: impl FnMut(usize, usize)) -> u32 {
        let mut mask = 0;
        for (axis, &joint) in self.principal.iter().enumerate() {
            if (joint as usize) < limit {
                visit(axis, joint as usize);
                mask |= 1 << axis;
            }
        }
        mask
    }

    fn for_joints(&self, limit: usize, mut visit: impl FnMut(usize, usize)) {
        for (joint, &axis) in self.joint_axis.iter().take(limit).enumerate() {
            if (axis as usize) < AXES {
                visit(joint, axis as usize);
            }
        }
    }

    pub fn joints_to_pose(
        &self,
        max_joints: i32,
        joints: &[f64],
        pose: &mut [f64; AXES],
    ) -> Option<u32> {
        if self.initialized == 0 {
            return None;
        }
        let limit = Self::limit(max_joints).min(joints.len());
        Some(self.for_principals(limit, |axis, joint| {
            if let (Some(dst), Some(src)) = (pose.get_mut(axis), joints.get(joint)) {
                *dst = *src;
            }
        }))
    }

    pub fn pose_to_joints(&self, max_joints: i32, pose: &[f64; AXES], joints: &mut [f64]) -> bool {
        if self.initialized == 0 {
            return false;
        }
        let limit = Self::limit(max_joints).min(joints.len());
        self.for_joints(limit, |joint, axis| {
            if let (Some(dst), Some(src)) = (joints.get_mut(joint), pose.get(axis)) {
                *dst = *src;
            }
        });
        true
    }
}

impl Default for AxisMap {
    fn default() -> Self {
        AxisMap::new()
    }
}

/// C entry point for `map_coordinates_to_jnumbers()`. `detail` receives the
/// offending byte for `MAP_ERR_BAD_CHAR` and the axis index for
/// `MAP_ERR_DUPLICATES`.
#[no_mangle]
pub unsafe extern "C" fn rust_kins_map_parse(
    coordinates: *const u8,
    coordinates_len: i32,
    max_joints: i32,
    allow_duplicates: i32,
    axis_for_joint: *mut i32,
    map: *mut AxisMap,
    detail: *mut i32,
) -> i32 {
    if map.is_null() || coordinates_len < 0 {
        return MAP_ERR_INVALID_ARGUMENT;
    }
    if coordinates.is_null() || axis_for_joint.is_null() {
        return MAP_ERR_INVALID_ARGUMENT;
    }
    if coordinates_len as usize > MAX_COORDINATES_CHARS {
        return MAP_ERR_TOO_LONG;
    }
    let coordinates = core::slice::from_raw_parts(coordinates, coordinates_len as usize);
    // The C caller supplies uninitialized output storage. Publish only a
    // complete mapping, without constructing a reference to that storage.
    let mut axes = [-1; MAX_JOINTS];
    match (*map).map_coordinates(coordinates, max_joints, allow_duplicates != 0, &mut axes) {
        Ok(()) => {
            axis_for_joint.cast::<[i32; MAX_JOINTS]>().write(axes);
            MAP_OK
        }
        Err(error) => {
            if !detail.is_null() {
                *detail = match error {
                    MapError::BadChar(byte) => byte as i32,
                    MapError::Duplicates(axis) => axis as i32,
                    _ => 0,
                };
            }
            error.code()
        }
    }
}

/// C entry point for `mapped_joints_to_position()`: returns the mask of pose
/// fields written to `pose`, or -1 when the map is not initialized.
#[no_mangle]
pub unsafe extern "C" fn rust_kins_joints_to_pose(
    map: *const AxisMap,
    max_joints: i32,
    joints: *const f64,
    pose: *mut f64,
) -> i32 {
    if map.is_null() || pose.is_null() {
        return -1;
    }
    let map = &*map;
    let limit = AxisMap::limit(max_joints);
    if limit == 0 {
        return if map.initialized == 0 { -1 } else { 0 };
    }
    if joints.is_null() || map.initialized == 0 {
        return -1;
    }
    // Only mapped inputs are initialized. C provides a separate nine-double
    // output buffer; never form slices spanning unused C storage.
    map.for_principals(limit, |axis, joint| {
        pose.add(axis).write(joints.add(joint).read());
    }) as i32
}

/// C entry point for `position_to_mapped_joints()`: returns 0 on success and
/// -1 when the map is not initialized. Only pose entries in the axis mask are
/// read; only mapped joints below `max_joints` are written.
#[no_mangle]
pub unsafe extern "C" fn rust_kins_pose_to_joints(
    map: *const AxisMap,
    max_joints: i32,
    pose: *const f64,
    joints: *mut f64,
) -> i32 {
    if map.is_null() {
        return -1;
    }
    let map = &*map;
    if map.initialized == 0 {
        return -1;
    }
    let limit = AxisMap::limit(max_joints);
    if limit == 0 {
        return 0;
    }
    if pose.is_null() || joints.is_null() {
        return -1;
    }
    // The C wrapper populated precisely the fields selected by axis_mask.
    map.for_joints(limit, |joint, axis| {
        joints.add(joint).write(pose.add(axis).read());
    });
    0
}

/// C entry point for the axis mask used before reading pose fields: returns
/// the mask of axes with a joint below `max_joints` (0 when not initialized).
#[no_mangle]
pub unsafe extern "C" fn rust_kins_axis_mask(map: *const AxisMap, max_joints: i32) -> u32 {
    if map.is_null() {
        return 0;
    }
    (*map).axis_mask(max_joints)
}
