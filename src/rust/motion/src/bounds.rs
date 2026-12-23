// SPDX-License-Identifier: GPL-2.0-only
//! Motion endpoint validation. The C side supplies the configured kinematics
//! and emits localized diagnostics for every violation.
use crate::{
    admission::{motion_joint_endpoint, motion_joint_hard_limit},
    joint::JointFields,
};

#[no_mangle]
pub extern "C" fn motion_input_flags(flags: &mut u16, positive: bool, negative: bool, fault: bool) {
    *flags = (*flags & !(0x10 | 0x20 | 0x80))
        | ((positive as u16) << 4)
        | ((negative as u16) << 5)
        | ((fault as u16) << 7);
}

#[no_mangle]
pub unsafe extern "C" fn motion_limits_ok(joints: *const u8, count: usize, f: &JointFields) -> i32 {
    (count <= 16
        && (0..count).all(|i| {
            let flags = joints.add(i * f.width + f.flags).cast::<u16>().read();
            motion_joint_hard_limit(flags) == 0
        })) as i32
}

#[repr(C)]
pub struct Endpoint {
    targets: [f64; 9],
    inverse: unsafe extern "C" fn(*const f64, *mut f64) -> i32,
    constraints: unsafe extern "C" fn(*mut f64, *mut i32),
    report: unsafe extern "C" fn(i32, i32, i32, i32),
    line: i32,
    kind: i32,
}

#[no_mangle]
pub unsafe extern "C" fn motion_endpoint(
    joints: *const u8,
    count: usize,
    f: &JointFields,
    request: &Endpoint,
) -> i32 {
    if count > 16 {
        return 0;
    }
    let mut valid = true;
    let mut targets = request.targets;
    let mut failures = [0i32; 9];
    (request.constraints)(targets.as_mut_ptr(), failures.as_mut_ptr());
    for (i, direction) in failures.into_iter().enumerate() {
        if direction != 0 {
            valid = false;
            (request.report)(request.kind, request.line, i as i32, direction);
        }
    }
    let mut positions = [0.; 16];
    for (i, v) in positions.iter_mut().take(count).enumerate() {
        *v = joints.add(i * f.width + f.position).cast::<f64>().read();
    }
    if (request.inverse)(request.targets.as_ptr(), positions.as_mut_ptr()) != 0 {
        (request.report)(request.kind, request.line, 0, 2);
        return 0;
    }
    for (i, v) in positions.into_iter().take(count).enumerate() {
        let j = joints.add(i * f.width);
        let mask = motion_joint_endpoint(
            j.add(f.flags).cast::<u16>().read(),
            v,
            j.add(f.minimum).cast::<f64>().read(),
            j.add(f.maximum).cast::<f64>().read(),
        );
        if mask != 0 {
            valid = false;
            (request.report)(request.kind, request.line, i as i32, mask << 2);
        }
    }
    valid as i32
}

#[test]
fn input_refresh_clears_only_the_sampled_flags() {
    let mut flags = 0xffff;
    motion_input_flags(&mut flags, false, true, false);
    assert_eq!(flags, 0xff6f);
    motion_input_flags(&mut flags, true, false, true);
    assert_eq!(flags, 0xffdf);
}
