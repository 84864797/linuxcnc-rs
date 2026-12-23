// SPDX-License-Identifier: GPL-2.0-only
//! Keyboard jog admission and targets for free joints.
use crate::SimpleTp;

#[repr(C)]
pub struct JogLimits {
    min: f64,
    max: f64,
}

#[no_mangle]
pub extern "C" fn motion_jog_limits(
    minimum: f64, maximum: f64, feedback: f64, homed: i32,
) -> JogLimits {
    if homed != 0 {
        JogLimits { min: minimum, max: maximum }
    } else {
        let travel = maximum - minimum;
        JogLimits { min: feedback - travel, max: feedback + travel }
    }
}

#[repr(C)]
pub struct JogRequest {
    velocity: f64,
    offset: f64,
    acceleration: f64,
    position: f64,
    limits: JogLimits,
    kind: i32,
    wheel_active: i32,
    requires_unlock: i32,
    both_limits_overridden: i32,
}

/// Return a diagnostic code, zero if ignored, or one if started.
///
/// # Safety
/// The planner, flag and keyboard state must refer to the selected joint.
#[no_mangle]
pub unsafe extern "C" fn motion_joint_jog(
    free: &mut SimpleTp, flags: &mut u16, keyboard: &mut i32, request: &JogRequest,
) -> i32 {
    if request.wheel_active != 0 {
        return 0;
    }
    let velocity = request.velocity;
    let limits = &request.limits;
    let reason = if request.requires_unlock != 0 {
        2
    } else if !velocity.is_finite() || (request.kind != 0 && !request.offset.is_finite()) {
        3
    } else if request.both_limits_overridden != 0 {
        0
    } else if velocity > 0. && *flags & 0x10 != 0 {
        4
    } else if velocity < 0. && *flags & 0x20 != 0 {
        5
    } else if velocity > 0. && request.position > limits.max {
        6
    } else if velocity < 0. && request.position < limits.min {
        7
    } else {
        0
    };
    if reason != 0 {
        *flags |= 8;
        return reason;
    }

    let positive = velocity > 0.;
    let mut target = match request.kind {
        0 => if positive { limits.max } else { limits.min },
        1 => {
            let target = free.pos_cmd + if positive { request.offset } else { -request.offset };
            if target > limits.max || target < limits.min {
                return 0;
            }
            target
        }
        _ => request.offset,
    };
    if request.kind == 2 {
        if target > limits.max {
            target = limits.max;
        }
        if target < limits.min {
            target = limits.min;
        }
    }
    free.pos_cmd = target;
    free.max_vel = velocity.abs();
    free.max_acc = request.acceleration;
    free.enable = 1;
    *keyboard = 1;
    *flags &= !8;
    1
}

#[no_mangle]
pub extern "C" fn motion_joint_jog_abort(
    free: &mut SimpleTp, flags: &mut u16, keyboard: &mut i32, wheel: &mut i32,
) {
    free.enable = 0;
    *keyboard = 0;
    *wheel = 0;
    *flags &= !8;
}

#[test]
fn absolute_jog_cannot_bypass_the_joint_unlock_requirement() {
    let mut planner = SimpleTp::default();
    let mut flags = 0;
    let mut keyboard = 0;
    let mut request = JogRequest {
        velocity: 0.5,
        offset: 2.,
        acceleration: 10.,
        position: 0.,
        limits: JogLimits { min: -1., max: 1. },
        kind: 2,
        wheel_active: 0,
        requires_unlock: 1,
        both_limits_overridden: 0,
    };
    let result = unsafe { motion_joint_jog(&mut planner, &mut flags, &mut keyboard, &request) };
    assert_eq!((result, planner.enable, keyboard, flags), (2, 0, 0, 8));

    request.requires_unlock = 0;
    let result = unsafe { motion_joint_jog(&mut planner, &mut flags, &mut keyboard, &request) };
    assert_eq!((result, planner.pos_cmd, planner.enable, keyboard, flags), (1, 1., 1, 1, 0));
}
