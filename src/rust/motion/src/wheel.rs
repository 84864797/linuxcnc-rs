// SPDX-License-Identifier: GPL-2.0-only
//! Interpret a hardware jogwheel sample for a free joint.
use crate::{joint::JointFields, SimpleTp};

#[repr(C)]
pub struct WheelInputs {
    feed_scale: f64,
    scale: f64,
    acceleration_fraction: f64,
    joint: i32,
    count: i32,
    flags: u16,
    first_pass: i32,
    enable: i32,
    velocity_mode: i32,
}

#[repr(C)]
pub struct WheelOps {
    homing_active: unsafe extern "C" fn() -> i32,
    requires_unlock: unsafe extern "C" fn(i32) -> i32,
    synchronized_home: unsafe extern "C" fn(i32) -> i32,
    refresh_limits: unsafe extern "C" fn(*mut u8, i32),
    clear_home: unsafe extern "C" fn(i32),
}

/// Return zero to continue scanning, one to stop scanning, or two/three for
/// the locking/synchronized homing diagnostics.
///
/// # Safety
/// joint must be an initialized C joint matching the supplied offsets.
#[no_mangle]
pub unsafe extern "C" fn motion_joint_wheel(
    joint: *mut u8, inputs: &WheelInputs, f: &JointFields, ops: &WheelOps,
) -> i32 {
    let flags = joint.add(f.flags).cast::<u16>();
    if *flags & 2 == 0 {
        return 0;
    }
    let previous = &mut *joint.add(f.wheel_count).cast::<i32>();
    let delta = inputs.count.wrapping_sub(*previous);
    *previous = inputs.count;
    if inputs.first_pass != 0 || delta == 0 {
        return 0;
    }
    let free = joint.add(f.free_planner).cast::<SimpleTp>();
    if inputs.flags & 16 != 0 {
        (*free).enable = 0;
        return 1;
    }
    if inputs.flags & 4 != 0 || inputs.flags & 1 == 0 || inputs.enable == 0
        || (ops.homing_active)() != 0 || joint.add(f.keyboard_jog).cast::<i32>().read() != 0
    {
        return 0;
    }
    if inputs.feed_scale < 0.0001 {
        return 1;
    }
    if (ops.requires_unlock)(inputs.joint) != 0 {
        return 2;
    }
    if (ops.synchronized_home)(inputs.joint) != 0 {
        return 3;
    }
    let distance = f64::from(delta) * inputs.scale;
    if (distance > 0. && *flags & 16 != 0) || (distance < 0. && *flags & 32 != 0) {
        return 0;
    }
    let mut position = (*free).pos_cmd + distance;
    (ops.refresh_limits)(joint, inputs.joint);
    if position > joint.add(f.maximum_jog).cast::<f64>().read()
        || position < joint.add(f.minimum_jog).cast::<f64>().read()
    {
        return 0;
    }
    let max_velocity = joint.add(f.velocity_limit).cast::<f64>().read();
    let mut acceleration = joint.add(f.acceleration_limit).cast::<f64>().read();
    let fraction = inputs.acceleration_fraction;
    if !(fraction > 1. || fraction < 0.) {
        acceleration = fraction * acceleration;
    }
    if inputs.velocity_mode != 0 {
        let velocity = max_velocity * inputs.feed_scale;
        let stop_distance = velocity * velocity / (2. * acceleration);
        let command = joint.add(f.position).cast::<f64>().read();
        // Preserve the original ordering for a zero or unordered stopping distance.
        if position > command + stop_distance {
            position = command + stop_distance;
        } else if position < command - stop_distance {
            position = command - stop_distance;
        }
    }
    (*free).pos_cmd = position;
    (*free).max_vel = max_velocity;
    (*free).max_acc = acceleration;
    (*free).enable = 1;
    joint.add(f.wheel_jog).cast::<i32>().write(1);
    *flags &= !8;
    (ops.clear_home)(inputs.joint);
    0
}
