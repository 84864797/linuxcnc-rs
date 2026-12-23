// SPDX-License-Identifier: GPL-2.0-only
//! Cartesian feedback and generation of joint commands in each motion mode.
use crate::cubicNeedNextPoint;
use crate::joint::{
    motion_joint_free, motion_joint_hold_feedback, motion_joint_interpolate,
    motion_joint_queue_point, motion_joint_soft_limit, JointFields,
};
use core::ffi::c_long;

const JOINTS: usize = 16;
const IN_POSITION: u16 = 2;
const ERROR: u16 = 8;
const TELEOP: u16 = 16;

type Pose = [f64; 9];
type Forward = unsafe extern "C" fn(*const f64, *mut Pose) -> i32;

#[repr(C)]
pub struct CartesianState {
    command: *mut Pose,
    feedback: *mut Pose,
    home: *const Pose,
    command_ok: *mut i32,
    feedback_ok: *mut i32,
    kinematics: i32,
    all_homed: i32,
}

unsafe fn forward_pose(
    kin: &CartesianState, positions: *const f64, pose: *mut Pose, valid: *mut i32, forward: Forward,
) {
    match kin.kinematics {
        1 => {
            forward(positions, pose);
            *valid = kin.all_homed;
        }
        4 if kin.all_homed != 0 => {
            if *valid == 0 {
                *pose = *kin.home;
            }
            *valid = (forward(positions, pose) >= 0) as i32;
        }
        _ => *valid = 0,
    }
}

/// # Safety
/// The pose and joint pointers must be valid for the specified joint layout and count.
#[no_mangle]
pub unsafe extern "C" fn motion_cartesian_feedback(
    kin: &CartesianState, joints: *const u8, count: usize, flags: u16,
    fields: &JointFields, forward: Forward,
) {
    if kin.kinematics == 3 {
        let valid = flags & (4 | TELEOP) != 0;
        if valid {
            *kin.feedback = *kin.command;
        }
        *kin.feedback_ok = valid as i32;
        return;
    }
    let mut positions = [0.; JOINTS];
    let points = positions.as_mut_ptr();
    for index in 0..count.min(JOINTS) {
        points.add(index).write(joints.add(index * fields.width).add(fields.feedback).cast::<f64>().read());
    }
    forward_pose(kin, points, kin.feedback, kin.feedback_ok, forward);
}

#[repr(C)]
pub struct PositionState {
    cartesian: CartesianState,
    joints: *mut u8,
    count: usize,
    kinematics_count: usize,
    flags: *mut u16,
    enabling: *mut i32,
    teleoperating: i32,
    state: i32,
    on_soft_limit: *mut i32,
    overriding: *mut i32,
    override_mask: *mut i32,
    coord_cubic_active: *mut bool,
    coord_offset_limit: *mut i32,
    teleop_offset_limit: *mut i32,
    offset_limited: *mut bool,
    acceleration: f64,
    servo_period: f64,
}

#[repr(C)]
pub struct PositionOps {
    forward: Forward,
    inverse: unsafe extern "C" fn(*const Pose, *mut f64) -> i32,
    homed: unsafe extern "C" fn(i32) -> i32,
    wheel_fraction: unsafe extern "C" fn(i32) -> f64,
    abort_axis_jog: unsafe extern "C" fn(),
    axis_jog_active: unsafe extern "C" fn() -> i32,
    run_coord: unsafe extern "C" fn(c_long) -> i32,
    coord_done: unsafe extern "C" fn() -> i32,
    run_teleop: unsafe extern "C" fn() -> i32,
    report_kinematics: unsafe extern "C" fn(i32),
    report_limit: unsafe extern "C" fn(i32, i32),
}

unsafe fn jog_override(state: &PositionState, moving: bool) {
    if moving {
        if *state.override_mask != 0 {
            *state.overriding = 1;
        }
    } else if *state.overriding != 0 {
        *state.override_mask = 0;
        *state.overriding = 0;
    }
}

unsafe fn queue_point(
    state: &PositionState, ops: &PositionOps, fields: &JointFields, positions: *mut f64,
    interpolate: bool,
) -> bool {
    let error = if (ops.inverse)(state.cartesian.command, positions) != 0 {
        -2
    } else {
        motion_joint_queue_point(
            state.joints, positions, state.kinematics_count, interpolate as i32, fields,
        )
    };
    if error == -1 {
        return true;
    }
    (ops.report_kinematics)(error);
    *state.flags |= ERROR;
    *state.enabling = 0;
    false
}

unsafe fn check_limits(state: &PositionState, ops: &PositionOps, fields: &JointFields) {
    let mut on_limit = false;
    for index in 0..state.count {
        let joint = state.joints.add(index * fields.width);
        if joint.add(fields.flags).cast::<u16>().read() & 2 == 0 || (ops.homed)(index as i32) == 0 {
            continue;
        }
        let direction = motion_joint_soft_limit(joint, fields);
        if direction != 0 {
            on_limit = true;
            if *state.on_soft_limit == 0 {
                (ops.report_limit)(index as i32, direction);
            }
        }
    }
    if on_limit && *state.on_soft_limit == 0 {
        *state.flags |= ERROR;
    }
    *state.on_soft_limit = on_limit as i32;
    if on_limit && state.teleoperating != 0 && *state.flags & TELEOP != 0 {
        *state.flags |= ERROR;
        (ops.abort_axis_jog)();
    }
}

/// # Safety
/// The joint array, pose, and status fields must stay writable during the servo cycle.
#[no_mangle]
pub unsafe extern "C" fn motion_position_cycle(
    state: &PositionState, ops: &PositionOps, fields: &JointFields, period: c_long,
) {
    let mut positions = [0.; JOINTS];
    let points = positions.as_mut_ptr();
    for index in 0..state.count.min(JOINTS) {
        points.add(index).write(
            state.joints.add(index * fields.width).add(fields.coarse_position).cast::<f64>().read(),
        );
    }
    match state.state {
        0 => {
            *state.cartesian.command = *state.cartesian.feedback;
            motion_joint_hold_feedback(state.joints, state.count, fields);
        }
        1 => {
            let mut moving = false;
            for index in 0..state.count {
                let joint = state.joints.add(index * fields.width);
                if joint.add(fields.flags).cast::<u16>().read() & 2 == 0
                    || (index >= state.kinematics_count && (ops.homed)(index as i32) != 0)
                {
                    continue;
                }
                let fraction = if joint.add(fields.wheel_jog).cast::<i32>().read() != 0 {
                    (ops.wheel_fraction)(index as i32)
                } else {
                    1.
                };
                moving |= motion_joint_free(joint, state.acceleration, fraction, state.servo_period, fields) != 0;
            }
            *state.flags = (*state.flags & !IN_POSITION) | if moving { 0 } else { IN_POSITION };
            jog_override(state, moving);
            forward_pose(&state.cartesian, points, state.cartesian.command, state.cartesian.command_ok, ops.forward);
        }
        2 => {
            *state.teleop_offset_limit = (ops.run_teleop)();
            if *state.teleop_offset_limit == 0 {
                *state.coord_offset_limit = 0;
            }
            if (ops.axis_jog_active)() != 0 {
                jog_override(state, true);
            }
            if queue_point(state, ops, fields, points, true) && (ops.axis_jog_active)() == 0 {
                jog_override(state, false);
            }
        }
        3 => {
            (ops.abort_axis_jog)();
            *state.coord_cubic_active = true;
            let mut ready = true;
            while cubicNeedNextPoint(state.joints.add(fields.cubic).cast()) != 0 {
                *state.coord_offset_limit = (ops.run_coord)(period);
                if !queue_point(state, ops, fields, points, false) {
                    ready = false;
                    break;
                }
            }
            if ready {
                motion_joint_interpolate(state.joints, state.kinematics_count, fields);
            }
            let in_position = if (ops.coord_done)() != 0 { IN_POSITION } else { 0 };
            *state.flags = (*state.flags & !IN_POSITION) | in_position;
        }
        _ => {}
    }
    check_limits(state, ops, fields);
    state.offset_limited.write_volatile(*state.teleop_offset_limit != 0 || *state.coord_offset_limit != 0);
}
