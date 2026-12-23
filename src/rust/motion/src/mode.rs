// SPDX-License-Identifier: GPL-2.0-only
//! Servo-cycle fault latching and motion mode transitions.
use crate::{cubicDrain, joint::JointFields, SimpleTp};

const ENABLE: u16 = 0x0001;
const IN_POSITION: u16 = 0x0002;
const COORD: u16 = 0x0004;
const ERROR: u16 = 0x0008;
const TELEOP: u16 = 0x0010;

const JOINT_ENABLE: u16 = 0x0001;
const JOINT_ACTIVE: u16 = 0x0002;
const JOINT_IN_POSITION: u16 = 0x0004;
const JOINT_ERROR: u16 = 0x0008;
const POSITIVE_LIMIT: u16 = 0x0010;
const NEGATIVE_LIMIT: u16 = 0x0020;
const FOLLOWING_ERROR: u16 = 0x0040;
const AMPLIFIER_FAULT: u16 = 0x0080;

/// Return zero for no trip, 1-3 for the first fault, or 4 for a latched trip.
///
/// # Safety
/// flags must be an initialized, exclusively writable joint status word.
#[no_mangle]
pub unsafe extern "C" fn motion_joint_fault(
    flags: &mut u16, joint: u32, overrides: u32, homing: i32,
) -> i32 {
    if *flags & (JOINT_ACTIVE | JOINT_ENABLE) != JOINT_ACTIVE | JOINT_ENABLE {
        return 0;
    }
    let mask = overrides.checked_shr(joint.saturating_mul(2)).unwrap_or(0);
    let hard_limit = (*flags & POSITIVE_LIMIT != 0 && mask & 2 == 0)
        || (*flags & NEGATIVE_LIMIT != 0 && mask & 1 == 0);
    let fault = if hard_limit && homing == 0 {
        1
    } else if *flags & AMPLIFIER_FAULT != 0 {
        2
    } else if *flags & FOLLOWING_ERROR != 0 {
        3
    } else {
        return 0;
    };
    let report = if *flags & JOINT_ERROR == 0 { fault } else { 4 };
    *flags |= JOINT_ERROR;
    report
}

#[repr(C)]
pub struct ModeState {
    flags: *mut u16,
    mode: *mut i32,
    enabling: *mut i32,
    coordinating: *mut i32,
    teleoperating: *mut i32,
    overriding: *mut i32,
    override_mask: *mut i32,
    coord_cubic_active: *mut bool,
}

#[repr(C)]
pub struct ModeOps {
    clear_trajectory: unsafe extern "C" fn(),
    abort_axis_jogs: unsafe extern "C" fn(),
    cancel_homing: unsafe extern "C" fn(i32),
    prepare_enable: unsafe extern "C" fn(),
    set_trajectory_position: unsafe extern "C" fn(),
    sync_teleop_position: unsafe extern "C" fn(i32),
    remove_external_offsets: unsafe extern "C" fn(),
    external_offsets_active: unsafe extern "C" fn() -> i32,
    finish_entering_teleop: unsafe extern "C" fn(*const f64),
}

impl JointFields {
    unsafe fn sync_free_position(&self, joint: *mut u8, disable: bool) {
        let planner = &mut *joint.add(self.free_planner).cast::<SimpleTp>();
        planner.curr_pos = joint.add(self.position).cast::<f64>().read();
        if disable {
            planner.enable = 0;
        }
    }

    unsafe fn drain(&self, joint: *mut u8) {
        cubicDrain(joint.add(self.cubic).cast());
    }
}

/// Advance enable and mode transitions. The callbacks are the existing machine
/// interfaces for kinematics, homing, external offsets and trajectory planning.
///
/// # Safety
/// The C arrays must contain the specified numbers of entries, with at least
/// kinematic_count positions. Callbacks may read shared state but must not
/// reenter the servo loop or invalidate the supplied pointers.
#[no_mangle]
pub unsafe extern "C" fn motion_update_mode(
    state: &ModeState, joints: *mut u8, count: usize, kinematic_count: usize,
    positions: *mut f64, position_capacity: usize, f: &JointFields, ops: &ModeOps,
) {
    let joint_at = |index| joints.add(index * f.width);
    if *state.enabling == 0 && *state.flags & ENABLE != 0 {
        (ops.clear_trajectory)();
        for index in 0..count {
            let joint = joint_at(index);
            let free = &mut *joint.add(f.free_planner).cast::<SimpleTp>();
            free.enable = 0;
            free.curr_vel = 0.;
            f.drain(joint);
            let flags = joint.add(f.flags).cast::<u16>();
            if *flags & JOINT_ACTIVE != 0 {
                *flags = (*flags | JOINT_IN_POSITION) & !JOINT_ENABLE;
                (ops.cancel_homing)(index as i32);
            }
        }
        (ops.abort_axis_jogs)();
        *state.flags &= !ENABLE;
    }
    if *state.enabling != 0 && *state.flags & ENABLE == 0 {
        (ops.prepare_enable)();
        for index in 0..count {
            let joint = joint_at(index);
            f.sync_free_position(joint, false);
            let flags = joint.add(f.flags).cast::<u16>();
            if *flags & JOINT_ACTIVE != 0 {
                *flags |= JOINT_ENABLE;
                (ops.cancel_homing)(index as i32);
            }
            *flags &= !JOINT_ERROR;
        }
        if *state.flags & ENABLE == 0 && *state.flags & TELEOP != 0 {
            (ops.sync_teleop_position)(0);
        }
        *state.flags = (*state.flags | ENABLE) & !ERROR;
    }

    if *state.teleoperating != 0 && *state.flags & TELEOP == 0 {
        if *state.flags & IN_POSITION != 0 {
            (ops.set_trajectory_position)();
            let retain_interpolators = *state.coord_cubic_active && (ops.external_offsets_active)() != 0;
            for index in 0..kinematic_count {
                let joint = joint_at(index);
                if !retain_interpolators {
                    f.drain(joint);
                }
                positions.add(index).write(joint.add(f.coarse_position).cast::<f64>().read());
            }
            for index in kinematic_count..position_capacity {
                positions.add(index).write(0.);
            }
            *state.coord_cubic_active = false;
            *state.flags = (*state.flags | TELEOP) & !(COORD | ERROR);
            (ops.finish_entering_teleop)(positions);
        } else {
            *state.teleoperating = 0;
        }
    } else {
        if *state.flags & IN_POSITION != 0 && *state.teleoperating == 0 && *state.flags & TELEOP != 0 {
            *state.flags &= !TELEOP;
            if *state.coordinating == 0 {
                for index in 0..kinematic_count {
                    f.sync_free_position(joint_at(index), false);
                }
            }
        }
        if *state.coordinating != 0 && *state.flags & COORD == 0 {
            if *state.flags & IN_POSITION != 0 {
                (ops.remove_external_offsets)();
                (ops.set_trajectory_position)();
                for index in 0..kinematic_count {
                    f.drain(joint_at(index));
                }
                *state.overriding = 0;
                *state.override_mask = 0;
                *state.flags = (*state.flags | COORD) & !(TELEOP | ERROR);
            } else {
                *state.coordinating = 0;
            }
        }
        if *state.coordinating == 0 && *state.flags & COORD != 0 {
            if *state.flags & IN_POSITION != 0 {
                for index in 0..count {
                    f.sync_free_position(joint_at(index), true);
                }
                *state.flags &= !(COORD | TELEOP | ERROR);
            } else {
                *state.coordinating = 1;
            }
        }
    }
    *state.mode = if *state.flags & ENABLE == 0 {
        0
    } else if *state.flags & TELEOP != 0 {
        2
    } else if *state.flags & COORD != 0 {
        3
    } else {
        1
    };
}

#[test]
fn fault_priority_and_override() {
    let mut flags = JOINT_ACTIVE | JOINT_ENABLE | POSITIVE_LIMIT | AMPLIFIER_FAULT | FOLLOWING_ERROR;
    assert_eq!(unsafe { motion_joint_fault(&mut flags, 3, 1 << 6, 0) }, 1);
    assert_eq!(unsafe { motion_joint_fault(&mut flags, 3, 0, 0) }, 4);
    flags &= !JOINT_ERROR;
    assert_eq!(unsafe { motion_joint_fault(&mut flags, 3, 2 << 6, 0) }, 2);
    flags &= !(JOINT_ERROR | AMPLIFIER_FAULT);
    assert_eq!(unsafe { motion_joint_fault(&mut flags, 3, 0, 1) }, 3);
    flags &= !(JOINT_ERROR | JOINT_ENABLE);
    assert_eq!(unsafe { motion_joint_fault(&mut flags, 3, 0, 0) }, 0);
    assert_eq!(flags & JOINT_ERROR, 0);
}

#[repr(C)]
pub struct FaultInputs {
    joint_count: usize,
    spindle_count: usize,
    misc_count: usize,
    enabled: i32,
    enable_input: i32,
    override_mask: u32,
}

#[repr(C)]
pub struct FaultOps {
    homing: unsafe extern "C" fn(i32) -> i32,
    spindle_fault: unsafe extern "C" fn(i32) -> i32,
    misc_fault: unsafe extern "C" fn(i32) -> i32,
    report: unsafe extern "C" fn(i32, i32),
}

/// Check global inputs and joint faults in servo order.
///
/// # Safety
/// Joint storage and all callback targets must remain valid for the whole pass.
#[no_mangle]
pub unsafe extern "C" fn motion_check_faults(
    joints: *mut u8, enabling: *mut i32, inputs: &FaultInputs,
    f: &JointFields, ops: &FaultOps,
) {
    if inputs.enabled != 0 {
        if inputs.enable_input == 0 {
            (ops.report)(0, 0);
            *enabling = 0;
        }
        for index in 0..inputs.spindle_count {
            if (ops.spindle_fault)(index as i32) != 0 {
                (ops.report)(1, index as i32);
                *enabling = 0;
            }
        }
    }
    for index in 0..inputs.joint_count {
        let flags = joints.add(index * f.width + f.flags).cast::<u16>();
        if *flags & (JOINT_ACTIVE | JOINT_ENABLE) != JOINT_ACTIVE | JOINT_ENABLE {
            continue;
        }
        let fault = motion_joint_fault(
            &mut *flags, index as u32, inputs.override_mask, (ops.homing)(index as i32),
        );
        if fault != 0 {
            if fault < 4 {
                (ops.report)(fault + 1, index as i32);
            }
            *enabling = 0;
        }
    }
    if inputs.enabled != 0 {
        for index in 0..inputs.misc_count {
            if (ops.misc_fault)(index as i32) != 0 {
                (ops.report)(5, index as i32);
                *enabling = 0;
            }
        }
    }
}
