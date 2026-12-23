// SPDX-License-Identifier: GPL-2.0-only
//! Probe events and motion abort decisions for the servo cycle.
use crate::{joint::JointFields, SimpleTp};

const JOINT_ACTIVE: u16 = 0x0002;

#[repr(C)]
pub struct ProbeState {
    previous: *mut i32,
    value: *mut i32,
    probing: *mut i32,
    tripped: *mut i32,
    flags: *mut u16,
    position: *mut [f64; 9],
    feedback: *const [f64; 9],
}

#[repr(C)]
pub struct ProbeInputs {
    pin: i32,
    probe_type: i32,
    queue_depth: i32,
    probe_move: i32,
    inhibit_home_error: i32,
    inhibit_jog_error: i32,
}

#[repr(C)]
pub struct ProbeOps {
    abort_trajectory: unsafe extern "C" fn(),
    homing: unsafe extern "C" fn(i32) -> i32,
    cancel_homing: unsafe extern "C" fn(i32),
    abort_axis_jogs: unsafe extern "C" fn() -> i32,
}

/// Process a probe sample. The result identifies a diagnostic to post in C.
///
/// # Safety
/// State pointers must be valid and the joint array must contain count entries.
/// Callbacks must not reenter the servo loop or invalidate the supplied storage.
#[no_mangle]
pub unsafe extern "C" fn motion_probe_cycle(
    state: &ProbeState, inputs: &ProbeInputs, joints: *mut u8, count: usize,
    fields: &JointFields, ops: &ProbeOps,
) -> i32 {
    let pin = inputs.pin != 0;
    let rising = *state.previous == 0 && pin;
    *state.previous = pin as i32;
    *state.value = pin as i32;
    let in_position = *state.flags & 2 != 0;
    if *state.probing != 0 {
        let on_clear = inputs.probe_type & 2 != 0;
        if pin != on_clear {
            *state.position = *state.feedback;
            *state.probing = 0;
            *state.tripped = 1;
            (ops.abort_trajectory)();
        } else if in_position && inputs.queue_depth == 0 {
            *state.position = *state.feedback;
            *state.probing = 0;
            if inputs.probe_type & 1 != 0 {
                *state.tripped = 0;
            } else {
                *state.flags |= 8;
                return if on_clear { 2 } else { 1 };
            }
        }
        return 0;
    }
    if !rising {
        return 0;
    }
    if !in_position && inputs.queue_depth != 0 {
        if inputs.probe_move == 0 {
            (ops.abort_trajectory)();
            *state.flags |= 8;
            return 3;
        }
        return 0;
    }

    let mut aborted = 0;
    for index in 0..count {
        let joint = joints.add(index * fields.width);
        if joint.add(fields.flags).cast::<u16>().read() & JOINT_ACTIVE == 0 {
            continue;
        }
        if inputs.inhibit_home_error == 0 && (ops.homing)(index as i32) != 0 {
            (ops.cancel_homing)(index as i32);
            aborted = 4;
        }
        if inputs.inhibit_jog_error == 0 {
            let free = &mut *joint.add(fields.free_planner).cast::<SimpleTp>();
            if free.enable == 1 {
                free.enable = 0;
                if aborted == 0 {
                    aborted = 5;
                }
            }
        }
    }
    if inputs.inhibit_jog_error == 0 && (ops.abort_axis_jogs)() != 0 {
        return 6;
    }
    aborted
}
