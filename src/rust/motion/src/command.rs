// SPDX-License-Identifier: GPL-2.0-only
//! Shared motion command acknowledgement and mode requests.
use core::ffi::{c_long, c_void};
use core::sync::atomic::{fence, Ordering};

#[repr(C)]
pub struct CommandState {
    status_head: *mut u8,
    status_tail: *mut u8,
    config_head: *const u8,
    config_tail: *mut u8,
    internal_head: *mut u8,
    internal_tail: *mut u8,
    echo: *mut i32,
    sequence: *mut i32,
    status: *mut i32,
}

/// Read and acknowledge at most one shared memory command, with the command
/// mutex owned by the C caller. Finish publishing even if a handler exits early.
///
/// # Safety
/// The command and publication pointers must remain valid while dispatch runs.
#[no_mangle]
pub unsafe extern "C" fn motion_command_cycle(
    state: &CommandState, command: i32, sequence: i32,
    context: *mut c_void, period: c_long, dispatch: unsafe extern "C" fn(*mut c_void, c_long) -> i32,
) {
    if *state.sequence == sequence {
        return;
    }
    state.status_head.write_volatile(state.status_head.read_volatile().wrapping_add(1));
    state.internal_head.write_volatile(state.internal_head.read_volatile().wrapping_add(1));
    fence(Ordering::Release);
    *state.echo = command;
    *state.sequence = sequence;
    *state.status = 0;
    dispatch(context, period);
    fence(Ordering::Release);
    state.status_tail.write_volatile(state.status_head.read_volatile());
    state.config_tail.write_volatile(state.config_head.read_volatile());
    state.internal_tail.write_volatile(state.internal_head.read_volatile());
}

#[repr(C)]
pub struct ModeRequest {
    enabling: *mut i32,
    coordinating: *mut i32,
    teleoperating: *mut i32,
    enable_input: i32,
    inverse_only: i32,
    identity: i32,
    all_homed: i32,
}

/// Return one if the enable pin rejects enabling, or two if coordinated mode
/// needs homing. Other requests are recorded for the following servo cycle.
///
/// # Safety
/// The request pointers must refer to the live mode request fields.
#[no_mangle]
pub unsafe extern "C" fn motion_request_mode(
    state: &ModeRequest, code: i32, abort_axis_jogs: unsafe extern "C" fn(),
) -> i32 {
    match code {
        2 | 3 => {
            if code == 2 && state.enable_input == 0 {
                return 1;
            }
            *state.enabling = (code == 2) as i32;
            if state.inverse_only != 0 {
                *state.coordinating = 0;
                *state.teleoperating = 0;
            }
        }
        9 => {
            abort_axis_jogs();
            *state.coordinating = 0;
            *state.teleoperating = 0;
        }
        10 => {
            *state.teleoperating = 0;
            let allowed = state.identity != 0 || state.all_homed != 0;
            *state.coordinating = allowed as i32;
            if !allowed {
                return 2;
            }
        }
        _ => {}
    }
    0
}

#[test]
fn command_acknowledged_even_with_early_return() {
    unsafe extern "C" fn rejected(status: *mut c_void, _: c_long) -> i32 {
        status.cast::<i32>().write(3);
        0
    }
    let (mut head, mut tail, mut config_tail, mut internal_head, mut internal_tail) = (255, 255, 3, 7, 7);
    let config_head = 4;
    let (mut echo, mut sequence, mut status) = (0, 0, -1);
    let status_ptr = core::ptr::addr_of_mut!(status);
    let state = CommandState {
        status_head: &mut head, status_tail: &mut tail,
        config_head: &config_head, config_tail: &mut config_tail,
        internal_head: &mut internal_head, internal_tail: &mut internal_tail,
        echo: &mut echo, sequence: &mut sequence, status: status_ptr,
    };
    let context = status_ptr.cast();
    unsafe { motion_command_cycle(&state, 44, 1, context, 1_000_000, rejected) };
    assert_eq!((head, tail, config_tail, internal_head, internal_tail), (0, 0, 4, 8, 8));
    assert_eq!((echo, sequence, status), (44, 1, 3));
    unsafe { motion_command_cycle(&state, 44, 1, context, 1_000_000, rejected) };
    assert_eq!((head, internal_head), (0, 8));
}

#[repr(C)]
pub struct RunState {
    flags: *mut u16,
    paused: *mut i32,
    stepping: *mut i32,
    id: *const i32,
    step_id: *mut i32,
    joints: *mut u8,
    joint_count: usize,
    joint_width: usize,
    joint_flags: usize,
    free_planner: usize,
}

#[repr(C)]
pub struct RunOps {
    pause: unsafe extern "C" fn(),
    resume: unsafe extern "C" fn(),
    set_direction: unsafe extern "C" fn(i32),
    abort_trajectory: unsafe extern "C" fn(),
    abort_axis_jogs: unsafe extern "C" fn(),
    home_idle: unsafe extern "C" fn(i32) -> i32,
    cancel_home: unsafe extern "C" fn(i32),
}

/// Execute a run-control command and report a rejected step to the adapter.
///
/// # Safety
/// The status and joint pointers must be valid while the command lock is held.
#[no_mangle]
pub unsafe extern "C" fn motion_run_command(state: &RunState, code: i32, ops: &RunOps) -> i32 {
    match code {
        1 => {
            if *state.flags & 16 != 0 {
                (ops.abort_axis_jogs)();
            } else if *state.flags & 4 != 0 {
                (ops.abort_trajectory)();
            } else {
                for index in 0..state.joint_count {
                    let joint = state.joints.add(index * state.joint_width);
                    (*joint.add(state.free_planner).cast::<crate::SimpleTp>()).enable = 0;
                    if (ops.home_idle)(index as i32) == 0 {
                        (ops.cancel_home)(index as i32);
                    }
                }
            }
            *state.flags &= !8;
            for index in 0..state.joint_count {
                let joint = state.joints.add(index * state.joint_width);
                *joint.add(state.joint_flags).cast::<u16>() &= !(0x0008 | 0x0080);
            }
            *state.paused = 0;
        }
        4 => {
            (ops.pause)();
            *state.paused = 1;
        }
        5 => (ops.set_direction)(1),
        6 => (ops.set_direction)(0),
        7 => {
            *state.stepping = 0;
            (ops.resume)();
            *state.paused = 0;
        }
        8 => {
            if *state.paused == 0 {
                return 1;
            }
            *state.step_id = *state.id;
            *state.stepping = 1;
            (ops.resume)();
            *state.paused = 1;
        }
        _ => {}
    }
    0
}

#[test]
fn step_requires_pause_and_captures_execution_id() {
    unsafe extern "C" fn noop() {}
    unsafe extern "C" fn noop_arg(_: i32) {}
    unsafe extern "C" fn idle(_: i32) -> i32 { 1 }
    let (mut flags, mut paused, mut stepping, mut step_id) = (1, 0, 0, 0);
    let id = 49;
    let state = RunState {
        flags: &mut flags, paused: &mut paused, stepping: &mut stepping, id: &id,
        step_id: &mut step_id, joints: core::ptr::null_mut(), joint_count: 0,
        joint_width: 0, joint_flags: 0, free_planner: 0,
    };
    let ops = RunOps {
        pause: noop, resume: noop, set_direction: noop_arg, abort_trajectory: noop,
        abort_axis_jogs: noop, home_idle: idle, cancel_home: noop_arg,
    };
    assert_eq!(unsafe { motion_run_command(&state, 8, &ops) }, 1);
    assert_eq!((stepping, step_id), (0, 0));
    assert_eq!(unsafe { motion_run_command(&state, 4, &ops) }, 0);
    assert_eq!(unsafe { motion_run_command(&state, 8, &ops) }, 0);
    assert_eq!((paused, stepping, step_id), (1, 1, 49));
    assert_eq!(unsafe { motion_run_command(&state, 7, &ops) }, 0);
    assert_eq!((paused, stepping), (0, 0));
}
