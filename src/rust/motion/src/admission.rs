// SPDX-License-Identifier: GPL-2.0-only
//! Admission and result handling for motion commands that enqueue a trajectory.
const LINE: i32 = 0;
const CIRCLE: i32 = 1;
const PROBE: i32 = 2;
const RIGID_TAP: i32 = 3;

const ENABLED_COORD: u16 = 0x0001 | 0x0004;
const MOTION_ERROR: u16 = 0x0008;
const JOINT_ACTIVE: u16 = 0x0002;
const JOINT_HARD_LIMITS: u16 = 0x0010 | 0x0020;
const INVALID_COMMAND: i32 = 2;
const INVALID_PARAMS: i32 = 3;
const BAD_EXEC: i32 = 4;

#[repr(C)]
pub struct MoveState {
    flags: *mut u16,
    command_status: *mut i32,
    at_speed: *mut i32,
    probing: *mut i32,
    probe_type: *mut u8,
    rehome_all: *mut i32,
}

#[repr(C)]
pub struct MoveRequest {
    kind: i32,
    motion_type: i32,
    spindle: i32,
    probe_type: u8,
}

#[repr(C)]
pub struct MoveOps {
    in_range: unsafe extern "C" fn(i32) -> i32,
    hard_limits_ok: unsafe extern "C" fn() -> i32,
    probe_pin: unsafe extern "C" fn() -> i32,
    css: unsafe extern "C" fn(i32) -> i32,
    enqueue: unsafe extern "C" fn(i32, i32) -> i32,
    abort: unsafe extern "C" fn(),
    report: unsafe extern "C" fn(i32, i32, i32),
}

unsafe fn reject(state: &MoveState, kind: i32, ops: &MoveOps, reason: i32, detail: i32) {
    (ops.report)(kind, reason, detail);
    match reason {
        1 => *state.command_status = INVALID_COMMAND,
        2 | 3 => *state.command_status = INVALID_PARAMS,
        // A rigid tap reports failure via the motion flag in 2.9.10.
        4..=6 if kind != RIGID_TAP => *state.command_status = BAD_EXEC,
        _ => {}
    }
    if reason != 1 {
        (ops.abort)();
    }
    *state.flags |= MOTION_ERROR;
}

/// Admit one move and publish command status and pending spindle waits.
///
/// # Safety
/// All pointers and callbacks must remain valid for the whole command.
#[no_mangle]
pub unsafe extern "C" fn motion_admit_move(
    state: &MoveState, request: &MoveRequest, ops: &MoveOps,
) {
    let kind = request.kind;
    if *state.flags & ENABLED_COORD != ENABLED_COORD {
        return reject(state, kind, ops, 1, 0);
    }
    if (ops.in_range)(kind) == 0 {
        return reject(state, kind, ops, 2, 0);
    }
    if (ops.hard_limits_ok)() == 0 {
        return reject(state, kind, ops, 3, 0);
    }
    if kind == PROBE && request.probe_type & 1 == 0 {
        let on_clear = request.probe_type & 2 != 0;
        if ((ops.probe_pin)() != 0) != on_clear {
            return reject(state, kind, ops, if on_clear { 5 } else { 4 }, 0);
        }
    }
    let feed = matches!(request.motion_type, 2 | 3 | 5);
    let issue_wait = *state.at_speed != 0 && (kind == CIRCLE || kind == LINE && feed);
    if issue_wait {
        *state.at_speed = 0;
    }
    if kind == LINE && !feed && (ops.css)(request.spindle) != 0 {
        *state.at_speed = 1;
    }
    let result = (ops.enqueue)(kind, issue_wait as i32);
    if kind == RIGID_TAP {
        *state.at_speed = 0;
    }
    if (kind == PROBE && result == -1) || (kind != PROBE && result < 0) {
        return reject(state, kind, ops, 6, result);
    }
    if matches!(kind, LINE | CIRCLE) && result != 0 {
        if issue_wait {
            *state.at_speed = 1;
        }
        return;
    }
    if kind == PROBE {
        *state.probing = 1;
        *state.probe_type = request.probe_type;
    }
    if kind != RIGID_TAP {
        *state.rehome_all = 1;
    }
    *state.flags &= !MOTION_ERROR;
}

#[no_mangle]
pub extern "C" fn motion_joint_endpoint(flags: u16, position: f64, minimum: f64, maximum: f64) -> i32 {
    if flags & JOINT_ACTIVE == 0 {
        return 0;
    }
    if !position.is_finite() {
        return 4;
    }
    (position > maximum) as i32 | ((position < minimum) as i32) << 1
}

#[no_mangle]
pub extern "C" fn motion_joint_hard_limit(flags: u16) -> i32 {
    (flags & JOINT_ACTIVE != 0 && flags & JOINT_HARD_LIMITS != 0) as i32
}

#[test]
fn ignored_feed_restores_pending_at_speed() {
    unsafe extern "C" fn yes() -> i32 { 1 }
    unsafe extern "C" fn in_range(_: i32) -> i32 { 1 }
    unsafe extern "C" fn no(_: i32) -> i32 { 0 }
    unsafe extern "C" fn zero_length(_: i32, wait: i32) -> i32 {
        // A result > 0 is nonfatal. Return failure if the wait was not consumed.
        if wait == 1 { 5 } else { -1 }
    }
    unsafe extern "C" fn abort() {}
    unsafe extern "C" fn report(_: i32, _: i32, _: i32) {}
    let (mut flags, mut status, mut wait, mut probing, mut probe_type, mut rehome) =
        (ENABLED_COORD, 0, 1, 0, 0, 0);
    let state = MoveState {
        flags: &mut flags, command_status: &mut status, at_speed: &mut wait,
        probing: &mut probing, probe_type: &mut probe_type, rehome_all: &mut rehome,
    };
    let ops = MoveOps {
        in_range, hard_limits_ok: yes, probe_pin: yes, css: no, enqueue: zero_length, abort, report,
    };
    let request = MoveRequest { kind: LINE, motion_type: 2, spindle: 0, probe_type: 0 };
    unsafe { motion_admit_move(&state, &request, &ops) };
    assert_eq!((status, wait, rehome), (0, 1, 0));
}

#[test]
fn endpoints_ignore_inactive_joints_and_reject_invalid_values() {
    assert_eq!(motion_joint_endpoint(0, f64::NAN, -1., 1.), 0);
    assert_eq!(motion_joint_endpoint(2, f64::INFINITY, -1., 1.), 4);
    assert_eq!(motion_joint_endpoint(2, 1., -1., 1.), 0);
    assert_eq!(motion_joint_endpoint(2, 2., -1., 1.), 1);
    assert_eq!(motion_joint_endpoint(2, -2., -1., 1.), 2);
}
