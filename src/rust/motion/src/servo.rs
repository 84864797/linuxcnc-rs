// SPDX-License-Identifier: GPL-2.0-only
//! Scheduling and shared status publication for one servo cycle.
use core::ffi::c_long;
use core::sync::atomic::{fence, Ordering};

#[repr(C)]
pub struct ServoState {
    head: *mut u8,
    tail: *mut u8,
    heartbeat: *mut u32,
    on_soft_limit: *const i32,
    mode: *const i32,
}

#[repr(C)]
pub struct ServoOps {
    read_homing_pins: unsafe extern "C" fn(),
    switch_kinematics: unsafe extern "C" fn(),
    process_inputs: unsafe extern "C" fn(),
    read_cartesian_feedback: unsafe extern "C" fn(),
    process_probe: unsafe extern "C" fn(),
    check_faults: unsafe extern "C" fn(),
    update_mode: unsafe extern "C" fn(),
    jog_inhibited: unsafe extern "C" fn() -> i32,
    joint_wheels: unsafe extern "C" fn(),
    axis_wheels: unsafe extern "C" fn(),
    home: unsafe extern "C" fn() -> i32,
    request_teleop: unsafe extern "C" fn(),
    generate_commands: unsafe extern "C" fn(c_long),
    compensation: unsafe extern "C" fn(),
    external_offsets: unsafe extern "C" fn(),
    publish_hal: unsafe extern "C" fn(),
    write_homing_pins: unsafe extern "C" fn(),
    publish_status: unsafe extern "C" fn(),
}

/// Run a single servo cycle through the machine interfaces.
///
/// # Safety
/// State pointers must remain valid for this cycle. Callbacks may update
/// shared status but must not replace the storage or reenter this function.
#[no_mangle]
pub unsafe extern "C" fn motion_servo_cycle(state: &ServoState, ops: &ServoOps, period: c_long) {
    state.head.write_volatile(state.head.read_volatile().wrapping_add(1));
    fence(Ordering::Release);

    (ops.read_homing_pins)();
    (ops.switch_kinematics)();
    (ops.process_inputs)();
    (ops.read_cartesian_feedback)();
    (ops.process_probe)();
    (ops.check_faults)();
    (ops.update_mode)();
    if (ops.jog_inhibited)() == 0 {
        (ops.joint_wheels)();
    }
    if *state.on_soft_limit == 0 && (ops.jog_inhibited)() == 0 {
        (ops.axis_wheels)();
    }
    if *state.mode == 1 && (ops.home)() != 0 {
        (ops.request_teleop)();
    }
    (ops.generate_commands)(period);
    (ops.compensation)();
    (ops.external_offsets)();
    (ops.publish_hal)();
    (ops.write_homing_pins)();
    (ops.publish_status)();

    state.heartbeat.write_volatile(state.heartbeat.read_volatile().wrapping_add(1));
    fence(Ordering::Release);
    state.tail.write_volatile(state.head.read_volatile());
}
