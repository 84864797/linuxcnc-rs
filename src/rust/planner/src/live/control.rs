// SPDX-License-Identifier: GPL-2.0-only
//! Planner initialization and controls behind the tpmod ABI.
use super::lifecycle::{clear_queue, INVALID_ID};
use super::{read, write, MotionFields, PlannerFields, Pose, Queue, Record, NO_SYNC, POSITION_SYNC, VELOCITY_SYNC};
use crate::io::{planner_io_clear, Io};

#[repr(C)]
pub struct ControlFields {
    planner: &'static PlannerFields,
    status: &'static MotionFields,
    queue_size: usize,
    next_id: usize,
    pending_io: usize,
    cycle_time: usize,
    initial_velocity: usize,
    maximum_velocity: usize,
    acceleration_limit: usize,
    maximum_acceleration: usize,
    maximum_rotation_velocity: usize,
    maximum_rotation_acceleration: usize,
    termination: usize,
    tolerance: usize,
    pitch: usize,
    spindle_number: usize,
    motion_flag: usize,
}

/// Clear the queue while preserving the planner's limits and current position.
#[no_mangle]
pub unsafe extern "C" fn planner_clear_live(
    planner: Record, queue: *mut Queue, status: Record, fields: &ControlFields,
) -> i32 {
    let p = fields.planner;
    let s = fields.status;
    clear_queue(planner, queue, p);
    write(planner, fields.queue_size, 0i32);
    write(planner, fields.next_id, 0i32);
    core::ptr::write_bytes(planner.add(p.exec_tag), 0, p.tag_size);
    write(planner, p.reverse, 0i32);
    write(planner, p.sync, NO_SYNC);
    write(planner, fields.pitch, 0.);
    write(status, s.velocity, 0.);
    write(status, s.requested_velocity, 0.);
    write(status, s.distance_to_go, 0.);
    write(status, s.distance, [0.; 9]);
    write(status, fields.motion_flag, read::<u16>(status, fields.motion_flag) | 0x0002);
    planner_io_clear(&mut *planner.add(fields.pending_io).cast::<Io>());
    0
}

fn active_limit(bounds: [f64; 3]) -> f64 {
    let [x, y, z] = bounds;
    bounds.into_iter().filter(|value| *value > 0.).fold(x.max(y).max(z), f64::min)
}

/// Initialize defaults using the axis limits supplied by the machine layer.
#[no_mangle]
pub unsafe extern "C" fn planner_init_live(
    planner: Record, queue: *mut Queue, status: Record, acceleration: &[f64; 3],
    velocity: &[f64; 3], fields: &ControlFields,
) -> i32 {
    let p = fields.planner;
    for field in [fields.cycle_time, p.velocity_limit, fields.initial_velocity, fields.acceleration_limit,
        fields.maximum_rotation_velocity, fields.maximum_rotation_acceleration,
        p.spindle_offset, p.spindle_revs, fields.tolerance]
    {
        write(planner, field, 0.);
    }
    write(planner, fields.maximum_acceleration, active_limit(*acceleration));
    write(planner, fields.maximum_velocity, active_limit(*velocity));
    write(planner, p.waiting_index, INVALID_ID);
    write(planner, p.waiting_speed, INVALID_ID);
    write(planner, fields.termination, 2i32);
    write::<Pose>(planner, p.position, [0.; 9]);
    planner_clear_live(planner, queue, status, fields)
}

#[no_mangle]
pub unsafe extern "C" fn planner_pause_live(planner: Record, paused: i32, fields: &ControlFields) -> i32 {
    if planner.is_null() {
        return -1;
    }
    write(planner, fields.planner.pausing, paused);
    0
}

#[no_mangle]
pub unsafe extern "C" fn planner_abort_live(planner: Record, fields: &ControlFields) -> i32 {
    if planner.is_null() {
        return -1;
    }
    let p = fields.planner;
    if read::<i32>(planner, p.aborting) == 0 {
        write(planner, p.pausing, 1i32);
        write(planner, p.aborting, 1i32);
    }
    planner_io_clear(&mut *planner.add(fields.pending_io).cast::<Io>());
    0
}

#[no_mangle]
pub unsafe extern "C" fn planner_set_direction_live(
    planner: Record, status: Record, direction: i32, fields: &ControlFields,
) -> i32 {
    let p = fields.planner;
    if read::<f64>(status, fields.status.velocity) >= 1e-8
        || read::<i32>(planner, p.waiting_index) != INVALID_ID
        || read::<i32>(planner, p.waiting_speed) != INVALID_ID
    {
        return -1;
    }
    if !matches!(direction, 0 | 1) {
        return -9;
    }
    write(planner, p.reverse, direction);
    0
}

#[no_mangle]
pub unsafe extern "C" fn planner_set_termination_live(
    planner: Record, termination: i32, tolerance: f64, fields: &ControlFields,
) -> i32 {
    if planner.is_null() || !matches!(termination, 0..=3) {
        return -1;
    }
    write(planner, fields.termination, termination);
    write(planner, fields.tolerance, tolerance);
    0
}

#[no_mangle]
pub unsafe extern "C" fn planner_set_spindle_sync_live(
    planner: Record, spindle: i32, pitch: f64, mode: i32, fields: &ControlFields,
) -> i32 {
    let sync = if pitch == 0. {
        NO_SYNC
    } else {
        write(planner, fields.pitch, pitch);
        write(planner, fields.spindle_number, spindle);
        if mode != 0 { VELOCITY_SYNC } else { POSITION_SYNC }
    };
    write(planner, fields.planner.sync, sync);
    0
}
