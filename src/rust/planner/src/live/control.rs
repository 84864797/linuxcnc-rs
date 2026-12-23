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
    if planner_moving(planner, status, fields) != 0 {
        return -1;
    }
    if !matches!(direction, 0 | 1) {
        return -9;
    }
    write(planner, fields.planner.reverse, direction);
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

#[no_mangle]
pub unsafe extern "C" fn planner_moving(planner: Record, status: Record, fields: &ControlFields) -> i32 {
    let p = fields.planner;
    (read::<f64>(status, fields.status.velocity) >= 1e-8
        || read::<i32>(planner, p.waiting_index) != INVALID_ID
        || read::<i32>(planner, p.waiting_speed) != INVALID_ID) as i32
}

#[no_mangle]
pub unsafe extern "C" fn planner_limits(
    planner: Record, kind: i32, value: f64, maximum: f64, fields: &ControlFields,
) -> i32 {
    if planner.is_null() || !value.is_finite() {
        return -1;
    }
    match kind {
        0 if value > 0. => write(planner, fields.cycle_time, value),
        1 if value > 0. && maximum.is_finite() && maximum > 0. => {
            write(planner, fields.maximum_velocity, value);
            write(planner, fields.initial_velocity, maximum);
        }
        2 => write(planner, fields.planner.velocity_limit, value.max(0.)),
        3 if value > 0. => write(planner, fields.maximum_acceleration, value),
        _ => return -1,
    }
    0
}

#[no_mangle]
pub unsafe extern "C" fn planner_set_id(planner: Record, id: i32, fields: &ControlFields) -> i32 {
    if planner.is_null() || id == INVALID_ID {
        return -1;
    }
    write(planner, fields.next_id, id);
    0
}

#[no_mangle]
pub unsafe extern "C" fn planner_position(
    planner: Record, pose: *const Pose, mode: i32, fields: &ControlFields,
) -> i32 {
    if planner.is_null() || pose.is_null() {
        return if mode == 2 { -2 } else { -1 };
    }
    let p = fields.planner;
    let mut next = pose.read();
    if mode == 2 {
        for (axis, current) in next.iter_mut().zip(read::<Pose>(planner, p.position)) {
            *axis += current;
        }
    }
    if !next.iter().all(|v| v.is_finite()) {
        return -9;
    }
    write(planner, p.position, next);
    if mode == 0 {
        write(planner, p.goal, next);
    }
    0
}
