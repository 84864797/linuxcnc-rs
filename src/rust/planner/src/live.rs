// SPDX-License-Identifier: GPL-2.0-only
//! Cycle dispatch for the LinuxCNC tpmod ABI. C supplies the field layouts
//! and access to motion callbacks.
mod lifecycle;
mod control;
mod integration;
mod kinematics;
mod enqueue;
mod synchronization;

use crate::queue::{planner_item, Queue};
use core::{ffi::c_void, ptr};

type Planner = *mut c_void;
type Record = *mut u8;
type Pose = [f64; 9];

const WAIT: i32 = 4;
const STOPPED: i32 = 3;
const RIGID_TAP: i32 = 3;
const TANGENT: i32 = 3;
const NO_SYNC: i32 = 0;
const VELOCITY_SYNC: i32 = 1;
const POSITION_SYNC: i32 = 2;

#[repr(C)]
pub struct CycleFields {
    motion: usize,
    sync: usize,
    splitting: usize,
    remove: usize,
    progress: usize,
    target: usize,
    termination: usize,
    period: usize,
    velocity: usize,
    exit: usize,
    id: usize,
    active: usize,
    canon: usize,
    acceleration_mode: usize,
    final_velocity: usize,
    at_speed: usize,
    indexer: usize,
    blending_next: usize,
    final_decel: usize,
    is_blending: usize,
    sync_accel: usize,
    pitch: usize,
    active_depth: usize,
    enables: usize,
    requested_velocity: usize,
    tag: usize,
    target_velocity: usize,
    blend_start: usize,
    blend_velocity: usize,
    maximum_velocity: usize,
    geometry: usize,
    acceleration: usize,
    tangential_ratio: usize,
    kink_accel_prev: usize,
    kink_accel_next: usize,
    blend_prev: usize,
    tolerance: usize,
    finalized: usize,
    optimization_state: usize,
}

#[repr(C)]
pub struct PlannerFields {
    position: usize,
    goal: usize,
    done: usize,
    depth: usize,
    active_depth: usize,
    aborting: usize,
    pausing: usize,
    exec_id: usize,
    motion: usize,
    sync: usize,
    reverse: usize,
    spindle_offset: usize,
    spindle_revs: usize,
    waiting_index: usize,
    waiting_speed: usize,
    exec_tag: usize,
    tag_size: usize,
    velocity_limit: usize,
}

#[repr(C)]
pub struct MotionFields {
    queue_length: usize,
    requested_velocity: usize,
    velocity: usize,
    spindle_sync: usize,
    distance_to_go: usize,
    distance: usize,
    enables_new: usize,
    enables_queued: usize,
    net_feed_scale: usize,
    stepping: usize,
}

#[repr(C)]
pub struct SpindleFields {
    index_enable: usize,
    revolutions: usize,
    direction: usize,
    feedback_speed: usize,
    command_speed: usize,
}

#[repr(C)]
pub struct CycleOps {
    fields: CycleFields,
    planner_fields: PlannerFields,
    motion_fields: MotionFields,
    spindle_fields: SpindleFields,
    all_spindles_ready: unsafe extern "C" fn() -> i32,
    selected_spindle: unsafe extern "C" fn(Planner) -> Record,
    set_rotary_unlock: unsafe extern "C" fn(i32, i32),
    rotary_unlocked: unsafe extern "C" fn(i32) -> i32,
    stale_wait: unsafe extern "C" fn(i32, i32, i32),
    pop_error: unsafe extern "C" fn(i32),
    split_error: unsafe extern "C" fn(Record, f64),
    debug_step: Option<unsafe extern "C" fn(Planner, Record, Record, f64)>,
    write_io: unsafe extern "C" fn(Record),
    get_pose: unsafe extern "C" fn(Record, i32, *mut Pose) -> i32,
    invalid_displacement: unsafe extern "C" fn(Planner, *const Pose),
    invalid_termination: unsafe extern "C" fn(Record),
}

unsafe fn read<T: Copy>(record: Record, field: usize) -> T {
    record.add(field).cast::<T>().read()
}

unsafe fn write<T>(record: Record, field: usize, value: T) {
    record.add(field).cast::<T>().write(value);
}

struct Cycle<'a> {
    planner: Planner,
    queue: *mut Queue,
    status: Record,
    ops: &'a CycleOps,
    width: usize,
    period: f64,
    reverse: i32,
    ramp_frequency: f64,
    max_feed_scale: f64,
}

impl Cycle<'_> {
    unsafe fn publish(&self, record: Record) {
        (self.ops.write_io)(record);
        self.set_status(record);
    }

    unsafe fn regular(&self, tc: Record, next: Record) {
        let f = &self.ops.fields;
        write(tc, f.period, self.period);
        self.step(tc, next);
        self.prepare_blend(tc, next);

        if next.is_null() || !self.is_blending(tc) {
            self.publish(tc);
            return;
        }
        self.update_blend(tc, next);
        let first_speed: f64 = read(tc, f.velocity);
        let next_speed: f64 = read(next, f.velocity);
        if first_speed > next_speed {
            self.set_status(tc);
        } else {
            self.publish(next);
        }
        write(self.status, self.ops.motion_fields.velocity, first_speed + next_speed);
    }

    unsafe fn split(&self, tc: Record, next: Record, after_next: Record) -> i32 {
        let f = &self.ops.fields;
        let before = match self.pose(tc) {
            Ok(pose) => pose,
            Err(rc) => return rc,
        };
        let end = if self.reverse == 1 { 0. } else { read::<f64>(tc, f.target) };
        write(tc, f.progress, end);
        let rc = self.move_from(tc, before);
        if rc != 0 {
            return rc;
        }
        write(tc, f.remove, 1i32);
        if next.is_null() {
            return 0;
        }

        let first_has_majority = match read::<i32>(tc, f.termination) {
            TANGENT => {
                let first: f64 = read(tc, f.period);
                let remaining = self.period - first;
                write(next, f.period, remaining);
                write(next, f.velocity, read::<f64>(tc, f.exit));
                // The next update can overwrite its allocated cycle time.
                first > remaining
            }
            0..=2 => false,
            _ => {
                (self.ops.invalid_termination)(tc);
                false
            }
        };
        self.step(next, after_next);
        self.publish(if first_has_majority { tc } else { next });
        0
    }
}

/// Run one servo-facing trajectory planner cycle.
///
/// # Safety
/// The planner and queue must be exclusively owned for this call. The
/// offsets and width must describe its actual C records. The motion status
/// record must be valid and writable. Callback pointers
/// are valid and callbacks must not reenter the planner or invalidate the
/// records except when resetting or completing the queue entry.
#[no_mangle]
pub unsafe extern "C" fn planner_run_cycle(
    planner: Planner,
    queue: *mut Queue,
    width: usize,
    period: f64,
    reverse: i32,
    status: Record,
    ramp_frequency: f64,
    max_feed_scale: f64,
    ops: &CycleOps,
) -> i32 {
    Cycle { planner, queue, status, ops, width, period, reverse, ramp_frequency, max_feed_scale }.run()
}

impl Cycle<'_> {
    unsafe fn run(&self) -> i32 {
        let ops = self.ops;
        let tc = planner_item(self.queue, 0, self.width);
        let direction = if self.reverse != 0 { -1 } else { 1 };
        let next = planner_item(self.queue, direction, self.width);
        self.reset_status();
        if tc.is_null() {
            self.reset_queue(false);
            self.set_status(ptr::null_mut());
            return WAIT;
        }
        if self.abort_ready(tc, next) {
            self.reset_queue(true);
            return STOPPED;
        }
        if self.poll_spindle(tc) == WAIT {
            return WAIT;
        }
        let activation = self.activate(tc);
        if activation != 0 {
            return activation;
        }

        let f = &ops.fields;
        if read::<i32>(tc, f.motion) == RIGID_TAP {
            self.update_tap(tc);
        }
        match read::<i32>(tc, f.sync) {
            NO_SYNC => write(self.status, ops.motion_fields.spindle_sync, 0i32),
            VELOCITY_SYNC => self.sync_velocity(tc, next),
            POSITION_SYNC => self.sync_position(tc, next),
            _ => {}
        }
        write(tc, f.is_blending, 0i32);
        if !next.is_null() {
            write(next, f.is_blending, 0i32);
        }

        if read::<i32>(tc, f.remove) == 0 {
            if read::<i32>(tc, f.splitting) != 0 {
                let after_next = if next.is_null() {
                    ptr::null_mut()
                } else {
                    planner_item(self.queue, direction * 2, self.width)
                };
                let rc = self.split(tc, next, after_next);
                if rc != 0 {
                    return rc;
                }
            } else {
                self.regular(tc, next);
            }
        }
        if read::<i32>(tc, f.remove) != 0 {
            self.complete(tc);
        }
        0
    }
}
