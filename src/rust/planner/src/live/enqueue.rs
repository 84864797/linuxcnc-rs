// SPDX-License-Identifier: GPL-2.0-only
//! Admission and publication of coordinated moves through the tpmod ABI.
use super::{read, write, CycleFields, PlannerFields, Record, POSITION_SYNC, RIGID_TAP};
use crate::geometry::{planner_pose, Circle9, Line9, Tap};
use crate::io::{planner_io_clear, Io};
use crate::path::optimize_queue;
use crate::queue::{available_records, planner_last, planner_put, tcqLen, Queue};

mod transition;
use transition::BlendConfig;

type Point = [f64; 3];
type Pose = [Point; 3];

const LINEAR: i32 = 1;
const CIRCULAR: i32 = 2;
const STOP: i32 = 0;
const PARABOLIC: i32 = 2;
const TRAVERSE: i32 = 1;
const FAIL: i32 = -1;
const ZERO_LENGTH: i32 = 5;

#[repr(C)]
pub struct MoveRequest {
    end: Pose,
    center: Point,
    normal: Point,
    velocity: f64,
    maximum_velocity: f64,
    acceleration: f64,
    reversal_scale: f64,
    kind: i32,
    canon: i32,
    turns: i32,
    indexer: i32,
    at_speed: i32,
    enables: u8,
}

#[repr(C)]
pub struct EnqueueOps {
    record: &'static CycleFields,
    planner: &'static PlannerFields,
    nominal_length: usize,
    kink_velocity: usize,
    segment_io: usize,
    pending_io: usize,
    next_id: usize,
    cycle_time: usize,
    termination: usize,
    planner_tolerance: usize,
    pitch: usize,
}

impl EnqueueOps {
    unsafe fn initialize(&self, planner: Record, tc: Record, request: &MoveRequest) -> i32 {
        let f = self.record;
        let start = read::<Pose>(planner, self.planner.goal);
        let pitch = read::<f64>(planner, self.pitch);
        let synchronized = read::<i32>(planner, self.planner.sync);
        let is_tap = request.kind == RIGID_TAP;
        if is_tap && synchronized == 0 {
            return FAIL;
        }
        let geometry = tc.add(f.geometry);
        let target = match request.kind {
            LINEAR => {
                let line = Line9::between(start, request.end);
                let length = line.length();
                geometry.cast::<Line9>().write(line);
                length
            }
            CIRCULAR => {
                let Some(circle) = Circle9::between(start, request.end, request.center, request.normal, request.turns) else {
                    return FAIL;
                };
                let length = circle.length();
                geometry.cast::<Circle9>().write(circle);
                length
            }
            RIGID_TAP => {
                let tap = Tap::between(start, request.end, request.reversal_scale);
                let length = tap.xyz.length + 10. * pitch;
                geometry.cast::<Tap>().write(tap);
                length
            }
            _ => return FAIL,
        };
        if !is_tap && target < 1e-12 {
            return ZERO_LENGTH;
        }

        let period = read::<f64>(planner, self.cycle_time);
        let term = if is_tap { STOP } else { read::<i32>(planner, self.termination) };
        let maximum = if is_tap { request.maximum_velocity } else { request.maximum_velocity.min(target / period) };
        write(tc, f.motion, request.kind);
        write(tc, f.canon, if is_tap { 2i32 } else { request.canon });
        write(tc, f.at_speed, if is_tap { 1i32 } else { request.at_speed });
        write(tc, f.enables, request.enables);
        write(tc, f.indexer, if request.kind == LINEAR { request.indexer } else { -1i32 });
        write(tc, f.period, period);
        write(tc, f.id, -1i32);
        write(tc, f.active_depth, 1i32);
        write(tc, f.termination, term);
        write(tc, f.sync, synchronized);
        write(tc, f.pitch, pitch);
        write(tc, f.target, target);
        write(tc, f.maximum_velocity, maximum);
        write(tc, f.requested_velocity, request.velocity);
        write(tc, f.acceleration, request.acceleration);
        write(tc, self.kink_velocity, -1.);
        write(tc, f.tangential_ratio, 0.5);
        write(tc, f.tolerance, read::<f64>(planner, self.planner_tolerance));
        if !is_tap {
            write(tc, self.nominal_length, target);
        }
        0
    }

    unsafe fn finalize(&self, tc: Record) {
        let f = self.record;
        if tc.is_null() || read::<i32>(tc, f.finalized) != 0 {
            return;
        }
        let target = read::<f64>(tc, f.target);
        let period = read::<f64>(tc, f.period);
        let mut maximum = read::<f64>(tc, f.maximum_velocity).min(target / period);
        if read::<i32>(tc, f.motion) == CIRCULAR {
            let circle = &*tc.add(f.geometry).cast::<Circle9>();
            let acceleration = f.kinematics(tc).c.overall();
            let (speed, ratio) = circle.xyz.velocity_limits(maximum, acceleration);
            maximum = speed;
            write(tc, f.tangential_ratio, ratio);
        }
        write(tc, f.maximum_velocity, maximum);
        write(tc, f.finalized, 1i32);
    }

    unsafe fn stop_before(&self, previous: Record, current: Record) {
        write(previous, self.record.termination, STOP);
        write(current, self.record.blend_prev, 0i32);
    }
}

/// Publish one initialized record and advance the planner's goal and ID.
///
/// # Safety
/// The records and descriptor must be from the same C build. The planner
/// exclusively owns the queue, and the supplied record is outside the ring.
#[no_mangle]
pub unsafe extern "C" fn planner_publish_live(
    planner: Record, queue: *mut Queue, tc: Record, width: usize, advance_id: i32, ops: &EnqueueOps,
) -> i32 {
    let f = ops.record;
    let id = read::<i32>(planner, ops.next_id);
    let mut endpoint = [[0.; 3]; 3];
    let kind = read(tc, f.motion);
    if kind != RIGID_TAP {
        let result = planner_pose(kind, 2, read(tc, f.progress), read(tc, f.target),
            tc.add(f.geometry).cast(), &mut endpoint);
        if result != 0 {
            return result;
        }
    }
    write(tc, f.id, id);
    if planner_put(queue, tc, width) != 0 {
        return FAIL;
    }
    if advance_id != 0 {
        let next = id.wrapping_add(1);
        write(planner, ops.next_id, if next == i32::MIN { next + 1 } else { next });
        planner_io_clear(&mut *planner.add(ops.pending_io).cast::<Io>());
    }
    if kind != RIGID_TAP {
        write(planner, ops.planner.goal, endpoint);
    }
    write(planner, ops.planner.done, 0i32);
    write(planner, ops.planner.depth, tcqLen(queue));
    0
}

/// Admit a line, circle or tap through the live queue.
///
/// # Safety
/// The queue and planner must be exclusive. The C adapter zero-initializes
/// the record except for its state tag, and supplies the matching offsets.
#[no_mangle]
pub unsafe extern "C" fn planner_enqueue_live(
    planner: Record, queue: *mut Queue, tc: Record, arc: Record, width: usize,
    request: &MoveRequest, blend: &BlendConfig, ops: &EnqueueOps,
) -> i32 {
    let available = available_records(queue);
    if available == 0 {
        return FAIL;
    }
    let result = ops.initialize(planner, tc, request);
    if result != 0 {
        return result;
    }
    let pending = &*planner.add(ops.pending_io).cast::<Io>();
    if pending.pending != 0 {
        tc.add(ops.segment_io).cast::<Io>().write(*pending);
    }
    let f = ops.record;
    let previous = planner_last(queue, width);
    if !previous.is_null() {
        let enters_sync = read::<i32>(previous, f.sync) != POSITION_SYNC &&
            read::<i32>(tc, f.sync) == POSITION_SYNC;
        let changes_motion = (read::<i32>(previous, f.canon) == TRAVERSE) != (request.canon == TRAVERSE);
        if request.kind != RIGID_TAP {
            if enters_sync || changes_motion {
                ops.stop_before(previous, tc);
            }
            // A blend can add a record before the move itself.
            if blend.enabled != 0 && available >= 2 {
                ops.blend_transition(planner, queue, width, previous, tc, arc, blend);
            }
        }
        ops.finalize(previous);
        if (read::<i32>(previous, f.sync) != POSITION_SYNC && read::<i32>(tc, f.sync) == POSITION_SYNC)
            || read::<i32>(tc, f.at_speed) != 0
        {
            ops.stop_before(previous, tc);
        }
    }
    let result = planner_publish_live(planner, queue, tc, width, 1, ops);
    if result == 0 {
        let period = read(planner, ops.cycle_time);
        let limit = read(planner, ops.planner.velocity_limit);
        optimize_queue(queue, width, period, blend.depth, |tc| {
            f.lookahead_view(tc, ops.kink_velocity, blend.max_feed_scale, limit)
        });
    }
    result
}
