// SPDX-License-Identifier: GPL-2.0-only
//! Activation, synchronization waits, status publication and retirement.
use super::{read, write, Cycle, Pose, Record, NO_SYNC, POSITION_SYNC, RIGID_TAP, TANGENT, WAIT};
use crate::queue::{tcqBackStep, tcqInit, tcqLen, tcqPop};
use crate::runtime::{planner_abort_ready, planner_poll_spindle, INDEX_SEEN};
use core::ptr;

pub(super) const INVALID_ID: i32 = i32::MIN;
const REVERSE_EMPTY: i32 = 6;
const TRAVERSE: i32 = 1;
const RAMP: i32 = 1;

pub(super) unsafe fn clear_queue(planner: Record, queue: *mut super::Queue, p: &super::PlannerFields) {
    tcqInit(queue);
    write(planner, p.goal, read::<Pose>(planner, p.position));
    for field in [p.depth, p.active_depth, p.aborting, p.pausing, p.exec_id, p.motion] {
        write(planner, field, 0i32);
    }
    write(planner, p.done, 1i32);
}

impl Cycle<'_> {
    pub(super) unsafe fn reset_status(&self) {
        let f = &self.ops.motion_fields;
        write(self.status, f.queue_length, tcqLen(self.queue) as u32);
        write(self.status, f.requested_velocity, 0.);
        write(self.status, f.velocity, 0.);
    }

    pub(super) unsafe fn set_status(&self, record: Record) {
        let planner = self.planner.cast();
        let p = &self.ops.planner_fields;
        let s = &self.ops.motion_fields;
        if record.is_null() {
            write(self.status, s.distance_to_go, 0.);
            write(self.status, s.enables_queued, read::<u8>(self.status, s.enables_new));
            write(self.status, s.requested_velocity, 0.);
            write(self.status, s.velocity, 0.);
            write(self.status, s.spindle_sync, 0i32);
            write(self.status, s.distance, [0.; 9]);
            write(planner, p.motion, 0i32);
            write(planner, p.active_depth, 0i32);
            return;
        }

        let f = &self.ops.fields;
        write(planner, p.motion, read::<i32>(record, f.canon));
        write(planner, p.active_depth, read::<i32>(record, f.active_depth));
        write(planner, p.exec_id, read::<i32>(record, f.id));
        write(self.status, s.distance_to_go, read::<f64>(record, f.target) - read::<f64>(record, f.progress));
        write(self.status, s.enables_queued, read::<u8>(record, f.enables));
        write(self.status, s.requested_velocity, read::<f64>(record, f.requested_velocity));
        write(self.status, s.velocity, read::<f64>(record, f.velocity));

        let mut distance = [0.; 9];
        if (self.ops.get_pose)(record, 2, &mut distance) == 0 {
            for (remaining, current) in distance.iter_mut().zip(read::<Pose>(planner, p.position)) {
                *remaining -= current;
            }
            write(self.status, s.distance, distance);
        }
    }

    pub(super) unsafe fn reset_queue(&self, aborted: bool) {
        let planner = self.planner.cast();
        let p = &self.ops.planner_fields;
        clear_queue(planner, self.queue, p);
        if aborted {
            write(planner, p.sync, NO_SYNC);
            write(planner, p.reverse, 0i32);
            write(planner, p.waiting_index, INVALID_ID);
            write(planner, p.waiting_speed, INVALID_ID);
        }
    }

    pub(super) unsafe fn abort_ready(&self, tc: Record, next: Record) -> bool {
        let planner = self.planner.cast();
        let p = &self.ops.planner_fields;
        let velocity = self.ops.fields.velocity;
        read::<i32>(planner, p.aborting) != 0
            && planner_abort_ready(
                read(planner, p.waiting_index),
                read(planner, p.waiting_speed),
                read(tc, velocity),
                if next.is_null() { 0. } else { read(next, velocity) },
            ) != 0
    }

    unsafe fn set_tag(&self, tc: Record) {
        let planner: Record = self.planner.cast();
        let p = &self.ops.planner_fields;
        ptr::copy_nonoverlapping(tc.add(self.ops.fields.tag), planner.add(p.exec_tag), p.tag_size);
    }

    pub(super) unsafe fn poll_spindle(&self, tc: Record) -> i32 {
        let planner: Record = self.planner.cast();
        let p = &self.ops.planner_fields;
        let f = &self.ops.fields;
        let id = read::<i32>(tc, f.id);
        let old_index = read::<i32>(planner, p.waiting_index);
        let old_speed = read::<i32>(planner, p.waiting_speed);
        if old_index != INVALID_ID && old_index != id {
            (self.ops.stale_wait)(old_index, id, 1);
        }
        if old_speed != INVALID_ID && old_speed != id {
            (self.ops.stale_wait)(old_speed, id, 0);
        }

        let ready = old_speed == INVALID_ID || old_speed != id || (self.ops.all_spindles_ready)() != 0;
        let index_enabled = if old_index != INVALID_ID && old_index == id {
            let spindle = (self.ops.selected_spindle)(self.planner);
            read(spindle, self.ops.spindle_fields.index_enable)
        } else {
            0
        };
        let wait = planner_poll_spindle(
            &mut *planner.add(p.waiting_speed).cast(),
            &mut *planner.add(p.waiting_index).cast(),
            id,
            ready as i32,
            index_enabled,
        );
        if wait == INDEX_SEEN {
            write(self.status, self.ops.motion_fields.spindle_sync, 1i32);
            write(tc, f.sync_accel, 1i32);
            write(planner, p.spindle_revs, 0.);
            self.set_tag(tc);
            return 0;
        }
        wait
    }

    pub(super) unsafe fn activate(&self, tc: Record) -> i32 {
        let f = &self.ops.fields;
        if read::<i32>(tc, f.active) != 0 {
            return 0;
        }
        let sync = read::<i32>(tc, f.sync);
        let motion = read::<i32>(tc, f.motion);
        if self.reverse != 0 && (motion == RIGID_TAP || sync != NO_SYNC) {
            return REVERSE_EMPTY;
        }
        let canon = read::<i32>(tc, f.canon);
        let progress = read::<f64>(tc, f.progress);
        let length = if self.reverse == 1 { progress } else { read::<f64>(tc, f.target) - progress };
        let velocity = read::<f64>(tc, f.velocity);
        let exit = read::<f64>(tc, f.final_velocity);
        let target = self.target_speed(tc);
        let time = 2. * length / (velocity + exit.min(target));
        if time < 1. / self.ramp_frequency.max(1e-12)
            && canon != TRAVERSE && read::<i32>(tc, f.termination) == TANGENT
            && motion != RIGID_TAP && length != 0.
        {
            write(tc, f.acceleration_mode, RAMP);
        }

        let planner = self.planner.cast();
        let p = &self.ops.planner_fields;
        let needs_index = sync == POSITION_SYNC
            && read::<i32>(self.status, self.ops.motion_fields.spindle_sync) == 0;
        let id = read::<i32>(tc, f.id);
        if (read::<i32>(tc, f.at_speed) != 0 || needs_index) && (self.ops.all_spindles_ready)() == 0 {
            write(planner, p.waiting_speed, id);
            return WAIT;
        }
        let indexer = read::<i32>(tc, f.indexer);
        if indexer != -1 {
            (self.ops.set_rotary_unlock)(indexer, 1);
            if (self.ops.rotary_unlocked)(indexer) == 0 {
                return WAIT;
            }
        }

        write(tc, f.active, 1i32);
        write(planner, p.motion, canon);
        write(tc, f.blending_next, 0i32);
        write(tc, f.final_decel, 0i32);
        if needs_index {
            write(planner, p.waiting_index, id);
            let spindle = (self.ops.selected_spindle)(self.planner);
            write(spindle, self.ops.spindle_fields.index_enable, 1i32);
            write(planner, p.spindle_offset, 0.);
            return WAIT;
        }
        self.set_tag(tc);
        0
    }

    pub(super) unsafe fn complete(&self, tc: Record) {
        let planner = self.planner.cast();
        let p = &self.ops.planner_fields;
        let f = &self.ops.fields;
        if read::<i32>(planner, p.waiting_speed) == read::<i32>(tc, f.id) {
            return;
        }

        let indexer = read::<i32>(tc, f.indexer);
        if indexer != -1 {
            (self.ops.set_rotary_unlock)(indexer, 0);
            if (self.ops.rotary_unlocked)(indexer) != 0 {
                return;
            }
        }
        let offset = if read::<i32>(tc, f.sync) == NO_SYNC {
            0.
        } else {
            read::<f64>(planner, p.spindle_offset) + read::<f64>(tc, f.target) / read::<f64>(tc, f.pitch)
        };
        write(planner, p.spindle_offset, offset);

        write(tc, f.active, 0i32);
        write(tc, f.remove, 0i32);
        write(tc, f.is_blending, 0i32);
        write(tc, f.splitting, 0i32);
        write(tc, f.period, self.period);
        write(tc, f.velocity, 0.);
        write(tc, f.exit, 0.);
        if self.reverse != 0 {
            tcqBackStep(self.queue);
        } else {
            let rc = tcqPop(self.queue);
            if rc != 0 {
                (self.ops.pop_error)(rc);
            }
        }
    }
}
