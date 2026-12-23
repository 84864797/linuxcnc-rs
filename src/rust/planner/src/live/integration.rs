// SPDX-License-Identifier: GPL-2.0-only
//! Advance a live segment and schedule its next boundary crossing.
use super::{read, write, Cycle, Pose, Record, RIGID_TAP, TANGENT};
use crate::path::{end_of_segment, planner_parabolic_target, SegmentEnd};
use crate::profile::step_resolved;
use core::ptr;

const PARABOLIC: i32 = 2;
const VELOCITY_EPSILON: f64 = 1e-8;

impl Cycle<'_> {
    pub(super) unsafe fn pose(&self, record: Record) -> Result<Pose, i32> {
        self.pose_at(record, 0)
    }

    pub(super) unsafe fn pose_at(&self, record: Record, which: i32) -> Result<Pose, i32> {
        let f = &self.ops.fields;
        let mut pose = [0.; 9];
        let rc = crate::geometry::planner_pose(
            read(record, f.motion), which, read(record, f.progress), read(record, f.target),
            record.add(f.geometry).cast(), pose.as_mut_ptr().cast(),
        );
        if rc == 0 { Ok(pose) } else { Err(rc) }
    }

    pub(super) unsafe fn move_from(&self, record: Record, before: Pose) -> i32 {
        let mut after = match self.pose(record) {
            Ok(pose) => pose,
            Err(rc) => return rc,
        };
        for (axis, previous) in after.iter_mut().zip(before) {
            *axis -= previous;
        }
        if after.iter().any(|axis| axis.is_nan()) {
            (self.ops.invalid_displacement)(self.planner, &after);
            return -9; // TP_ERR_INVALID
        }
        let planner = self.planner.cast();
        let offset = self.ops.planner_fields.position;
        let mut position: Pose = read(planner, offset);
        for (axis, displacement) in position.iter_mut().zip(after) {
            *axis += displacement;
        }
        write(planner, offset, position);
        0
    }

    pub(super) unsafe fn is_blending(&self, tc: Record) -> bool {
        let f = &self.ops.fields;
        let started = read::<i32>(tc, f.termination) == PARABOLIC
            && read::<i32>(tc, f.final_decel) != 0
            && read::<f64>(tc, f.velocity) < read::<f64>(tc, f.blend_velocity)
            && read::<i32>(tc, f.motion) != RIGID_TAP;
        let latched = read::<i32>(tc, f.blending_next) | started as i32;
        write(tc, f.blending_next, latched);
        latched != 0
    }

    pub(super) unsafe fn update_blend(&self, tc: Record, next: Record) {
        let f = &self.ops.fields;
        let saved = read::<f64>(next, f.target_velocity);
        let target = if self.feed_scale(next) > VELOCITY_EPSILON {
            write(next, f.is_blending, 1i32);
            planner_parabolic_target(
                read(tc, f.blend_start), read(tc, f.velocity),
                read(tc, f.blend_velocity), read(next, f.blend_velocity),
            )
        } else {
            0.
        };
        write(next, f.target_velocity, target);
        self.step(next, ptr::null_mut());
        write(next, f.target_velocity, saved);
    }

    pub(super) unsafe fn step(&self, tc: Record, next: Record) -> i32 {
        let before = match self.pose(tc) {
            Ok(pose) => pose,
            Err(rc) => return rc,
        };
        let f = &self.ops.fields;
        if read::<i32>(tc, f.blending_next) == 0 {
            write(tc, f.blend_start, read::<f64>(tc, f.velocity));
        }
        let target = self.target_speed(tc);
        let exit = self.exit_speed(tc, next);
        let limit = self.ops.fields.kinematics(tc).c.limit();
        let tangent = read::<i32>(tc, f.termination) == TANGENT;
        let ramp = tangent && read::<i32>(tc, f.acceleration_mode) != 0;
        let accel = step_resolved(
            read(tc, f.period), read(tc, f.target), target, exit, limit, ramp as i32,
            self.reverse, &mut *tc.add(f.progress).cast(), &mut *tc.add(f.velocity).cast(),
            &mut *tc.add(f.final_decel).cast(),
        );
        if let Some(debug) = self.ops.debug_step {
            debug(self.planner, tc, next, accel);
        }
        self.schedule_boundary(tc, next);
        self.move_from(tc, before)
    }

    unsafe fn schedule_boundary(&self, tc: Record, next: Record) {
        let f = &self.ops.fields;
        write(tc, f.period, self.period);
        let progress = read::<f64>(tc, f.progress);
        let reverse = self.reverse == 1;
        let target = if reverse { 0. } else { read(tc, f.target) };
        let distance = if reverse { progress } else { target - progress };
        let stop_only = self.reverse != 0 || matches!(read::<i32>(tc, f.termination), 0 | 1);
        let velocity = read::<f64>(tc, f.velocity);
        let exit = self.exit_speed(tc, next);
        let accel = self.ops.fields.kinematics(tc).c.limit();
        match end_of_segment(self.period, distance, velocity, exit, accel, stop_only) {
            SegmentEnd::Continue => {}
            SegmentEnd::Endpoint => {
                write(tc, f.progress, target);
                if self.reverse == 0 {
                    self.set_split(tc, 0., velocity);
                }
                if stop_only {
                    write(tc, f.remove, 1i32);
                }
            }
            SegmentEnd::Split { duration, exit } => {
                if duration == 0. {
                    write(tc, f.progress, target);
                }
                self.set_split(tc, duration, exit);
            }
        }
    }

    unsafe fn set_split(&self, tc: Record, duration: f64, exit: f64) {
        let f = &self.ops.fields;
        if read::<i32>(tc, f.splitting) != 0 && duration > 0. {
            (self.ops.split_error)(tc, duration);
            return;
        }
        write(tc, f.splitting, 1i32);
        write(tc, f.period, duration);
        write(tc, f.exit, exit);
    }
}
