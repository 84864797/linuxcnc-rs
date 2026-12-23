// SPDX-License-Identifier: GPL-2.0-only
//! Apply spindle feedback and rigid tap phase changes to the live segments.
use super::{read, write, Cycle, Record, NO_SYNC, RIGID_TAP};
use crate::geometry::Tap;
use crate::spindle::{planner_spindle_position, planner_spindle_velocity, signed_phase, TapMove};

impl Cycle<'_> {
    unsafe fn phase(&self, spindle: Record) -> f64 {
        let f = &self.ops.spindle_fields;
        signed_phase(read(spindle, f.revolutions), read(spindle, f.direction))
    }

    pub(super) unsafe fn update_tap(&self, tc: Record) {
        let f = &self.ops.fields;
        let spindle = (self.ops.selected_spindle)(self.planner);
        let phase = self.phase(spindle);
        let mut command = read::<f64>(spindle, self.ops.spindle_fields.command_speed);
        let tap = &mut *tc.add(f.geometry).cast::<Tap>();
        let mut previous = tap.previous_spindle_pos;
        let movement = tap.advance(
            read(tc, f.progress), phase, read(self.planner.cast(), self.ops.planner_fields.spindle_offset),
            read(tc, f.pitch), &mut previous, &mut command,
        );
        tap.previous_spindle_pos = previous;
        write(spindle, self.ops.spindle_fields.command_speed, command);
        match movement {
            TapMove::Continue => {}
            TapMove::Retract(length) => {
                write(tc, f.target, length);
                write(tc, f.progress, 0.);
            }
            TapMove::Place(length) => {
                write(tc, f.target, length);
                write(tc, f.progress, 0.);
                write(tc, f.sync, NO_SYNC);
                write(tc, f.target_velocity, read::<f64>(tc, f.maximum_velocity));
            }
        }
    }

    unsafe fn overlap_progress(&self, next: Record) -> f64 {
        if next.is_null() { 0. } else { read(next, self.ops.fields.progress) }
    }

    unsafe fn set_sync_target(&self, tc: Record, next: Record, velocity: f64) {
        let f = &self.ops.fields;
        write(tc, f.target_velocity, velocity);
        if !next.is_null() && read::<i32>(next, f.sync) != NO_SYNC {
            write(next, f.target_velocity, velocity);
        }
    }

    pub(super) unsafe fn sync_velocity(&self, tc: Record, next: Record) {
        let spindle = (self.ops.selected_spindle)(self.planner);
        let speed = read(spindle, self.ops.spindle_fields.feedback_speed);
        let target = planner_spindle_velocity(speed, read(tc, self.ops.fields.pitch), self.overlap_progress(next));
        self.set_sync_target(tc, next, target);
    }

    pub(super) unsafe fn sync_position(&self, tc: Record, next: Record) {
        let f = &self.ops.fields;
        let p = &self.ops.planner_fields;
        let planner: Record = self.planner.cast();
        let spindle = (self.ops.selected_spindle)(self.planner);
        let phase = self.phase(spindle);
        let revolutions = if read::<i32>(tc, f.motion) == RIGID_TAP {
            (&*tc.add(f.geometry).cast::<Tap>()).tracking_phase(phase)
        } else {
            phase
        };
        let previous = read(planner, p.spindle_revs);
        write(planner, p.spindle_revs, revolutions);
        let target = planner_spindle_position(
            self.period, revolutions, previous, read(tc, f.pitch), read(tc, f.progress),
            self.overlap_progress(next), read(tc, f.velocity), read(tc, f.maximum_velocity),
            self.ops.fields.kinematics(tc).c.limit(), &mut *planner.add(p.spindle_offset).cast(),
            &mut *tc.add(f.sync_accel).cast(),
        );
        self.set_sync_target(tc, next, target);
    }
}
