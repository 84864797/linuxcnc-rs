// SPDX-License-Identifier: GPL-2.0-only
//! Speed and acceleration constraints for the live queue.
use super::{read, write, Cycle, CycleFields, Record, TANGENT, NO_SYNC};
use crate::geometry::{accel_vector, acos, dot, root, sin, Line9};
use crate::path::{parabolic_speeds, Feed, LookaheadView, Segment};
use crate::profile;

impl CycleFields {
    pub(super) unsafe fn kinematics(&self, tc: Record) -> Segment {
        let kind = read(tc, self.motion);
        let rotary = if kind == 1 {
            let line = &*tc.add(self.geometry).cast::<Line9>();
            line.xyz.zero != 0 && line.uvw.zero != 0
        } else {
            false
        };
        Segment {
            c: profile::Cycle {
                length: read(tc, self.target),
                target: read(tc, self.target_velocity),
                max_accel: read(tc, self.acceleration),
                ratio: read(tc, self.tangential_ratio),
                kink: read(tc, self.kink_accel_next),
                previous_kink: read(tc, self.kink_accel_prev),
                motion: kind,
                termination: read(tc, self.termination),
                blend_prev: read(tc, self.blend_prev),
                ..profile::Cycle::default()
            },
            maximum: read(tc, self.maximum_velocity),
            requested: read(tc, self.requested_velocity),
            finalized: read(tc, self.finalized),
            sync: read(tc, self.sync),
            rotary: rotary as i32,
            in_blend: read(tc, self.is_blending),
            tolerance: read(tc, self.tolerance),
            ..Segment::default()
        }
    }

    pub(super) unsafe fn programmed_speed(&self, tc: Record, scale: f64) -> f64 {
        let limit = read::<f64>(tc, self.maximum_velocity);
        if read::<i32>(tc, self.sync) == NO_SYNC {
            (read::<f64>(tc, self.requested_velocity) * scale).min(limit)
        } else {
            limit
        }
    }

    pub(super) unsafe fn lookahead_view(
        &self, tc: Record, kink_velocity: usize, scale: f64, limit: f64,
    ) -> LookaheadView {
        let segment = self.kinematics(tc);
        let finalized = segment.finalized != 0;
        LookaheadView {
            length: segment.c.length,
            progress: read(tc, self.progress),
            accel: segment.c.limit(),
            kink: read(tc, kink_velocity),
            target_limit: if finalized { 0. } else { segment.max_target(scale, limit) },
            maximum: tc.add(self.maximum_velocity).cast(),
            exit: tc.add(self.final_velocity).cast(),
            peak: tc.add(self.optimization_state).cast(),
            depth: tc.add(self.active_depth).cast(),
            termination: segment.c.termination,
            busy: read::<i32>(tc, self.splitting) != 0 || read::<i32>(tc, self.blending_next) != 0,
            at_speed: read(tc, self.at_speed),
            finalized,
        }
    }
}

pub(super) unsafe fn blend_speeds(
    fields: &CycleFields, records: [Record; 2], segments: [&Segment; 2], targets: [f64; 2],
) -> ([f64; 2], f64) {
    let [left, right] = records;
    let [first, second] = segments;
    let Some(from) = accel_vector(first, left.add(fields.geometry).cast(), false) else {
        return ([0.; 2], 0.);
    };
    let Some(to) = accel_vector(second, right.add(fields.geometry).cast(), true) else {
        return ([0.; 2], 0.);
    };
    let theta = acos(-dot(from, to).clamp(-1., 1.)) / 2.;
    let lengths = segments.map(|segment| segment.c.length);
    let accel = segments.map(|segment| segment.c.limit());
    let [first_limit, second_limit] = core::array::from_fn(|i| {
        let length = if segments[i].finalized != 0 { lengths[i] } else { lengths[i] / 2. };
        root(accel[i] * length).min(targets[i])
    });
    let speeds = parabolic_speeds(lengths, accel, [first_limit, second_limit], first.tolerance, theta);
    (speeds, sin(theta) * (speeds[0] + speeds[1]) / 2.)
}

impl Cycle<'_> {
    unsafe fn feed(&self) -> Feed {
        let p = &self.ops.planner_fields;
        let s = &self.ops.motion_fields;
        let planner = self.planner.cast();
        Feed {
            scale: read(self.status, s.net_feed_scale),
            maximum: self.max_feed_scale,
            limit: read(planner, p.velocity_limit),
            pausing: read(planner, p.pausing),
            aborting: read(planner, p.aborting),
        }
    }

    pub(super) unsafe fn feed_scale(&self, tc: Record) -> f64 {
        self.ops.fields.kinematics(tc).scale(self.feed())
    }

    pub(super) unsafe fn target_speed(&self, tc: Record) -> f64 {
        if tc.is_null() {
            return 0.;
        }
        self.ops.fields.kinematics(tc).speed(self.feed())
    }

    pub(super) unsafe fn exit_speed(&self, tc: Record, next: Record) -> f64 {
        let f = &self.ops.fields;
        if self.reverse != 0 || read::<i32>(tc, f.termination) != TANGENT
            || read::<i32>(self.status, self.ops.motion_fields.stepping) != 0
        {
            return 0.;
        }
        let limit = self.target_speed(tc).min(self.target_speed(next));
        read::<f64>(tc, f.final_velocity).min(limit)
    }

    pub(super) unsafe fn prepare_blend(&self, tc: Record, next: Record) {
        let f = &self.ops.fields;
        if next.is_null() {
            write(tc, f.blend_velocity, 0.);
            return;
        }
        let current = f.kinematics(tc);
        let following = f.kinematics(next);
        let feed = self.feed();
        let targets = [current.speed(feed), following.speed(feed)];
        let ([first, second], _) = blend_speeds(f, [tc, next], [&current, &following], targets);
        write(tc, f.blend_velocity, first);
        write(next, f.blend_velocity, second);
    }
}
