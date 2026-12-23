// SPDX-License-Identifier: GPL-2.0-only
//! Construct and select the transition for an adjoining pair of live queue records.
use super::{
    planner_publish_live, read, write, Circle9, EnqueueOps, Line9, Point, Queue, Record,
    Tap, CIRCULAR, LINEAR, PARABOLIC, RIGID_TAP, STOP,
};

use super::super::kinematics::blend_speeds;
use crate::blend::{planner_consume, Blend};
use crate::geometry::{acos, add, dot, norm2, root, scale, sin, sub, unit, Arc, Arc9, Circle, Fit, Line};
use crate::geometry::trim::{Junction, Pair, Trim};
use crate::io::Io;
use crate::queue::tcqPopBack;

mod seed;
use seed::BlendSeed;

const EXACT: i32 = 1;
const TANGENT: i32 = 3;
const SPHERICAL: i32 = 4;
const SHARP_CORNER: f64 = core::f64::consts::PI * (2. / 180.);

#[repr(C)]
pub struct BlendConfig {
    accel: Point,
    velocity: Point,
    pub(super) max_feed_scale: f64,
    kink_ratio: f64,
    pub(super) depth: i32,
    pub(super) enabled: i32,
    gap_cycles: i32,
}

enum Leg {
    Line(Line),
    Circle(Circle, Fit),
}

impl Leg {
    unsafe fn read(kind: i32, geometry: Record) -> Option<Self> {
        match kind {
            LINEAR => Some(Self::Line((*geometry.cast::<Line9>()).xyz)),
            CIRCULAR => {
                let circle = &*geometry.cast::<Circle9>();
                Some(Self::Circle(circle.xyz, circle.fit))
            }
            _ => None,
        }
    }

    fn normal(&self) -> Option<Point> {
        match self {
            Self::Line(_) => None,
            Self::Circle(circle, _) => Some(circle.normal),
        }
    }

    fn trim(&self, amount: f64, length: f64, keep_end: bool) -> Option<Self> {
        match self {
            Self::Line(line) => Some(Self::Line(line.resized(length - amount, keep_end)?)),
            Self::Circle(circle, _) => {
                let next = circle.resized(circle.angle - amount, keep_end)?;
                Some(Self::Circle(next, next.fit()?))
            }
        }
    }

    fn endpoint(&self, end: bool) -> Option<Point> {
        match self {
            Self::Line(line) => Some(line.point(if end { line.length } else { 0. })),
            Self::Circle(circle, _) => circle.at_angle(if end { circle.angle } else { 0. }),
        }
    }

    fn meets_arc(&self, arc: &Arc, at_arc_end: bool, limit: f64) -> bool {
        let Self::Circle(circle, _) = self else { return true };
        let Some(direction) = circle.tangent_at_end(!at_arc_end) else { return false };
        let Some(arc_tangent) = arc.direction(at_arc_end).and_then(unit) else { return false };
        let angle = unsafe { acos(dot(direction, arc_tangent).clamp(-1., 1.)) };
        angle <= limit
    }
}

fn parallel(first: Point, second: Point) -> bool {
    norm2(sub(first, second)) < 1e-12 || norm2(add(first, second)) < 1e-12
}


#[derive(Clone, Copy, PartialEq)]
#[repr(i32)]
enum Transition {
    None = -1,
    Parabolic = 0,
    Tangent = 1,
    Arc = 2,
}

unsafe fn tangent(kind: i32, geometry: Record, end: bool) -> Option<Point> {
    match kind {
        LINEAR => {
            let line = &*geometry.cast::<Line9>();
            (!line.has_aux_motion()).then_some(line.xyz.unit)
        }
        CIRCULAR => {
            let circle = &*geometry.cast::<Circle9>();
            if circle.has_aux_motion() {
                return None;
            }
            circle.xyz.tangent_at_end(end)
        }
        RIGID_TAP => {
            let unit = (&*geometry.cast::<Tap>()).xyz.unit;
            Some(if end { unit.map(|value| -value) } else { unit })
        }
        _ => None,
    }
}

impl EnqueueOps {
    unsafe fn set_termination(&self, left: Record, right: Record, term: i32) {
        write(left, self.record.termination, term);
        write(right, self.record.blend_prev, (term == PARABOLIC) as i32);
    }

    unsafe fn choose_transition(
        &self, planner: Record, left: Record, right: Record, arc: Record, max_feed_scale: f64,
    ) -> Transition {
        let f = self.record;
        if matches!(read::<i32>(left, f.termination), EXACT | STOP) {
            return Transition::None;
        }
        let left_segment = f.kinematics(left);
        let right_segment = f.kinematics(right);
        let limit = read(planner, self.planner.velocity_limit);
        let targets = [
            left_segment.max_target(max_feed_scale, limit),
            right_segment.max_target(max_feed_scale, limit),
        ];
        let (_, net) = blend_speeds(f, [left, right], [&left_segment, &right_segment], targets);
        let parabolic = net / 2.;
        let kink = read::<f64>(left, self.kink_velocity);
        let curvature = if arc.is_null() { 0. } else { read(arc, f.maximum_velocity) };
        let mut choice = Transition::Parabolic;
        let mut speed = parabolic;
        if kink > speed {
            choice = Transition::Tangent;
            speed = kink;
        }
        if curvature > speed {
            choice = Transition::Arc;
        }
        if choice != Transition::Tangent {
            write(left, self.kink_velocity, -1.);
            write(left, f.kink_accel_next, 0.);
            write(right, f.kink_accel_prev, 0.);
        }
        match choice {
            Transition::Parabolic => self.set_termination(left, right, PARABOLIC),
            Transition::Tangent => self.set_termination(left, right, TANGENT),
            _ => {}
        }
        choice
    }

    pub(super) unsafe fn blend_transition(
        &self, planner: Record, queue: *mut Queue, width: usize,
        left: Record, right: Record, arc: Record, config: &BlendConfig,
    ) {
        let f = self.record;
        let term = read::<i32>(left, f.termination);
        if config.depth < 2 || term == STOP ||
            read::<f64>(left, f.progress) > read::<f64>(left, f.target) / 2.
        {
            return;
        }
        let left_kind = read::<i32>(left, f.motion);
        let right_kind = read::<i32>(right, f.motion);
        let Some(from) = tangent(left_kind, left.add(f.geometry), true) else { return };
        let Some(to) = tangent(right_kind, right.add(f.geometry), false) else { return };

        let [x, y, z] = core::array::from_fn(|i| from[i] + to[i]);
        if x * x + y * y + z * z < SHARP_CORNER * SHARP_CORNER {
            self.set_termination(left, right, STOP);
            return;
        }
        let speed = f.programmed_speed(left, config.max_feed_scale)
            .min(f.programmed_speed(right, config.max_feed_scale));
        let period = read::<f64>(planner, self.cycle_time);
        let instantaneous = speed / period + read::<f64>(right, f.acceleration);
        let [x, y, z] = core::array::from_fn(|i| {
            let limit = config.accel[i];
            if limit != 0. {
                ((to[i] * instantaneous - from[i] * instantaneous) / limit).abs()
            } else {
                0.
            }
        });
        let mut scale = x.max(y).max(z);
        if left_kind == CIRCULAR || right_kind == CIRCULAR {
            scale /= 0.5;
        }
        let ratio = config.kink_ratio.min(0.7071).max(0.001);
        let (kink_speed, reduction) =
            if scale < ratio { (speed, scale) } else { (speed * ratio / scale, ratio) };
        write(left, self.kink_velocity, kink_speed);
        write(left, f.kink_accel_next, reduction.max(read(left, f.kink_accel_next)));
        write(right, f.kink_accel_prev, reduction.max(read(right, f.kink_accel_prev)));
        if scale < ratio {
            self.set_termination(left, right, TANGENT);
            return;
        }
        if term == PARABOLIC && read::<i32>(left, f.finalized) == 0 &&
            read::<i32>(right, f.finalized) == 0
        {
            if let Some(candidate) = self.build_arc(left, right, [from, to], config) {
                self.initialize_arc(planner, left, right, arc, &candidate);
                if self.choose_transition(planner, left, right, arc, config.max_feed_scale) == Transition::Arc {
                    if candidate.consume {
                        if tcqPopBack(queue) != 0 {
                            return;
                        }
                    } else {
                        self.apply_trim(left, candidate.left);
                    }
                    self.apply_trim(right, candidate.right);
                    self.set_termination(left, right, TANGENT);
                    planner_publish_live(planner, queue, arc, width, 0, self);
                    return;
                }
            }
        }
        self.choose_transition(planner, left, right, core::ptr::null_mut(), config.max_feed_scale);
    }

    unsafe fn build_arc(
        &self, left: Record, right: Record, tangents: [Point; 2], config: &BlendConfig,
    ) -> Option<BlendArc> {
        let f = self.record;
        let left_shape = Leg::read(read(left, f.motion), left.add(f.geometry))?;
        let right_shape = Leg::read(read(right, f.motion), right.add(f.geometry))?;
        let left_normal = left_shape.normal();
        let right_normal = right_shape.normal();
        let pair = match (left_normal, right_normal) {
            (None, None) => None,
            (None, Some(_)) => Some(Pair::LineArc),
            (Some(_), None) => Some(Pair::ArcLine),
            (Some(first), Some(second)) if parallel(first, second) => Some(Pair::ArcArc),
            _ => return None,
        };
        let BlendSeed { mut limits, mut junction, max_angle_left, max_angle_right } =
            self.blend_seed([left, right], [&left_shape, &right_shape], tangents, config)?;
        if left_normal.is_some_and(|axis| !parallel(junction.binormal, axis))
            || right_normal.is_some_and(|axis| !parallel(junction.binormal, axis))
            || !limits.compute()
        {
            return None;
        }
        let trim = if let Some(pair) = pair {
            junction.radius = limits.radius;
            junction.tolerance = limits.tolerance;
            let trim = junction.trim(pair)?;
            if left_normal.is_some() && trim.first > max_angle_left
                || right_normal.is_some() && trim.second > max_angle_right
            {
                return None;
            }
            trim
        } else {
            Trim {
                center: add(scale(junction.normal, limits.radius / sin(limits.theta)), junction.point),
                first: limits.trim,
                second: limits.trim,
            }
        };
        let left_length = read::<f64>(left, f.target);
        let right_length = read::<f64>(right, f.target);
        let cycle = read::<f64>(left, f.period);
        let mut lead = 0.;
        let consume = planner_consume(
            left_normal.is_none() as i32,
            (*left.add(self.segment_io).cast::<Io>()).pending as i32,
            read(left, f.blend_prev),
            read(left, f.at_speed),
            left_length, trim.first, limits.speed, cycle, config.gap_cycles, &mut lead,
        ) != 0;

        let (start, end, left_trim, right_trim) = match (&left_shape, &right_shape) {
            (Leg::Line(first), Leg::Line(second)) => {
                let start = add(scale(junction.first, -trim.first), junction.point);
                let end = add(scale(junction.second, trim.second), junction.point);
                (start, end, Leg::Line(Line::between(first.start, start)),
                    Leg::Line(Line::between(end, second.end)))
            }
            _ => {
                let left_trim = left_shape.trim(trim.first, left_length, false)?;
                let right_trim = right_shape.trim(trim.second, right_length, true)?;
                (left_trim.endpoint(true)?, right_trim.endpoint(false)?, left_trim, right_trim)
            }
        };
        let xyz = Arc::from_points(start, end, trim.center, tangents[0], junction.binormal, lead).ok()?;
        let speed_per_cycle = limits.speed / cycle;
        let max_angle = if speed_per_cycle > 0. {
            root(1. - 0.5 * 0.5) * 0.25 * limits.acceleration / speed_per_cycle
        } else {
            1e-6
        };
        if !left_trim.meets_arc(&xyz, false, max_angle) || !right_trim.meets_arc(&xyz, true, max_angle) {
            return None;
        }
        Some(BlendArc { xyz, left: left_trim, right: right_trim, limits, consume })
    }

    unsafe fn initialize_arc(
        &self, planner: Record, left: Record, right: Record, arc: Record, candidate: &BlendArc,
    ) {
        let f = self.record;
        let (abc, uvw) = match (&candidate.left, &candidate.right) {
            (Leg::Circle(_, _), Leg::Line(_)) => {
                let line = &*right.add(f.geometry).cast::<Line9>();
                (line.abc.start, line.uvw.start)
            }
            (Leg::Circle(_, _), _) => {
                let circle = &*left.add(f.geometry).cast::<Circle9>();
                (circle.abc.end, circle.uvw.end)
            }
            _ => {
                let line = &*left.add(f.geometry).cast::<Line9>();
                (line.abc.end, line.uvw.end)
            }
        };
        let length = candidate.xyz.length();
        let cycle = read::<f64>(planner, self.cycle_time);
        arc.add(f.geometry).cast::<Arc9>().write(Arc9 { xyz: candidate.xyz, abc, uvw });
        write(arc, f.motion, SPHERICAL);
        write(arc, f.canon, read::<i32>(left, f.canon));
        write(arc, f.enables, read::<u8>(left, f.enables));
        write(arc, f.indexer, -1i32);
        write(arc, f.period, cycle);
        write(arc, f.id, -1i32);
        write(arc, f.active_depth, 1i32);
        write(arc, f.termination, TANGENT);
        write(arc, f.sync, read::<i32>(planner, self.planner.sync));
        write(arc, f.pitch, read::<f64>(planner, self.pitch));
        write(arc, f.target, length);
        write(arc, self.nominal_length, length);
        write(arc, f.maximum_velocity, candidate.limits.speed);
        write(arc, f.requested_velocity, candidate.limits.requested);
        write(arc, f.acceleration, candidate.limits.acceleration);
        write(arc, self.kink_velocity, -1.);
        write(arc, f.tangential_ratio, 0.5);
        write(arc, f.tolerance, read::<f64>(planner, self.planner_tolerance));
        core::ptr::copy_nonoverlapping(left.add(f.tag), arc.add(f.tag), self.planner.tag_size);
        self.finalize(arc);
    }

    unsafe fn apply_trim(&self, record: Record, leg: Leg) {
        let f = self.record;
        let target = match leg {
            Leg::Line(line) => {
                (*record.add(f.geometry).cast::<Line9>()).xyz = line;
                line.length
            }
            Leg::Circle(circle, fit) => {
                let view = &mut *record.add(f.geometry).cast::<Circle9>();
                view.xyz = circle;
                view.fit = fit;
                view.length()
            }
        };
        write(record, f.target, target);
    }
}

struct BlendArc {
    xyz: Arc,
    left: Leg,
    right: Leg,
    limits: Blend,
    consume: bool,
}
