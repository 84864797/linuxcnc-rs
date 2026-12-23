// SPDX-License-Identifier: GPL-2.0-only
//! Backward lookahead and offline segment handoff from emc/tp/tp.c.
use crate::profile::Cycle;
use crate::queue::{planner_item, tcqLen, Queue};
extern "C" {
    fn sqrt(x: f64) -> f64;
    fn acos(x: f64) -> f64;
    fn cos(x: f64) -> f64;
    fn sin(x: f64) -> f64;
}
pub(crate) fn root(v: f64) -> f64 {
    if v > 0. {
        unsafe { sqrt(v) }
    } else {
        0.
    }
}
const TANGENT: i32 = 3;
const PARABOLIC: i32 = 2;

pub(crate) fn parabolic_speeds(
    lengths: [f64; 2],
    accel: [f64; 2],
    reachable: [f64; 2],
    tolerance: f64,
    theta: f64,
) -> [f64; 2] {
    let [a, b] = accel;
    let [u, v] = reachable;
    let time = (lengths[0] / u)
        .min(lengths[1] / v)
        .min((u / a).max(v / b));
    let mut speeds = [u.min(time * a), v.min(time * b)];
    if tolerance > 0. {
        let cosine = unsafe { cos(theta) };
        if cosine > unsafe { cos(core::f64::consts::FRAC_PI_2 - 1e-3) } {
            let cap = 2. * root(a * tolerance / cosine);
            speeds = speeds.map(|speed| speed.min(cap));
        }
    }
    speeds
}

/// # Safety
/// Each non-null output must be writable and disjoint from the other outputs.
/// The two segment speed outputs are required.
#[no_mangle]
pub unsafe extern "C" fn planner_parabolic_speeds(
    length: f64,
    next_length: f64,
    accel: f64,
    next_accel: f64,
    reachable: f64,
    next_reachable: f64,
    tolerance: f64,
    theta: f64,
    this_out: *mut f64,
    next_out: *mut f64,
    net_out: *mut f64,
) {
    let [u, v] = parabolic_speeds(
        [length, next_length],
        [accel, next_accel],
        [reachable, next_reachable],
        tolerance,
        theta,
    );
    this_out.write(u);
    next_out.write(v);
    if !net_out.is_null() {
        net_out.write(unsafe { sin(theta) } * (u + v) / 2.);
    }
}

#[no_mangle]
pub extern "C" fn planner_parabolic_target(
    start: f64,
    current: f64,
    blend_speed: f64,
    next_blend_speed: f64,
) -> f64 {
    let fraction = ((start - current) / start.max(1e-8)).min(1.).max(0.);
    fraction * next_blend_speed * (start / blend_speed)
}

pub(crate) enum SegmentEnd {
    Continue,
    Endpoint,
    Split { duration: f64, exit: f64 },
}

pub(crate) fn end_of_segment(
    period: f64,
    dx: f64,
    velocity: f64,
    mut exit: f64,
    accel_limit: f64,
    stop_only: bool,
) -> SegmentEnd {
    const POS_EPS: f64 = 1e-12;
    const TIME_EPS: f64 = 1e-12;
    const VEL_EPS: f64 = 1e-8;
    if dx <= POS_EPS {
        return SegmentEnd::Endpoint;
    }
    if stop_only {
        return SegmentEnd::Continue;
    }

    let avg = (velocity + exit) / 2.;
    let mut dt = TIME_EPS / 2.;
    if avg > VEL_EPS {
        dt = dt.max(dx / avg);
    } else if dx > avg * period {
        return SegmentEnd::Continue;
    }
    let requested = (exit - velocity) / dt;
    if requested > accel_limit || requested < -accel_limit {
        let a = if requested > accel_limit { accel_limit } else { -accel_limit };
        let ratio = velocity / a;
        let d = ratio * ratio + 2. / a * dx;
        if d < 0. {
            return SegmentEnd::Continue;
        }
        dt = if d < TIME_EPS * TIME_EPS {
            -ratio
        } else if a > 0. {
            -ratio + root(d)
        } else {
            -ratio - root(d)
        };
        exit = velocity + dt * a;
    }
    if dt < TIME_EPS {
        SegmentEnd::Split { duration: 0., exit }
    } else if dt < period {
        SegmentEnd::Split { duration: dt, exit }
    } else {
        SegmentEnd::Continue
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct Feed {
    pub scale: f64,
    pub maximum: f64,
    pub limit: f64,
    pub pausing: i32,
    pub aborting: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Segment {
    pub c: Cycle,
    pub maximum: f64,
    pub requested: f64,
    pub kink_speed: f64,
    pub end_speed: f64,
    pub finalized: i32,
    pub at_speed: i32,
    pub sync: i32,
    pub rotary: i32,
    pub in_blend: i32,
    pub peak: i32,
    pub depth: i32,
    pub splitting: i32,
    pub remove: i32,
    pub tolerance: f64,
    pub blend_speed: f64,
    /// Dot product of this end and the next start acceleration unit vectors.
    pub junction_dot: f64,
}

impl Segment {
    pub(crate) fn scale(&self, feed: Feed) -> f64 {
        if feed.aborting != 0 || (feed.pausing != 0 && matches!(self.sync, 0 | 1)) {
            0.
        } else if self.sync == 2 {
            1.
        } else if self.in_blend != 0 {
            feed.scale.min(1.)
        } else {
            feed.scale
        }
    }
    pub(crate) fn speed(&self, feed: Feed) -> f64 {
        let raw = if self.sync == 0 {
            self.requested
        } else {
            self.c.target
        };
        (raw * self.scale(feed)).min(self.max_target(feed.maximum, feed.limit))
    }
    fn reachable(&self, feed: Feed) -> f64 {
        let len = if self.finalized != 0 {
            self.c.length
        } else {
            self.c.length / 2.
        };
        root(self.c.limit() * len).min(self.speed(feed))
    }
    pub(crate) fn blend_limits(&mut self, next: &mut Self, feed: Feed) {
        let theta = unsafe { acos(-self.junction_dot.clamp(-1., 1.)) / 2. };
        [self.blend_speed, next.blend_speed] = parabolic_speeds(
            [self.c.length, next.c.length],
            [self.c.limit(), next.c.limit()],
            [self.reachable(feed), next.reachable(feed)],
            self.tolerance,
            theta,
        );
    }
    fn overlap(&mut self, next: &mut Self, period: f64, feed: Feed) {
        self.blend_limits(next, feed);
        let c = &mut self.c;
        if c.final_decel != 0 && c.velocity < self.blend_speed && c.motion != 3 {
            c.blending = 1;
        }
        if c.blending == 0 {
            return;
        }
        // tpUpdateBlend temporarily replaces target_vel. Ordinary feeds still
        // use reqvel, while synchronized moves consume that temporary value.
        let saved = next.c.target;
        if next.scale(feed) > 1e-8 && self.blend_speed > 0. {
            next.c.target =
                planner_parabolic_target(c.blend_start, c.velocity, self.blend_speed, next.blend_speed);
            next.in_blend = 1;
        } else {
            next.c.target = 0.;
        }
        next.update(period, 0., feed);
        next.c.target = saved;
    }
    pub(crate) fn max_target(&self, scale: f64, limit: f64) -> f64 {
        let mut v = self.maximum;
        if self.sync == 0 {
            let factor = if self.in_blend != 0 {
                scale.min(1.)
            } else {
                scale
            };
            v = v.min(self.requested * factor);
        }
        if self.rotary == 0 && self.sync != 2 {
            v = v.min(limit);
        }
        v
    }

    // A split is scheduled on the current tick and consumed on the next tick.
    fn check_end(&mut self, period: f64) {
        let c = &mut self.c;
        c.period = period;
        let reverse = c.reverse != 0;
        let exact = c.termination <= 1;
        let endpoint = if reverse { 0. } else { c.length };
        match end_of_segment(period, c.remaining(), c.velocity, c.exit_speed(), c.limit(),
                             exact || reverse) {
            SegmentEnd::Continue => {}
            SegmentEnd::Endpoint => {
                c.progress = endpoint;
                if !reverse {
                    self.splitting = 1;
                    c.period = 0.;
                    self.end_speed = c.velocity;
                }
                if exact || reverse {
                    self.remove = 1;
                }
            }
            SegmentEnd::Split { duration, exit } => {
                if duration == 0. {
                    c.progress = endpoint;
                }
                self.splitting = 1;
                c.period = duration;
                self.end_speed = exit;
            }
        }
    }
    fn update(&mut self, period: f64, next: f64, feed: Feed) {
        let saved = self.c.target;
        self.c.target = self.speed(feed);
        self.c.next_target = next;
        self.c.step();
        self.check_end(period);
        self.c.target = saved;
    }
}

/// Advance segment distances in execution order. The caller owns IO and pose accumulation.
pub fn tick(path: &mut [Segment], period: f64, feed: Feed) -> bool {
    let (current, rest) = match path.split_first_mut() {
        Some(v) => v,
        None => return false,
    };
    if current.remove != 0 {
        return true;
    }
    if current.splitting != 0 {
        current.c.progress = if current.c.reverse != 0 {
            0.
        } else {
            current.c.length
        };
        current.remove = 1;
        if let Some((next, tail)) = rest.split_first_mut() {
            if current.c.termination == TANGENT {
                next.c.period = period - current.c.period;
                next.c.velocity = current.end_speed;
            }
            next.update(period, tail.first().map_or(0., |s| s.speed(feed)), feed);
        }
    } else {
        current.c.period = period;
        current.update(period, rest.first().map_or(0., |s| s.speed(feed)), feed);
        if current.c.termination == PARABOLIC {
            if let Some(next) = rest.first_mut() {
                current.overlap(next, period, feed);
            }
        }
    }
    current.remove != 0
}

fn tail_entry_speed(cap: f64, length: f64, accel: f64, target_limit: f64) -> f64 {
    cap.min(root(accel * length).min(target_limit))
}

fn finalized_entry_speed(
    cap: f64,
    length: f64,
    accel: f64,
    exit: f64,
    maximum: f64,
    period: f64,
) -> (f64, f64, bool) {
    let reachable = root(exit * exit + 2. * accel * length);
    let bound = cap.min(maximum);
    let peak = reachable >= bound;
    let entry = if peak { bound } else { reachable };
    let sampled_maximum = maximum.min(length / (period * 1.02));
    (entry, sampled_maximum, peak)
}

fn lookahead_velocity(
    period: f64,
    length: f64,
    accel: f64,
    exit: f64,
    previous_maximum: f64,
    previous_kink: f64,
    maximum: f64,
    tail_target_limit: f64,
    finalized: bool,
) -> (f64, f64, bool) {
    let cap = if previous_kink >= 0. {
        previous_maximum.min(previous_kink)
    } else {
        previous_maximum
    };
    if !finalized {
        return (tail_entry_speed(cap, length, accel, tail_target_limit), maximum, false);
    }
    finalized_entry_speed(cap, length, accel, exit, maximum, period)
}

#[derive(Default)]
#[repr(C)]
pub struct Lookahead {
    peaks: i32,
    gap: i32,
}

enum LookaheadAction {
    Stop,
    Skip,
    Update,
}

impl Lookahead {
    fn action(&mut self, term: i32, progress: f64, length: f64, busy: bool) -> LookaheadAction {
        if term != TANGENT {
            if self.gap != 0 {
                return LookaheadAction::Stop;
            }
            self.gap = 1;
            return LookaheadAction::Skip;
        }
        if progress / length >= 0.25 || busy {
            return LookaheadAction::Stop;
        }
        LookaheadAction::Update
    }

    fn update_depth(&mut self, x: i32, peak: i32, depth: &mut i32) -> bool {
        *depth = x - 2 - self.peaks;
        self.peaks += (peak == 1) as i32;
        self.peaks <= 4
    }
}

#[no_mangle]
pub extern "C" fn planner_optimize_pair(
    state: &mut Lookahead,
    prev: &mut Segment,
    current: &mut Segment,
    period: f64,
    scale: f64,
    limit: f64,
    x: i32,
) -> i32 {
    match state.action(prev.c.termination, prev.c.progress, prev.c.length,
                       prev.splitting != 0 || prev.c.blending != 0) {
        LookaheadAction::Stop => return 0,
        LookaheadAction::Skip => return 1,
        LookaheadAction::Update => {}
    }
    if current.at_speed != 0 {
        current.c.final_velocity = 0.;
    }
    let (entry, maximum, peak) = lookahead_velocity(
        period, current.c.length, current.c.limit(), current.c.final_velocity,
        prev.maximum, prev.kink_speed, current.maximum, current.max_target(scale, limit),
        current.finalized != 0,
    );
    if peak {
        prev.peak = 1;
    }
    prev.c.final_velocity = entry;
    current.maximum = maximum;
    if current.finalized == 0 {
        current.c.final_velocity = 0.;
    }
    state.update_depth(x, current.peak, &mut current.depth) as i32
}

/// The parts of a live TC_STRUCT used by lookahead.
pub(crate) struct LookaheadView {
    pub length: f64,
    pub progress: f64,
    pub accel: f64,
    pub kink: f64,
    pub target_limit: f64,
    pub maximum: *mut f64,
    pub exit: *mut f64,
    pub peak: *mut i32,
    pub depth: *mut i32,
    pub termination: i32,
    pub busy: bool,
    pub at_speed: i32,
    pub finalized: bool,
}

/// Queue ownership must be exclusive. The record size must match its storage,
/// and each view's pointers must refer to fields in the supplied record.
pub(crate) unsafe fn optimize_queue(
    queue: *const Queue,
    width: usize,
    period: f64,
    depth: i32,
    mut view: impl FnMut(*mut u8) -> LookaheadView,
) {
    let len = tcqLen(queue);
    if len < 2 {
        return;
    }
    let mut state = Lookahead::default();
    for x in 1..=depth.saturating_add(1).min(len - 1) {
        let index = len - x;
        let previous = planner_item(queue, index - 1, width);
        let current = planner_item(queue, index, width);
        if previous.is_null() || current.is_null() {
            break;
        }
        let prev = view(previous);
        match state.action(prev.termination, prev.progress, prev.length, prev.busy) {
            LookaheadAction::Stop => break,
            LookaheadAction::Skip => continue,
            LookaheadAction::Update => {}
        }
        let cur = view(current);
        if cur.at_speed != 0 || !cur.finalized {
            *cur.exit = 0.;
        }
        let (entry, maximum, peak) = lookahead_velocity(
            period, cur.length, cur.accel, *cur.exit, *prev.maximum, prev.kink,
            *cur.maximum, cur.target_limit, cur.finalized,
        );
        *prev.exit = entry;
        *cur.maximum = maximum;
        if peak {
            *prev.peak = 1;
        }
        if !state.update_depth(x, *cur.peak, &mut *cur.depth) {
            break;
        }
    }
}

pub fn optimize(path: &mut [Segment], period: f64, scale: f64, limit: f64, depth: i32) {
    let mut state = Lookahead::default();
    let mut tail = path;
    for x in 1..=depth.saturating_add(1) {
        let (current, earlier) = match tail.split_last_mut() {
            Some(v) => v,
            None => break,
        };
        tail = earlier;
        let prev = match tail.last_mut() {
            Some(v) => v,
            None => break,
        };
        if planner_optimize_pair(&mut state, prev, current, period, scale, limit, x) == 0 {
            break;
        }
    }
}

/// # Safety
/// p must point to n initialized, exclusively owned segment snapshots.
#[no_mangle]
pub unsafe extern "C" fn planner_optimize(
    p: *mut Segment,
    n: usize,
    dt: f64,
    scale: f64,
    limit: f64,
    depth: i32,
) {
    if n > 0 {
        optimize(
            core::slice::from_raw_parts_mut(p, n),
            dt,
            scale,
            limit,
            depth,
        )
    }
}
/// # Safety
/// p must point to n initialized, exclusively owned segment snapshots.
#[no_mangle]
pub unsafe extern "C" fn planner_tick(p: *mut Segment, n: usize, dt: f64, feed: Feed) -> i32 {
    if n == 0 {
        return 0;
    }
    tick(core::slice::from_raw_parts_mut(p, n), dt, feed) as i32
}

#[test]
fn lookahead_and_split() {
    let mut s = Segment::default();
    s.c = Cycle {
        period: 0.001,
        length: 0.0105,
        target: 1.,
        max_accel: 1000.,
        termination: TANGENT,
        ..Cycle::default()
    };
    s.kink_speed = -1.;
    s.maximum = 1.;
    s.requested = 1.;
    s.finalized = 1;
    let mut path = [s, s];
    path[1].c.termination = 0;
    optimize(&mut path, 0.001, 1., 1., 10);
    assert_eq!(path[0].c.final_velocity, 1.);
    for _ in 0..30 {
        if tick(
            &mut path,
            0.001,
            Feed {
                scale: 1.,
                maximum: 1.,
                limit: 1.,
                pausing: 0,
                aborting: 0,
            },
        ) {
            break;
        }
    }
    assert_eq!(path[0].remove, 1);
    assert_eq!(path[0].c.progress, path[0].c.length);
    assert!(path[1].c.velocity > 0.);
    assert!(path[1].c.progress <= 0.001);
}
