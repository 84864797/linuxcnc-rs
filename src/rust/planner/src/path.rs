// SPDX-License-Identifier: GPL-2.0-only
//! Backward lookahead and offline segment handoff from emc/tp/tp.c.
use crate::profile::Cycle;
extern "C" {
    fn sqrt(x: f64) -> f64;
    fn acos(x: f64) -> f64;
    fn cos(x: f64) -> f64;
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
    fn scale(&self, feed: Feed) -> f64 {
        if feed.aborting != 0 || (feed.pausing != 0 && self.sync != 2) {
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
        let a = self.c.limit();
        let b = next.c.limit();
        let u = self.reachable(feed);
        let v = next.reachable(feed);
        let time = (self.c.length / u)
            .min(next.c.length / v)
            .min((u / a).max(v / b));
        self.blend_speed = u.min(time * a);
        next.blend_speed = v.min(time * b);
        if self.tolerance > 0. {
            let cosine = unsafe { cos(acos(-self.junction_dot.clamp(-1., 1.)) / 2.) };
            if cosine > unsafe { cos(core::f64::consts::FRAC_PI_2 - 1e-3) } {
                let cap = 2. * root(a * self.tolerance / cosine);
                self.blend_speed = self.blend_speed.min(cap);
                next.blend_speed = next.blend_speed.min(cap);
            }
        }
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
            let fraction = ((c.blend_start - c.velocity) / c.blend_start.max(1e-8)).clamp(0., 1.);
            next.c.target = fraction * next.blend_speed * (c.blend_start / self.blend_speed);
            next.in_blend = 1;
        } else {
            next.c.target = 0.;
        }
        next.update(period, 0., feed);
        next.c.target = saved;
    }
    fn max_target(&self, scale: f64, limit: f64) -> f64 {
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
        let dx = if c.reverse != 0 {
            c.progress
        } else {
            c.length - c.progress
        };
        if dx <= 1e-12 {
            c.progress = if c.reverse != 0 { 0. } else { c.length };
            if c.reverse == 0 {
                self.splitting = 1;
                c.period = 0.;
                self.end_speed = c.velocity;
            }
            if c.termination <= 1 || c.reverse != 0 {
                self.remove = 1;
            }
            return;
        }
        if c.reverse != 0 || c.termination <= 1 {
            return;
        }
        let mut exit = c.exit_speed();
        let avg = (c.velocity + exit) / 2.;
        let mut dt = 5e-13_f64;
        if avg > 1e-8 {
            dt = dt.max(dx / avg);
        } else if dx > avg * period {
            return;
        }
        let requested = (exit - c.velocity) / dt;
        let max = c.limit();
        if requested > max || requested < -max {
            let a = if requested > max { max } else { -max };
            let ratio = c.velocity / a;
            let d = ratio * ratio + 2. / a * dx;
            if d < 0. {
                return;
            }
            dt = if d < 1e-12 * 1e-12 {
                -ratio
            } else if a > 0. {
                -ratio + root(d)
            } else {
                -ratio - root(d)
            };
            exit = c.velocity + dt * a;
        }
        if dt < 1e-12 {
            c.progress = c.length;
            dt = 0.;
        } else if !(dt < period) {
            return;
        }
        self.splitting = 1;
        c.period = dt;
        self.end_speed = exit;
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

#[derive(Default)]
#[repr(C)]
pub struct Lookahead {
    peaks: i32,
    gap: i32,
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
    if prev.c.termination != TANGENT {
        if state.gap != 0 {
            return 0;
        }
        state.gap = 1;
        return 1;
    }
    if prev.c.progress / prev.c.length >= 0.25 || prev.splitting != 0 || prev.c.blending != 0 {
        return 0;
    }
    if current.at_speed != 0 {
        current.c.final_velocity = 0.;
    }
    let cap = if prev.kink_speed >= 0. {
        prev.maximum.min(prev.kink_speed)
    } else {
        prev.maximum
    };
    let a = current.c.limit();
    if current.finalized == 0 {
        prev.c.final_velocity =
            cap.min(root(a * current.c.length).min(current.max_target(scale, limit)));
        current.c.final_velocity = 0.;
    } else {
        let exit = current.c.final_velocity;
        let reachable = root(exit * exit + 2. * a * current.c.length);
        let bound = cap.min(current.maximum);
        if reachable >= bound {
            prev.peak = 1;
        }
        prev.c.final_velocity = reachable.min(bound);
        current.maximum = current.maximum.min(current.c.length / (period * 1.02));
    }
    current.depth = x - 2 - state.peaks;
    if current.peak == 1 {
        state.peaks += 1;
    }
    (state.peaks <= 4) as i32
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
