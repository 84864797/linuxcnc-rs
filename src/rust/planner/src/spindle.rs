// SPDX-License-Identifier: GPL-2.0-only
//! Offline preprocessing before a trajectory tick. No hardware access.
use crate::geometry::{Line, Tap};
use crate::path::{root, Segment};

const START: i32 = 0;
const TAPPING: i32 = 1;
const REVERSING: i32 = 2;
const RETRACTION: i32 = 3;
const FINAL_REVERSAL: i32 = 4;
const FINAL_PLACEMENT: i32 = 5;

#[repr(C)]
#[derive(Default)]
pub struct Spindle {
    pub period: f64,
    pub pitch: f64,
    pub feedback: f64,
    pub measured_speed: f64,
    pub commanded_speed: f64,
    pub offset: f64,
    pub revs: f64,
    // Per-planner history, initialized on entry to each tap.
    pub previous: f64,
    pub direction: i32,
    pub sync_accel: i32,
}

impl Spindle {
    fn tap(&mut self, s: &mut Segment, tap: &mut Tap, pos: f64) {
        let c = &mut s.c;
        if tap.state == START {
            self.previous = pos;
            tap.state = TAPPING;
        }
        match tap.state {
            TAPPING if c.progress >= tap.reversal => {
                self.commanded_speed *= -tap.scale;
                tap.state = REVERSING;
            }
            REVERSING => {
                if pos < self.previous {
                    tap.spindle_revs = pos + self.offset;
                    tap.aux = Line::between(tap.xyz.point(c.progress), tap.xyz.start);
                    tap.reversal = tap.aux.length;
                    c.length = tap.reversal + 10. * self.pitch;
                    c.progress = 0.;
                    tap.state = RETRACTION;
                }
                self.previous = pos;
            }
            RETRACTION if c.progress >= tap.reversal => {
                self.commanded_speed *= -1. / tap.scale;
                tap.state = FINAL_REVERSAL;
            }
            FINAL_REVERSAL => {
                if pos > self.previous {
                    tap.aux = Line::between(tap.aux.point(c.progress), tap.xyz.start);
                    c.length = tap.aux.length;
                    c.progress = 0.;
                    s.sync = 0;
                    c.target = s.maximum;
                    tap.state = FINAL_PLACEMENT;
                }
                self.previous = pos;
            }
            _ => {}
        }
    }

    /// Supply a positive period and pitch for position tracking, and nonzero tap scale.
    pub fn update(
        &mut self,
        s: &mut Segment,
        next: Option<&mut Segment>,
        mut tap: Option<&mut Tap>,
    ) {
        let pos = if self.direction < 0 {
            -self.feedback
        } else {
            self.feedback
        };
        if let Some(t) = tap.as_deref_mut() {
            self.tap(s, t, pos);
        }
        let extra = next.as_ref().map_or(0., |n| n.c.progress);
        let c = &mut s.c;
        match s.sync {
            1 => c.target = self.measured_speed.max(-self.measured_speed) * self.pitch - extra,
            2 => {
                let old = self.revs;
                self.revs = match tap {
                    Some(t) if matches!(t.state, RETRACTION | FINAL_REVERSAL) => {
                        t.spindle_revs - pos
                    }
                    _ => pos,
                };
                if self.sync_accel != 0 {
                    let dt = self.period.max(1e-12) * self.sync_accel as f64;
                    self.sync_accel = self.sync_accel.saturating_add(1);
                    let target = self.revs / dt * self.pitch;
                    if c.velocity >= target {
                        self.offset = self.revs - c.progress / self.pitch;
                        self.sync_accel = 0;
                        c.target = target;
                    } else {
                        c.target = s.maximum;
                    }
                } else {
                    let error = (self.revs - self.offset) * self.pitch - c.progress - extra;
                    let correction = root(error.max(-error) * c.limit());
                    c.target = (self.revs - old) / self.period * self.pitch
                        + if error < 0. { -correction } else { correction };
                }
                if c.target < 0. {
                    c.target = 0.;
                }
            }
            _ => return,
        }
        if let Some(n) = next {
            if n.sync != 0 {
                n.c.target = c.target;
            }
        }
    }
}

/// # Safety
/// All non-null pointers must be distinct initialized, writable snapshots.
/// Only the following segment and tap geometry may be null.
#[no_mangle]
pub unsafe extern "C" fn planner_sync(
    sp: &mut Spindle,
    s: &mut Segment,
    next: *mut Segment,
    tap: *mut Tap,
) {
    sp.update(s, next.as_mut(), tap.as_mut());
}

#[test]
fn catch_up_and_track() {
    let mut sp = Spindle {
        period: 0.001,
        pitch: 0.5,
        feedback: 0.01,
        sync_accel: 1,
        ..Default::default()
    };
    let mut s = Segment {
        sync: 2,
        maximum: 20.,
        ..Default::default()
    };
    sp.update(&mut s, None, None);
    assert_eq!(s.c.target, 20.);
    s.c.velocity = 6.;
    sp.feedback = 0.02;
    sp.update(&mut s, None, None);
    assert_eq!(sp.sync_accel, 0);
    assert_eq!(sp.offset, 0.02);
    assert_eq!(s.c.target, 5.);
    sp.feedback = 0.;
    sp.update(&mut s, None, None);
    assert_eq!(s.c.target, 0.);
}
