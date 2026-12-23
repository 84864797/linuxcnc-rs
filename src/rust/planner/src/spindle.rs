// SPDX-License-Identifier: GPL-2.0-only
//! Spindle synchronization and rigid tap preprocessing. No direct HAL access.
use crate::geometry::{Line, Tap};
use crate::path::{root, Segment};

const START: i32 = 0;
const TAPPING: i32 = 1;
const REVERSING: i32 = 2;
const RETRACTION: i32 = 3;
const FINAL_REVERSAL: i32 = 4;
const FINAL_PLACEMENT: i32 = 5;

/// Return the next rigid tap phase from the current travel and encoder sample.
#[no_mangle]
pub extern "C" fn planner_rigid_tap_state(
    state: i32, progress: f64, reversal: f64, pos: f64, previous: f64,
) -> i32 {
    match state {
        START | TAPPING if progress >= reversal => REVERSING,
        START => TAPPING,
        REVERSING if pos < previous => RETRACTION,
        RETRACTION if progress >= reversal => FINAL_REVERSAL,
        FINAL_REVERSAL if pos > previous => FINAL_PLACEMENT,
        _ => state,
    }
}

/// Spindle speed is measured in revolutions per second and pitch in units per revolution.
#[no_mangle]
pub extern "C" fn planner_spindle_velocity(speed: f64, pitch: f64, overlap_progress: f64) -> f64 {
    speed.abs() * pitch - overlap_progress
}

/// Compute the position-synchronized feed from the measured spindle phase.
/// # Safety
/// Offset and catch-up count refer to distinct initialized planner state.
#[no_mangle]
pub unsafe extern "C" fn planner_spindle_position(
    period: f64,
    revs: f64,
    previous_revs: f64,
    pitch: f64,
    progress: f64,
    overlap_progress: f64,
    velocity: f64,
    max_velocity: f64,
    accel_limit: f64,
    offset: &mut f64,
    catch_up: &mut i32,
) -> f64 {
    let target = if *catch_up != 0 {
        let dt = period.max(1e-12) * *catch_up as f64;
        *catch_up = catch_up.saturating_add(1);
        let commanded = revs / dt * pitch;
        if velocity >= commanded {
            *offset = revs - progress / pitch;
            *catch_up = 0;
            commanded
        } else {
            max_velocity
        }
    } else {
        let error = (revs - *offset) * pitch - progress - overlap_progress;
        let correction = root(error.abs() * accel_limit);
        (revs - previous_revs) / period * pitch
            + if error < 0. { -correction } else { correction }
    };
    if target < 0. { 0. } else { target }
}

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

pub(crate) enum TapMove {
    Continue,
    Retract(f64),
    Place(f64),
}

pub(crate) fn signed_phase(feedback: f64, direction: i32) -> f64 {
    if direction < 0 { -feedback } else { feedback }
}

impl Tap {
    pub(crate) fn advance(
        &mut self, progress: f64, pos: f64, offset: f64, pitch: f64,
        previous: &mut f64, command: &mut f64,
    ) -> TapMove {
        let next = planner_rigid_tap_state(self.state, progress, self.reversal, pos, *previous);
        if matches!(self.state, START | REVERSING | FINAL_REVERSAL) {
            *previous = pos;
        }
        if next == self.state {
            return TapMove::Continue;
        }
        self.state = next;
        match next {
            REVERSING => {
                *command *= -self.scale;
                TapMove::Continue
            }
            RETRACTION => {
                self.spindle_revs = pos + offset;
                self.aux = Line::between(self.xyz.point(progress), self.xyz.start);
                self.reversal = self.aux.length;
                TapMove::Retract(self.reversal + 10. * pitch)
            }
            FINAL_REVERSAL => {
                *command *= -1. / self.scale;
                TapMove::Continue
            }
            FINAL_PLACEMENT => {
                self.aux = Line::between(self.aux.point(progress), self.xyz.start);
                TapMove::Place(self.aux.length)
            }
            _ => TapMove::Continue,
        }
    }

    pub(crate) fn tracking_phase(&self, pos: f64) -> f64 {
        if matches!(self.state, RETRACTION | FINAL_REVERSAL) { self.spindle_revs - pos } else { pos }
    }
}

impl Spindle {
    /// Supply a positive period and pitch for position tracking, and nonzero tap scale.
    pub fn update(
        &mut self,
        s: &mut Segment,
        next: Option<&mut Segment>,
        mut tap: Option<&mut Tap>,
    ) {
        let pos = signed_phase(self.feedback, self.direction);
        if let Some(t) = tap.as_deref_mut() {
            match t.advance(s.c.progress, pos, self.offset, self.pitch, &mut self.previous, &mut self.commanded_speed) {
                TapMove::Continue => {}
                TapMove::Retract(length) => {
                    s.c.length = length;
                    s.c.progress = 0.;
                }
                TapMove::Place(length) => {
                    s.c.length = length;
                    s.c.progress = 0.;
                    s.sync = 0;
                    s.c.target = s.maximum;
                }
            }
        }
        let extra = next.as_ref().map_or(0., |n| n.c.progress);
        let c = &mut s.c;
        match s.sync {
            1 => c.target = planner_spindle_velocity(self.measured_speed, self.pitch, extra),
            2 => {
                let old = self.revs;
                self.revs = tap.map_or(pos, |t| t.tracking_phase(pos));
                c.target = unsafe {
                    planner_spindle_position(
                        self.period,
                        self.revs,
                        old,
                        self.pitch,
                        c.progress,
                        extra,
                        c.velocity,
                        s.maximum,
                        c.limit(),
                        &mut self.offset,
                        &mut self.sync_accel,
                    )
                };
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
