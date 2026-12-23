// SPDX-License-Identifier: GPL-2.0-only
//! Offline tpRunCycle state machine. The adapter owns queue storage and IO sinks.
use crate::geometry::{accel_vector, planner_pose, Tap};
use crate::io::Io;
use crate::path::{tick, Feed, Segment};
use crate::spindle::Spindle;
use core::ffi::c_void;

const INVALID: i32 = i32::MIN;
const WAIT: i32 = 4;
const STOPPED: i32 = 3;
const REVERSE_EMPTY: i32 = 6;
const RESET: i32 = 2;

pub(crate) const INDEX_SEEN: i32 = 1;

/// Poll the waits for the queue head. Report an acknowledged index separately
/// so the caller can initialize the spindle tracking state.
///
/// # Safety
/// Both references are distinct, initialized wait IDs owned by the planner.
#[no_mangle]
pub unsafe extern "C" fn planner_poll_spindle(
    waiting_speed: &mut i32,
    waiting_index: &mut i32,
    id: i32,
    ready: i32,
    index_enabled: i32,
) -> i32 {
    // A queue edit can invalidate the motion ID being waited on.
    if *waiting_speed != id {
        *waiting_speed = INVALID;
    }
    if *waiting_index != id {
        *waiting_index = INVALID;
    }
    if *waiting_speed != INVALID {
        if ready == 0 {
            return WAIT;
        }
        *waiting_speed = INVALID;
    }
    if *waiting_index != INVALID {
        if index_enabled != 0 {
            return WAIT;
        }
        *waiting_index = INVALID;
        return INDEX_SEEN;
    }
    0
}

/// An abort can discard the queue while waiting on the spindle or after
/// both the current and blending segments have stopped.
#[no_mangle]
pub extern "C" fn planner_abort_ready(
    waiting_index: i32, waiting_speed: i32, current_speed: f64, next_speed: f64,
) -> i32 {
    (waiting_index != INVALID || waiting_speed != INVALID ||
        (current_speed == 0. && next_speed == 0.)) as i32
}

#[no_mangle]
pub extern "C" fn planner_set_direction(
    reverse: &mut i32,
    dir: i32,
    velocity: f64,
    index: i32,
    speed: i32,
) -> i32 {
    if velocity >= 1e-8 || index != INVALID || speed != INVALID || !matches!(dir, 0 | 1) {
        return -1;
    }
    *reverse = dir;
    0
}
type Pose = [[f64; 3]; 3];

#[no_mangle]
pub extern "C" fn planner_check_layout(
    version: u32,
    r: usize,
    m: usize,
    s: usize,
    io: usize,
    arc: usize,
    queue: usize,
) -> i32 {
    use core::mem::size_of;
    if version == 2
        && r == size_of::<Runtime>()
        && m == size_of::<Meta>()
        && s == size_of::<Segment>()
        && io == size_of::<Io>()
        && arc == size_of::<crate::geometry::Arc>()
        && queue == size_of::<crate::queue::Queue>()
    {
        0
    } else {
        -1
    }
}

#[repr(C)]
pub struct Meta {
    id: i32,
    active: i32,
    indexer: i32,
    canon: i32,
    geometry: *mut c_void,
    io: *mut Io,
}
#[repr(C)]
pub struct Runtime {
    spindle: Spindle,
    feed: Feed,
    position: Pose,
    dtg: Pose,
    frequency: f64,
    velocity: f64,
    requested: f64,
    remaining: f64,
    waiting_speed: i32,
    waiting_index: i32,
    synced: i32,
    index_enable: i32,
    unlocked: i32,
    unlock_request: i32,
    spindle_count: i32,
    at_speed: [i32; 8],
    exec_id: i32,
    motion_type: i32,
    depth: i32,
    done: i32,
    queue_action: i32,
    tag_changed: i32,
    digital_count: i32,
    analog_count: i32,
    digital: extern "C" fn(i32, i32),
    analog: extern "C" fn(i32, f64),
    limits: crate::geometry::junction::Limits,
}

impl Runtime {
    fn reset(&mut self) {
        self.queue_action = RESET;
        self.done = 1;
        self.depth = 0;
        self.exec_id = 0;
        self.motion_type = 0;
        self.feed.aborting = 0;
        self.feed.pausing = 0;
    }
    fn activate(&mut self, s: &mut Segment, m: &mut Meta) -> i32 {
        let ready = self
            .at_speed
            .get(..self.spindle_count as usize)
            .map_or(false, |speeds| speeds.iter().all(|&v| v != 0));
        let wait = unsafe {
            planner_poll_spindle(&mut self.waiting_speed, &mut self.waiting_index,
                m.id, ready as i32, self.index_enable)
        };
        match wait {
            WAIT => return WAIT,
            INDEX_SEEN => {
                self.synced = 1;
                self.spindle.sync_accel = 1;
                self.spindle.revs = 0.;
                self.tag_changed = 1;
            }
            _ => {}
        }
        if m.active != 0 {
            return 0;
        }
        let c = &s.c;
        if c.reverse != 0 && (c.motion == 3 || s.sync != 0) {
            return REVERSE_EMPTY;
        }
        let length = if c.reverse != 0 {
            c.progress
        } else {
            c.length - c.progress
        };
        let time = 2. * length / (c.velocity + c.final_velocity.min(s.speed(self.feed)));
        if time < 1. / self.frequency.max(1e-12)
            && m.canon != 1
            && c.termination == 3
            && c.motion != 3
            && length != 0.
        {
            s.c.ramp = 1;
        }
        let index = s.sync == 2 && self.synced == 0;
        if (s.at_speed != 0 || index) && !ready {
            self.waiting_speed = m.id;
            return WAIT;
        }
        if m.indexer != -1 {
            self.unlock_request = 1;
            if self.unlocked == 0 {
                return WAIT;
            }
        }
        m.active = 1;
        self.motion_type = m.canon;
        s.c.blending = 0;
        s.c.final_decel = 0;
        if index {
            self.waiting_index = m.id;
            self.index_enable = 1;
            self.spindle.offset = 0.;
            return WAIT;
        }
        self.tag_changed = 1;
        0
    }
}

impl Runtime {
    fn complete(&mut self, s: &mut Segment, m: &mut Meta) {
        if self.waiting_speed == m.id {
            return;
        }
        if m.indexer != -1 {
            self.unlock_request = 0;
            if self.unlocked != 0 {
                return;
            }
        }
        if s.sync != 0 {
            self.spindle.offset += s.c.length / self.spindle.pitch;
        } else {
            self.spindle.offset = 0.;
        }
        m.active = 0;
        s.remove = 0;
        s.in_blend = 0;
        s.splitting = 0;
        s.c.period = self.spindle.period;
        s.c.velocity = 0.;
        s.end_speed = 0.;
        self.queue_action = if s.c.reverse != 0 { -1 } else { 1 };
    }
}

unsafe fn pose(s: &Segment, m: &Meta, which: i32) -> Option<Pose> {
    let mut p = [[0.; 3]; 3];
    let rc = planner_pose(
        s.c.motion,
        which,
        s.c.progress,
        s.c.length,
        m.geometry,
        &mut p,
    );
    if rc == 0 {
        Some(p)
    } else {
        None
    }
}

/// # Safety
/// Provide up to three initialized segments in execution order with corresponding
/// metadata, valid geometry and distinct writable IO snapshots. Callbacks must
/// be non-reentrant. The caller applies queue_action after copying results back.
#[no_mangle]
pub unsafe extern "C" fn planner_cycle(
    r: &mut Runtime,
    p: *mut Segment,
    meta: *mut Meta,
    n: usize,
) -> i32 {
    r.queue_action = 0;
    r.tag_changed = 0;
    r.unlock_request = -1;
    r.velocity = 0.;
    r.requested = 0.;
    if n == 0 {
        r.reset();
        r.synced = 0;
        r.remaining = 0.;
        r.dtg = [[0.; 3]; 3];
        return WAIT;
    }
    if n > 3 || p.is_null() || meta.is_null() {
        return -2;
    }
    let path = core::slice::from_raw_parts_mut(p, n);
    let info = core::slice::from_raw_parts_mut(meta, n);
    let (s, tail) = match path.split_first_mut() {
        Some(pair) => pair,
        None => return -2,
    };
    let (m, future) = match info.split_first_mut() {
        Some(pair) => pair,
        None => return -2,
    };
    if r.feed.aborting != 0
        && planner_abort_ready(r.waiting_index, r.waiting_speed, s.c.velocity,
            tail.first().map_or(0., |next| next.c.velocity)) != 0
    {
        r.reset();
        r.waiting_index = INVALID;
        r.waiting_speed = INVALID;
        return STOPPED;
    }
    let code = r.activate(s, m);
    if code != 0 {
        return code;
    }
    let tap = if s.c.motion == 3 {
        m.geometry.cast::<Tap>().as_mut()
    } else {
        None
    };
    r.spindle.update(s, tail.first_mut(), tap);
    if s.sync == 0 {
        r.synced = 0;
    }
    s.in_blend = 0;
    if let Some(next) = tail.first_mut() {
        next.in_blend = 0;
        if s.c.termination == 2 && s.splitting == 0 {
            let a = accel_vector(s, m.geometry, false);
            let b = future
                .first()
                .and_then(|other| accel_vector(next, other.geometry, true));
            if let (Some(a), Some(b)) = (a, b) {
                s.junction_dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
            } else {
                return -5;
            }
        }
    }
    let split = s.splitting != 0;
    // tick() prepares the following cycle and can overwrite the next period.
    let first_has_majority =
        s.c.termination == 3 && s.c.period > r.spindle.period - s.c.period;
    let skip = s.remove != 0;
    let mut before = [[[0.; 3]; 3]; 2];
    for ((seg, data), out) in path.iter().zip(info.iter()).zip(before.iter_mut()) {
        *out = match pose(seg, data, 0) {
            Some(v) => v,
            None => return -5,
        };
    }
    tick(path, r.spindle.period, r.feed);
    let cur = match path.first() {
        Some(cur) => cur,
        None => return -2,
    };
    let blend = !split && cur.c.blending != 0 && n > 1;
    let count = if skip {
        0
    } else if split || blend {
        2
    } else {
        1
    };
    for ((seg, data), old) in path.iter().zip(info.iter()).zip(before.iter()).take(count) {
        let after = match pose(seg, data, 0) {
            Some(v) => v,
            None => return -5,
        };
        for ((value, a), b) in r
            .position
            .iter_mut()
            .flatten()
            .zip(after.iter().flatten())
            .zip(old.iter().flatten())
        {
            *value += *a - *b;
        }
    }
    if !skip && (!split || n > 1) {
        let next = path.get(1);
        let use_next = match next {
            Some(_) if split => !first_has_majority,
            Some(t) if blend => cur.c.velocity <= t.c.velocity,
            _ => false,
        };
        let index = use_next as usize;
        let (active, data) = match (path.get(index), info.get(index)) {
            (Some(a), Some(b)) => (a, b),
            _ => return -2,
        };
        if !blend || use_next {
            (*data.io).emit(
                r.digital_count,
                r.analog_count,
                |i, v| (r.digital)(i, v),
                |i, v| (r.analog)(i, v),
            );
        }
        r.exec_id = data.id;
        r.motion_type = data.canon;
        r.depth = active.depth;
        r.remaining = active.c.length - active.c.progress;
        r.requested = active.requested;
        r.velocity = if blend {
            cur.c.velocity + next.map_or(0., |t| t.c.velocity)
        } else {
            active.c.velocity
        };
        r.dtg = match pose(active, data, 2) {
            Some(v) => v,
            None => return -5,
        };
        for (d, x) in r.dtg.iter_mut().flatten().zip(r.position.iter().flatten()) {
            *d -= *x;
        }
    }
    if cur.remove != 0 {
        if let (Some(s), Some(m)) = (path.first_mut(), info.first_mut()) {
            r.complete(s, m);
        }
    }
    0
}

#[test]
fn high_channels_do_not_alias_or_repeat() {
    let mask = (1u64 << 32) | (1u64 << 63);
    let mut io = Io {
        pending: 1,
        digital_mask: mask,
        analog_mask: mask,
        digital: [1; 64],
        analog: [2.5; 64],
    };
    io.digital[63] = -1;
    io.analog[32] = -3.;
    let mut digital = Vec::new();
    let mut analog = Vec::new();
    for _ in 0..2 {
        io.emit(
            64,
            64,
            |i, v| digital.push((i, v)),
            |i, v| analog.push((i, v)),
        );
    }
    assert_eq!(digital, [(32, 1), (63, 0)]);
    assert_eq!(analog, [(32, -3.), (63, 2.5)]);
}
