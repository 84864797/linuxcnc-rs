// SPDX-License-Identifier: GPL-2.0-only
//! LinuxCNC homing, ported from jmkasunich's homing.c.
//! All state belongs to the calling realtime module. No heap or locks.
#![no_std]
use core::slice;

// Published as joint.N.home-state. The numbers are part of the HAL interface.
const IDLE: i32 = 0;
const START: i32 = 1;
const UNLOCK: i32 = 2;
const UNLOCK_WAIT: i32 = 3;
const INITIAL_BACKOFF_START: i32 = 4;
const INITIAL_BACKOFF_WAIT: i32 = 5;
const INITIAL_SEARCH_START: i32 = 6;
const INITIAL_SEARCH_WAIT: i32 = 7;
const SET_COARSE_POSITION: i32 = 8;
const FINAL_BACKOFF_START: i32 = 9;
const FINAL_BACKOFF_WAIT: i32 = 10;
const RISE_SEARCH_START: i32 = 11;
const RISE_SEARCH_WAIT: i32 = 12;
const FALL_SEARCH_START: i32 = 13;
const FALL_SEARCH_WAIT: i32 = 14;
const SET_SWITCH_POSITION: i32 = 15;
const INDEX_ONLY_START: i32 = 16;
const INDEX_SEARCH_START: i32 = 17;
const INDEX_SEARCH_WAIT: i32 = 18;
const SET_INDEX_POSITION: i32 = 19;
const FINAL_MOVE_START: i32 = 20;
const FINAL_MOVE_WAIT: i32 = 21;
const LOCK: i32 = 22;
const LOCK_WAIT: i32 = 23;
const FINISHED: i32 = 24;
const ABORT: i32 = 25;
const IGNORE_LIMITS: i32 = 1;
const USE_INDEX: i32 = 2;
const SHARED: i32 = 4;
const UNLOCK_FIRST: i32 = 8;
const ABSOLUTE: i32 = 16;
const NO_REHOME: i32 = 32;
const NO_FINAL_MOVE: i32 = 64;
const NO_RESET: i32 = 128;

#[repr(C)]
#[derive(Default, Clone, Copy)]
pub struct Home {
    state: i32,
    homing: bool,
    homed: bool,
    switch: bool,
    index: bool,
    selected: bool,
    timer: i32,
    offset: f64,
    target: f64,
    final_vel: f64,
    search: f64,
    latch: f64,
    flags: i32,
    sequence: i32,
    volatile: bool,
    synchronized: bool,
}
#[repr(C)]
#[derive(Default, Clone, Copy)]
pub struct Joint {
    min: f64,
    max: f64,
    limit: f64,
    cmd: f64,
    fb: f64,
    motor: f64,
    backlash: f64,
    motor_offset: f64,
    goal: f64,
    position: f64,
    velocity: f64,
    enable: bool,
    moving: bool,
    at_limit: bool,
    active: bool,
    in_position: bool,
}
#[repr(C)]
#[derive(Default)]
pub struct Sequence {
    phase: i32,
    number: u32,
    active: bool,
    ready: bool,
}
#[repr(C)]
pub struct Ops {
    unlock: extern "C" fn(i32, i32),
    unlocked: extern "C" fn(i32) -> i32,
    error: extern "C" fn(i32, i32, i32),
}
impl Home {
    fn group(&self) -> u32 {
        self.sequence.unsigned_abs()
    }
    fn has(&self, flag: i32) -> bool {
        self.flags & flag != 0
    }
    fn settled(&mut self, j: &Joint, hz: f64) -> bool {
        if j.moving {
            self.timer = 0;
            return false;
        }
        if (self.timer as f64) < 0.100 * hz {
            self.timer = self.timer.saturating_add(1);
            return false;
        }
        self.timer = 0;
        true
    }
}
impl Joint {
    fn start(&mut self, velocity: f64) {
        let span = 2. * (self.max - self.min);
        self.goal = if velocity > 0. {
            self.cmd + span
        } else {
            self.cmd - span
        };
        self.velocity = if velocity.abs() < self.limit {
            velocity.abs()
        } else {
            self.limit
        };
        self.enable = true;
    }
    fn shift(&mut self, d: f64) {
        self.cmd += d;
        self.fb += d;
        self.position += d;
        self.motor_offset -= d;
    }
}

// The C adapter supplies equal-sized, disjoint arrays and serializes access.
#[no_mangle]
pub unsafe extern "C" fn home_sync_flags(ptr: *mut Home, count: usize) {
    let homes = slice::from_raw_parts_mut(ptr, count);
    for i in 0..count {
        let group = homes[i].group();
        homes[i].synchronized = homes.iter().any(|h| h.sequence < 0 && h.group() == group);
    }
}

const REST: i32 = 0;
const ALL: i32 = 1;
const ONE: i32 = 2;
const GROUP: i32 = 3;
const BEGIN: i32 = 4;
const WAIT: i32 = 5;

#[no_mangle]
pub unsafe extern "C" fn home_request(
    seq: &mut Sequence,
    ptr: *mut Home,
    n: usize,
    index: i32,
    cancel: bool,
) {
    let homes = slice::from_raw_parts_mut(ptr, n);
    if index == -1 && !cancel {
        if let Some(first) = homes.first_mut() {
            first.homed = false;
        }
        if !seq.active {
            seq.phase = ALL;
        }
        return;
    }
    let Some(h) = homes.get_mut(index as usize) else {
        return;
    };
    if cancel {
        if h.homing || h.selected {
            h.state = ABORT;
        }
        return;
    }
    h.state = START;
    seq.phase = ONE;
    if h.sequence < 0 {
        let group = h.group();
        seq.phase = GROUP;
        for other in homes {
            if other.group() == group {
                other.state = START;
            }
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn home_unset(
    ptr: *mut Home,
    joints: *const Joint,
    n: usize,
    normal: usize,
    index: i32,
    disabled: bool,
    ops: &Ops,
) {
    let homes = slice::from_raw_parts_mut(ptr, n);
    let js = slice::from_raw_parts(joints, n);
    if index >= n as i32 || index < -2 {
        (ops.error)(11, index, n as i32 - 1);
        return;
    }
    // Validate every affected joint before changing any homed bit.
    for (i, (h, j)) in homes.iter().zip(js).enumerate() {
        if index >= 0 && index != i as i32 {
            continue;
        }
        let error = if i >= normal && !disabled {
            12
        } else if j.active && h.homing {
            13
        } else if j.active && !j.in_position {
            14
        } else if index >= 0 && !j.active {
            15
        } else {
            continue;
        };
        (ops.error)(error, i as i32, 0);
        return;
    }
    for (i, (h, j)) in homes.iter_mut().zip(js).enumerate() {
        if j.active && (index == i as i32 || index == -1 || (index == -2 && h.volatile)) {
            h.homed = false;
        }
    }
}

impl Sequence {
    fn advance(&mut self, homes: &mut [Home], joints: &mut [Joint], ops: &Ops) {
        match self.phase {
            REST => {
                self.number = 0;
                return;
            }
            WAIT => {
                if !homes
                    .iter()
                    .any(|h| h.selected && h.group() == self.number && h.state != IDLE)
                {
                    self.number = self.number.wrapping_add(1);
                    self.phase = BEGIN;
                }
                return;
            }
            ONE | GROUP | ALL => {
                self.number = 0;
                let mut seen = false;
                for (i, h) in homes.iter_mut().enumerate() {
                    h.selected = if self.phase == ALL {
                        h.sequence <= 100
                    } else {
                        h.state == START
                    };
                    if h.selected && self.phase != ALL {
                        if seen && self.phase == GROUP && self.number != h.group() {
                            (ops.error)(16, i as i32, h.sequence);
                        }
                        self.number = h.group();
                        seen = true;
                    }
                }
                for i in 0..homes.len() {
                    let h = &mut homes[i];
                    if !h.selected || (h.has(NO_REHOME) && h.homed) {
                        continue;
                    }
                    h.homed = false;
                    let seq = h.sequence;
                    if seq < 0 {
                        for peer in homes.iter_mut() {
                            if peer.sequence as u32 == seq.unsigned_abs() {
                                peer.sequence = seq;
                            }
                        }
                    }
                }
                if homes
                    .iter()
                    .any(|h| h.selected && !matches!(h.state, IDLE | START))
                {
                    self.phase = REST;
                    return;
                }
                self.active = true;
            }
            BEGIN => {}
            _ => {
                (ops.error)(17, 0, self.phase);
                self.phase = REST;
                self.active = false;
                return;
            }
        }
        let mut started = false;
        for (h, j) in homes.iter_mut().zip(joints) {
            if h.selected && h.group() == self.number {
                j.enable = false;
                h.state = START;
                started = true;
            }
        }
        if started || self.number == 0 {
            self.phase = WAIT
        } else {
            self.phase = REST;
            self.active = false
        }
    }

    fn barrier(&mut self, h: &Home, others: &[Home]) -> bool {
        if h.sequence >= 0 || self.ready || h.group() != self.number {
            return true;
        }
        self.ready = others.iter().all(|p| {
            !p.selected || p.group() != self.number || p.has(ABSOLUTE) || p.state == h.state
        });
        self.ready
    }
}

impl Home {
    fn check_move(&mut self, j: &mut Joint, ops: &Ops, id: i32) {
        if j.at_limit && !self.has(IGNORE_LIMITS) {
            (ops.error)(1, id, self.state);
        } else if !j.moving {
            j.enable = false;
            (ops.error)(2, id, self.state);
        } else {
            return;
        }
        self.state = ABORT;
    }

    fn tick(
        &mut self,
        id: i32,
        j: &mut Joint,
        hz: f64,
        seq: &mut Sequence,
        others: &[Home],
        ops: &Ops,
    ) {
        // Immediate transitions run in this servo period. Every move or wait yields.
        loop {
            match self.state {
                IDLE => return,
                START => {
                    if self.has(SHARED) && self.switch {
                        (ops.error)(3, id, self.state);
                        self.state = IDLE;
                        return;
                    }
                    if self.has(NO_REHOME) && self.homed {
                        self.state = IDLE;
                        return;
                    }
                    self.homing = true;
                    self.homed = false;
                    j.enable = false;
                    seq.ready = false;
                    self.timer = 0;
                    if self.has(ABSOLUTE) {
                        self.flags &= !SHARED;
                        self.state = SET_SWITCH_POSITION;
                    } else if self.has(UNLOCK_FIRST) {
                        self.state = UNLOCK;
                        return;
                    } else {
                        self.state = UNLOCK_WAIT;
                    }
                }
                UNLOCK => {
                    (ops.unlock)(id, 1);
                    self.state = UNLOCK_WAIT;
                    return;
                }
                UNLOCK_WAIT => {
                    if self.has(UNLOCK_FIRST) && (ops.unlocked)(id) == 0 {
                        return;
                    }
                    self.state = match (self.search == 0., self.latch == 0.) {
                        (true, true) => SET_SWITCH_POSITION,
                        (true, false) if self.has(USE_INDEX) => INDEX_ONLY_START,
                        (false, false) => INITIAL_SEARCH_START,
                        _ => {
                            (ops.error)(if self.search == 0. { 4 } else { 5 }, id, self.state);
                            IDLE
                        }
                    };
                }
                INITIAL_BACKOFF_START
                | INITIAL_SEARCH_START
                | FINAL_BACKOFF_START
                | RISE_SEARCH_START
                | FALL_SEARCH_START
                | INDEX_ONLY_START => {
                    if !self.settled(j, hz) {
                        return;
                    }
                    let velocity = match self.state {
                        INITIAL_SEARCH_START if self.switch => {
                            self.state = INITIAL_BACKOFF_START;
                            continue;
                        }
                        INITIAL_SEARCH_START => self.search,
                        INITIAL_BACKOFF_START => -self.search,
                        FINAL_BACKOFF_START if self.switch => -self.search,
                        RISE_SEARCH_START if !self.switch => self.latch,
                        FALL_SEARCH_START if self.switch => self.latch,
                        INDEX_ONLY_START => {
                            j.shift(self.offset - j.fb);
                            self.index = true;
                            j.start(self.latch);
                            self.state = INDEX_SEARCH_WAIT;
                            return;
                        }
                        _ => {
                            let reason = match self.state {
                                FINAL_BACKOFF_START => 6,
                                RISE_SEARCH_START => 7,
                                _ => 8,
                            };
                            (ops.error)(reason, id, self.state);
                            self.state = IDLE;
                            return;
                        }
                    };
                    j.start(velocity);
                    self.state += 1; // Each *_START above is followed by its *_WAIT pin value.
                    return;
                }
                INITIAL_BACKOFF_WAIT | INITIAL_SEARCH_WAIT | FINAL_BACKOFF_WAIT
                | RISE_SEARCH_WAIT | FALL_SEARCH_WAIT | INDEX_SEARCH_WAIT => {
                    let reached = match self.state {
                        INITIAL_SEARCH_WAIT | RISE_SEARCH_WAIT => self.switch,
                        INDEX_SEARCH_WAIT => !self.index,
                        _ => !self.switch,
                    };
                    if !reached {
                        self.check_move(j, ops, id);
                        if self.state == ABORT {
                            continue;
                        }
                        return;
                    }
                    if matches!(self.state, RISE_SEARCH_WAIT | FALL_SEARCH_WAIT)
                        && self.has(USE_INDEX)
                    {
                        self.state = INDEX_SEARCH_START;
                        continue;
                    }
                    j.enable = false;
                    self.state = match self.state {
                        INITIAL_BACKOFF_WAIT => INITIAL_SEARCH_START,
                        INITIAL_SEARCH_WAIT => SET_COARSE_POSITION,
                        FINAL_BACKOFF_WAIT => RISE_SEARCH_START,
                        INDEX_SEARCH_WAIT => SET_INDEX_POSITION,
                        _ => SET_SWITCH_POSITION,
                    };
                }
                SET_COARSE_POSITION => {
                    j.shift(self.offset - j.fb);
                    self.state = if self.search * self.latch > 0. {
                        FINAL_BACKOFF_START
                    } else {
                        FALL_SEARCH_START
                    };
                }
                SET_SWITCH_POSITION => {
                    j.shift(if self.has(ABSOLUTE) {
                        self.offset
                    } else {
                        self.offset - j.fb
                    });
                    self.state = if self.has(ABSOLUTE) && self.has(NO_FINAL_MOVE) {
                        FINISHED
                    } else {
                        FINAL_MOVE_START
                    };
                }
                INDEX_SEARCH_START => {
                    self.index = true;
                    self.state = INDEX_SEARCH_WAIT;
                    self.check_move(j, ops, id);
                }
                SET_INDEX_POSITION => {
                    j.motor_offset = -self.offset;
                    j.fb = j.motor - (j.backlash + j.motor_offset);
                    j.cmd = j.fb;
                    j.position = j.fb;
                    if self.has(NO_RESET) {
                        j.shift(self.offset - j.fb);
                    }
                    self.state = FINAL_MOVE_START;
                }
                FINAL_MOVE_START => {
                    // Unlike search moves, the legacy final move starts as soon as stopped.
                    self.timer = 0;
                    if j.moving || !seq.barrier(self, others) {
                        return;
                    }
                    j.goal = self.target;
                    j.velocity = if self.final_vel > 0. && self.final_vel < j.limit {
                        self.final_vel
                    } else {
                        j.limit
                    };
                    j.enable = true;
                    self.state = FINAL_MOVE_WAIT;
                    return;
                }
                FINAL_MOVE_WAIT => {
                    if !seq.barrier(self, others) {
                        return;
                    }
                    if !j.moving {
                        j.enable = false;
                        self.state = LOCK;
                    } else if j.at_limit && !self.has(IGNORE_LIMITS) {
                        (ops.error)(9, id, self.state);
                        self.state = ABORT;
                    } else {
                        return;
                    }
                }
                LOCK => {
                    self.state = LOCK_WAIT;
                    if self.has(UNLOCK_FIRST) {
                        (ops.unlock)(id, 0);
                        return;
                    }
                }
                LOCK_WAIT => {
                    if self.has(UNLOCK_FIRST) && (ops.unlocked)(id) != 0 {
                        return;
                    }
                    self.state = FINISHED;
                }
                FINISHED | ABORT => {
                    self.homing = false;
                    self.homed = self.state == FINISHED;
                    self.selected = false;
                    if !self.homed {
                        j.enable = false;
                        self.index = false;
                    } else if !self.has(ABSOLUTE) {
                        j.position = self.target;
                    }
                    self.state = IDLE;
                    return;
                }
                _ => {
                    (ops.error)(10, id, self.state);
                    self.state = ABORT;
                }
            }
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn home_advance(
    seq: &mut Sequence,
    ptr: *mut Home,
    joints: *mut Joint,
    n: usize,
    ops: &Ops,
) {
    seq.advance(
        slice::from_raw_parts_mut(ptr, n),
        slice::from_raw_parts_mut(joints, n),
        ops,
    )
}
#[no_mangle]
pub unsafe extern "C" fn home_step(
    seq: &mut Sequence,
    ptr: *mut Home,
    j: &mut Joint,
    n: usize,
    id: usize,
    hz: f64,
    ops: &Ops,
) -> bool {
    let homes = slice::from_raw_parts_mut(ptr, n);
    let Some(mut h) = homes.get(id).copied() else {
        return false;
    };
    let running = h.state != IDLE;
    h.tick(id as i32, j, hz, seq, homes, ops);
    *ptr.add(id) = h;
    running
}

#[no_mangle]
pub unsafe extern "C" fn home_cycle(
    seq: &mut Sequence,
    ptr: *mut Home,
    joints: *mut Joint,
    n: usize,
    hz: f64,
    ops: &Ops,
) -> bool {
    let homes = slice::from_raw_parts_mut(ptr, n);
    let js = slice::from_raw_parts_mut(joints, n);
    let all =
        |homes: &[Home], js: &[Joint]| homes.iter().zip(js).all(|(h, j)| !j.active || h.homed);
    let before = all(homes, js);
    seq.advance(homes, js, ops);
    let mut running = false;
    for (i, j) in js.iter_mut().enumerate() {
        if !j.active {
            continue;
        }
        let Some(mut h) = homes.get(i).copied() else {
            break;
        };
        if !h.selected {
            continue;
        }
        running |= h.state != IDLE;
        h.tick(i as i32, j, hz, seq, homes, ops);
        if let Some(slot) = homes.get_mut(i) {
            *slot = h;
        }
    }
    if running || seq.phase == REST {
        seq.active = running;
    }
    let complete = !before && all(homes, js);
    if complete {
        seq.active = false;
    }
    complete
}

#[no_mangle]
pub extern "C" fn home_layout(
    home: usize,
    offset: usize,
    sequence: usize,
    joint: usize,
    group: usize,
    ops: usize,
) -> bool {
    use core::mem::{offset_of, size_of};
    home == size_of::<Home>()
        && offset == offset_of!(Home, offset)
        && sequence == offset_of!(Home, sequence)
        && joint == size_of::<Joint>()
        && group == size_of::<Sequence>()
        && ops == size_of::<Ops>()
}

#[cfg(test)]
mod tests {
    use super::*;
    extern "C" fn unlock(_: i32, _: i32) {}
    extern "C" fn unlocked(_: i32) -> i32 {
        1
    }
    extern "C" fn error(_: i32, _: i32, _: i32) {}
    const OPS: Ops = Ops {
        unlock,
        unlocked,
        error,
    };

    #[test]
    fn synchronized_groups_do_not_depend_on_joint_order() {
        for sequence in [[1, -1, 2], [-1, 1, 2]] {
            let mut homes = sequence.map(|sequence| Home {
                sequence,
                ..Home::default()
            });
            unsafe {
                home_sync_flags(homes.as_mut_ptr(), 3);
            }
            assert_eq!(homes.map(|h| h.synchronized), [true, true, false]);
        }
    }

    #[test]
    fn unhome_is_atomic_and_respects_volatile_and_extra_joints() {
        let mut homes = [Home {
            homed: true,
            ..Home::default()
        }; 2];
        homes[0].volatile = true;
        let mut joints = [Joint {
            active: true,
            in_position: true,
            ..Joint::default()
        }; 2];
        let mut unset = |index, disabled, js: &[Joint; 2]| {
            unsafe {
                home_unset(homes.as_mut_ptr(), js.as_ptr(), 2, 1, index, disabled, &OPS);
            }
            homes.map(|h| h.homed)
        };
        assert_eq!(unset(2, true, &joints), [true, true]);
        assert_eq!(unset(-1, false, &joints), [true, true]);
        joints[1].in_position = false;
        assert_eq!(unset(-1, true, &joints), [true, true]);
        joints[1].in_position = true;
        assert_eq!(unset(-2, true, &joints), [false, true]);
        assert_eq!(unset(-1, true, &joints), [false, false]);
    }

    #[test]
    fn cancel_index_search_disarms_motion() {
        let mut h = Home {
            selected: true,
            state: INDEX_SEARCH_WAIT,
            homing: true,
            index: true,
            ..Home::default()
        };
        let mut joint = Joint {
            enable: true,
            moving: true,
            active: true,
            ..Joint::default()
        };
        let mut seq = Sequence::default();
        unsafe {
            home_request(&mut seq, &mut h, 1, 0, true);
            assert!(!home_cycle(&mut seq, &mut h, &mut joint, 1, 1000., &OPS));
        }
        assert_eq!(h.state, IDLE);
        assert!(!joint.enable && !h.index && !h.homed && !h.homing);
    }
}
