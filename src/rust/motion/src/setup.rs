// SPDX-License-Identifier: GPL-2.0-only
//! USPACE startup, interpolation timing, and joint mode synchronization.
use crate::{cubicSetInterpolationRate, cubicSetSegmentTime, joint::JointFields, SimpleTp};
use core::ffi::c_long;

#[repr(C)]
pub struct Periods {
    base: c_long,
    servo: c_long,
    trajectory: c_long,
}

#[no_mangle]
pub extern "C" fn motion_periods(p: &mut Periods) -> i32 {
    if p.base == 0 {
        p.base = p.servo;
    }
    if p.trajectory == 0 {
        p.trajectory = p.servo;
    }
    if p.base <= 0 || p.trajectory <= 0 || p.servo < p.base {
        return -1;
    }
    let ratio = ((p.servo as f64 * 1e-9) / (p.base as f64 * 1e-9) + 0.5) as c_long;
    let Some(period) = p.base.checked_mul(ratio) else {
        return -1;
    };
    if ratio > i32::MAX as c_long {
        return -1;
    }
    p.servo = period;
    ratio as i32
}

#[no_mangle]
pub extern "C" fn motion_io_count(
    request: i32,
    named: bool,
    inputs: i32,
    outputs: i32,
    default: i32,
    maximum: i32,
    misc: bool,
) -> i32 {
    let unspecified = if misc { -1 } else { 0 };
    let count = if named {
        if request != unspecified {
            return -2;
        }
        inputs.max(outputs)
    } else if request == unspecified || (misc && request < 0) {
        default
    } else {
        request
    };
    if count < (!misc) as i32 || count > maximum {
        -1
    } else {
        count
    }
}

#[no_mangle]
pub extern "C" fn motion_config_changed(
    head: &mut u8,
    tail: u8,
    config: &mut i32,
    status: &mut i32,
) {
    if *head == tail {
        *config = config.wrapping_add(1);
        *status = *config;
        *head = head.wrapping_add(1);
    }
}

// The C module owns the joint array. Field offsets come from the same build.
#[no_mangle]
pub unsafe extern "C" fn motion_interpolation(
    joints: *mut u8,
    count: usize,
    fields: &JointFields,
    traj: f64,
    servo: f64,
    update_segment: bool,
) -> i32 {
    let rate = if servo > 0. && traj > 0. {
        ((traj / servo + 0.5) as i32).max(1)
    } else {
        1
    };
    for i in 0..count {
        let cubic = joints.add(i * fields.width + fields.cubic).cast();
        cubicSetInterpolationRate(cubic, rate);
        if update_segment {
            cubicSetSegmentTime(cubic, servo);
        }
    }
    rate
}

#[no_mangle]
pub unsafe extern "C" fn motion_jog_active(
    joints: *const u8,
    count: usize,
    f: &JointFields,
) -> bool {
    (0..count).any(|i| {
        let joint = joints.add(i * f.width);
        joint.add(f.keyboard_jog).cast::<i32>().read() != 0
            || joint.add(f.wheel_jog).cast::<i32>().read() != 0
    })
}
#[no_mangle]
pub unsafe extern "C" fn motion_stop_joints(
    joints: *mut u8,
    count: usize,
    f: &JointFields,
    clear_jog: bool,
    immediate: bool,
) {
    for i in 0..count {
        let j = joints.add(i * f.width);
        let tp = &mut *j.add(f.free_planner).cast::<SimpleTp>();
        tp.enable = 0;
        if clear_jog {
            j.add(f.keyboard_jog).cast::<i32>().write(0);
            j.add(f.wheel_jog).cast::<i32>().write(0);
        }
        if immediate {
            tp.curr_vel = 0.;
        }
    }
}
#[no_mangle]
pub unsafe extern "C" fn motion_start_teleop(
    joints: *mut u8,
    count: usize,
    f: &JointFields,
    identity: bool,
    homed: bool,
    teleop: &mut i32,
    coord: &mut i32,
) -> bool {
    if !identity && !homed {
        return false;
    }
    motion_stop_joints(joints, count, f, false, false);
    *teleop = 1;
    *coord = 0;
    true
}

#[test]
fn period_rounding_and_rejection() {
    let mut p = Periods {
        base: 10000,
        servo: 1004000,
        trajectory: 0,
    };
    assert_eq!(motion_periods(&mut p), 100);
    assert_eq!((p.servo, p.trajectory), (1000000, 1004000));
    p.servo = 9000;
    assert_eq!(motion_periods(&mut p), -1);
    p.base = 0;
    p.servo = 0;
    assert_eq!(motion_periods(&mut p), -1);
}
#[test]
fn io_names_and_count_are_exclusive() {
    assert_eq!(motion_io_count(0, true, 3, 4, 1, 64, false), 4);
    assert_eq!(motion_io_count(1, true, 3, 4, 1, 64, false), -2);
    assert_eq!(motion_io_count(-1, false, 0, 0, 0, 64, true), 0);
    assert_eq!(motion_io_count(65, false, 0, 0, 1, 64, false), -1);
}
#[test]
fn config_published_once_until_acknowledged() {
    let (mut head, mut version, mut status) = (255, 4, 0);
    motion_config_changed(&mut head, 255, &mut version, &mut status);
    motion_config_changed(&mut head, 255, &mut version, &mut status);
    assert_eq!((head, version, status), (0, 5, 5));
}

// HAL allocation and RTAPI ownership stay in the C adapter. Run each stage
// only after its dependencies are initialized, and report the failed stage.
#[repr(C)]
pub struct Startup {
    pins: extern "C" fn() -> i32,
    buffers: extern "C" fn() -> i32,
    interfaces: extern "C" fn() -> i32,
    planner: extern "C" fn() -> i32,
    threads: extern "C" fn() -> i32,
    homing: extern "C" fn() -> i32,
    ready: extern "C" fn() -> i32,
}

#[no_mangle]
pub extern "C" fn motion_startup(
    joints: i32,
    extra: i32,
    both: bool,
    spindles: i32,
    ops: &Startup,
) -> i32 {
    if !(1..=16).contains(&joints) {
        return 1;
    }
    if !(0..=joints).contains(&extra) {
        return 2;
    }
    if extra != 0 && !both {
        return 3;
    }
    if !(0..=8).contains(&spindles) {
        return 4;
    }
    for (index, stage) in [
        ops.pins,
        ops.buffers,
        ops.interfaces,
        ops.planner,
        ops.threads,
        ops.homing,
        ops.ready,
    ]
    .into_iter()
    .enumerate()
    {
        if stage() != 0 {
            return 5 + index as i32;
        }
    }
    0
}

#[test]
fn startup_stops_before_publishing_failed_modules() {
    use core::sync::atomic::{AtomicUsize, Ordering};
    static CALLS: AtomicUsize = AtomicUsize::new(0);
    extern "C" fn stage() -> i32 {
        CALLS.fetch_add(1, Ordering::Relaxed);
        0
    }
    extern "C" fn fail() -> i32 {
        -1
    }
    let mut ops = Startup {
        pins: stage,
        buffers: stage,
        interfaces: stage,
        planner: fail,
        threads: stage,
        homing: stage,
        ready: stage,
    };
    assert_eq!(motion_startup(0, 0, true, 1, &ops), 1);
    assert_eq!(motion_startup(3, 4, true, 1, &ops), 2);
    assert_eq!(motion_startup(3, 1, false, 1, &ops), 3);
    assert_eq!(motion_startup(3, 0, true, 9, &ops), 4);
    assert_eq!(motion_startup(3, 0, false, 1, &ops), 8);
    assert_eq!(CALLS.load(Ordering::Relaxed), 3);
    ops.planner = stage;
    assert_eq!(motion_startup(3, 0, false, 1, &ops), 0);
    assert_eq!(CALLS.load(Ordering::Relaxed), 10);
}
