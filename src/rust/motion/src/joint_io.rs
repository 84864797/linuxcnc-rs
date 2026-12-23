// SPDX-License-Identifier: GPL-2.0-only
//! Joint feedback and screw/backlash compensation from emc/motion/control.c.
const FOLLOWING_ERROR: u16 = 0x0040;
const COMPENSATION_ENTRIES: usize = 256;

#[repr(C)]
pub struct JointIoFields {
    motor_feedback: usize,
    feedback: usize,
    position: usize,
    velocity: usize,
    flags: usize,
    motor_offset: usize,
    error: usize,
    error_peak: usize,
    error_limit: usize,
    minimum_error: usize,
    maximum_error: usize,
    velocity_limit: usize,
    acceleration_limit: usize,
    backlash: usize,
    correction: usize,
    filtered: usize,
    filter_velocity: usize,
}

#[repr(C)]
struct CompEntry {
    nominal: f64,
    forward_trim: f32,
    reverse_trim: f32,
    forward_slope: f32,
    reverse_slope: f32,
}

#[repr(C)]
pub struct Compensation {
    entries: i32,
    entry: *mut CompEntry,
    table: [CompEntry; COMPENSATION_ENTRIES + 2],
}

unsafe fn value(joint: *const u8, offset: usize) -> f64 {
    joint.add(offset).cast::<f64>().read()
}

unsafe fn store(joint: *mut u8, offset: usize, value: f64) {
    joint.add(offset).cast::<f64>().write(value);
}

/// # Safety
/// The joint must be initialized, exclusively writable and match the supplied offsets.
#[no_mangle]
pub unsafe extern "C" fn motion_joint_feedback(
    joint: *mut u8, motor: f64, index_seen: i32, homed_extra_joint: i32, f: &JointIoFields,
) {
    let command = value(joint, f.position);
    let feedback = if index_seen != 0 {
        command
    } else {
        motor - (value(joint, f.filtered) + value(joint, f.motor_offset))
    };
    let error = if homed_extra_joint != 0 { 0. } else { command - feedback };
    store(joint, f.motor_feedback, motor);
    store(joint, f.feedback, feedback);
    store(joint, f.error, error);
    let magnitude = error.abs();
    if magnitude > value(joint, f.error_peak) {
        store(joint, f.error_peak, magnitude);
    }
    let maximum_velocity = value(joint, f.velocity_limit);
    let mut limit = if maximum_velocity > 0. {
        value(joint, f.maximum_error) * value(joint, f.velocity).abs() / maximum_velocity
    } else {
        0.
    };
    let minimum = value(joint, f.minimum_error);
    if limit < minimum {
        limit = minimum;
    }
    store(joint, f.error_limit, limit);
    let flags = &mut *joint.add(f.flags).cast::<u16>();
    if magnitude > limit {
        *flags |= FOLLOWING_ERROR;
    } else {
        *flags &= !FOLLOWING_ERROR;
    }
}

#[repr(C)]
pub struct JointStatus {
    flags: u16,
    homed: bool,
    homing: bool,
    position: f64,
    feedback: f64,
    velocity: f64,
    acceleration: f64,
    error: f64,
    error_peak: f64,
    backlash: f64,
    maximum: f64,
    minimum: f64,
    minimum_error: f64,
    maximum_error: f64,
}

/// # Safety
/// The joint pointer must match the supplied layouts.
#[no_mangle]
pub unsafe extern "C" fn motion_publish_joint(
    joint: *const u8, status: &mut JointStatus, homed: bool, homing: bool,
    fields: &crate::joint::JointFields, io: &JointIoFields,
) {
    *status = JointStatus {
        flags: joint.add(fields.flags).cast::<u16>().read(),
        homed,
        homing,
        position: value(joint, fields.position),
        feedback: value(joint, fields.feedback),
        velocity: value(joint, fields.velocity),
        acceleration: value(joint, fields.acceleration),
        error: value(joint, io.error),
        error_peak: value(joint, io.error_peak),
        backlash: value(joint, io.backlash),
        maximum: value(joint, fields.maximum),
        minimum: value(joint, fields.minimum),
        minimum_error: value(joint, io.minimum_error),
        maximum_error: value(joint, io.maximum_error),
    };
}

impl Compensation {
    fn append(&mut self, nominal: f64, forward: f64, reverse: f64) -> i32 {
        let count = self.entries as usize;
        if count >= COMPENSATION_ENTRIES {
            return 1;
        }
        // Keep the sentinels ordered and reject values that cannot be stored.
        let forward = forward as f32;
        let reverse = reverse as f32;
        if !nominal.is_finite() || nominal >= f64::MAX
            || !forward.is_finite() || !reverse.is_finite()
        {
            return 2;
        }
        let base = self.table.as_mut_ptr();
        // The entry cursor may point at either table element.
        unsafe {
            let previous = base.add(count);
            if nominal <= (*previous).nominal {
                return 2;
            }
            if (*previous).nominal != -f64::MAX {
                let span = nominal - (*previous).nominal;
                let forward_slope = (f64::from(forward - (*previous).forward_trim) / span) as f32;
                let reverse_slope = (f64::from(reverse - (*previous).reverse_trim) / span) as f32;
                if !forward_slope.is_finite() || !reverse_slope.is_finite() {
                    return 2;
                }
                (*previous).forward_slope = forward_slope;
                (*previous).reverse_slope = reverse_slope;
            } else {
                (*previous).forward_trim = forward;
                (*previous).reverse_trim = reverse;
            }
            let next = base.add(count + 1);
            (*next).nominal = nominal;
            (*next).forward_trim = forward;
            (*next).reverse_trim = reverse;
        }
        self.entries += 1;
        0
    }

    fn correction(&mut self, position: f64, velocity: f64) -> Option<f64> {
        let count = self.entries.clamp(0, COMPENSATION_ENTRIES as i32) as usize;
        let base = self.table.as_mut_ptr();
        let stride = core::mem::size_of::<CompEntry>();
        let mut index = (self.entry.addr().wrapping_sub(base.addr()) / stride).min(count);
        // Index 0 precedes the first configured point. Index count+1 is the
        // upper sentinel. Bound the cursor even at the ends of the table.
        unsafe {
            while index > 0 && position < (*base.add(index)).nominal {
                index -= 1;
            }
            while index < count && position >= (*base.add(index + 1)).nominal {
                index += 1;
            }
            self.entry = base.add(index);
            let entry = &*self.entry;
            let (trim, slope) = if velocity > 0. {
                (entry.forward_trim, entry.forward_slope)
            } else if velocity < 0. {
                (entry.reverse_trim, entry.reverse_slope)
            } else {
                return None;
            };
            Some(f64::from(trim) + f64::from(slope) * (position - entry.nominal))
        }
    }
}

#[no_mangle]
pub extern "C" fn motion_comp_append(
    compensation: &mut Compensation, nominal: f64, forward: f64, reverse: f64,
) -> i32 {
    compensation.append(nominal, forward, reverse)
}

fn filter(
    target: f64, current: f64, velocity: f64, a_max: f64, v_max: f64, period: f64,
) -> (f64, f64) {
    let direction = if target >= current { 1. } else { -1. };
    let remaining = (target - current) * direction;
    if !(remaining > 0.) {
        return (current, velocity);
    }
    let speed = velocity * direction;
    let displacement = speed * period;
    let mut delta = a_max * period;
    let stopping = 0.5 * (speed + delta) * (speed + delta) / a_max;
    if remaining <= stopping + displacement {
        if speed > delta {
            let ramp = 0.5 * delta * period;
            return (current + direction * (displacement - ramp), velocity - direction * delta);
        }
        return (target, 0.);
    }
    if speed + delta > v_max {
        delta = v_max - speed;
    }
    let ramp = 0.5 * delta * period;
    let stopping = 0.5 * (speed + delta) * (speed + delta) / a_max;
    if remaining > stopping + displacement + ramp {
        (current + direction * (displacement + ramp), velocity + direction * delta)
    } else {
        (current + direction * displacement, velocity)
    }
}

/// # Safety
/// The joint and its compensation table must match the C layout. The joint
/// fields accessed through offsets must be disjoint from the table.
#[no_mangle]
pub unsafe extern "C" fn motion_joint_compensate(
    joint: *mut u8, table: &mut Compensation, period: f64, scale: f64, f: &JointIoFields,
) {
    let velocity = value(joint, f.velocity);
    let correction = if table.entries > 0 {
        table.correction(value(joint, f.position), velocity)
    } else if velocity > 0. {
        Some(0.5 * value(joint, f.backlash))
    } else if velocity < 0. {
        Some(-0.5 * value(joint, f.backlash))
    } else {
        None
    };
    let target = if let Some(next) = correction {
        store(joint, f.correction, next);
        next
    } else {
        value(joint, f.correction)
    };
    let (position, speed) = filter(
        target, value(joint, f.filtered), value(joint, f.filter_velocity),
        0.5 * value(joint, f.acceleration_limit), 0.5 * value(joint, f.velocity_limit) * scale,
        period,
    );
    store(joint, f.filtered, position);
    store(joint, f.filter_velocity, speed);
}

#[test]
fn compensation_append_keeps_existing_entries_on_rejection() {
    let mut compensation = Compensation {
        entries: 0,
        entry: core::ptr::null_mut(),
        table: core::array::from_fn(|_| CompEntry {
            nominal: f64::MAX, forward_trim: 0., reverse_trim: 0., forward_slope: 0., reverse_slope: 0.,
        }),
    };
    compensation.table[0].nominal = -f64::MAX;
    compensation.entry = compensation.table.as_mut_ptr();
    assert_eq!(compensation.append(0., 0., 0.5), 0);
    assert_eq!(compensation.append(2., 1., 0.25), 0);
    assert_eq!(compensation.append(1., 4., 4.), 2);
    assert_eq!(compensation.append(3., f64::NAN, 1.), 2);
    assert_eq!(compensation.entries, 2);
    assert_eq!(compensation.correction(1., 1.), Some(0.5));
    assert_eq!(compensation.correction(1., -1.), Some(0.375));
}
