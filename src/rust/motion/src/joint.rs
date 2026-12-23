// SPDX-License-Identifier: GPL-2.0-only
//! Joint command updates for the USPACE servo loop.
use crate::{cubicAddPoint, cubicInterpolate, Cubic, SimpleTp};
use core::ptr::null_mut;

const IN_POSITION: u16 = 0x0004;
const LIMIT_EPSILON: f64 = 1e-12;

#[repr(C)]
pub struct JointFields {
    pub(super) width: usize,
    pub(super) acceleration_limit: usize,
    pub(super) free_planner: usize,
    pub(super) cubic: usize,
    pub(super) position: usize,
    pub(super) coarse_position: usize,
    pub(super) velocity: usize,
    pub(super) acceleration: usize,
    pub(super) feedback: usize,
    pub(super) flags: usize,
    pub(super) keyboard_jog: usize,
    pub(super) wheel_jog: usize,
    pub(super) minimum: usize,
    pub(super) maximum: usize,
    pub(super) wheel_count: usize,
    pub(super) velocity_limit: usize,
    pub(super) minimum_jog: usize,
    pub(super) maximum_jog: usize,
}

impl JointFields {
    unsafe fn interpolate(&self, joint: *mut u8) {
        let position = cubicInterpolate(
            joint.add(self.cubic).cast(),
            null_mut(),
            joint.add(self.velocity).cast(),
            joint.add(self.acceleration).cast(),
            null_mut(),
        );
        joint.add(self.position).cast::<f64>().write(position);
    }
}

/// Advance an eligible joint in free mode and return whether it is still moving.
///
/// # Safety
/// `joint` must be an exclusively writable C joint matching the offsets.
#[no_mangle]
pub unsafe extern "C" fn motion_joint_free(
    joint: *mut u8, limit: f64, wheel_fraction: f64, period: f64, fields: &JointFields,
) -> i32 {
    let acceleration = &mut *joint.add(fields.acceleration_limit).cast::<f64>();
    if *acceleration > limit {
        *acceleration = limit;
    }
    let planner = &mut *joint.add(fields.free_planner).cast::<SimpleTp>();
    let wheel = joint.add(fields.wheel_jog).cast::<i32>();
    planner.max_acc = if wheel.read() != 0 && !(wheel_fraction > 1. || wheel_fraction < 0.) {
        wheel_fraction * *acceleration
    } else {
        *acceleration
    };
    planner.update(period);
    joint.add(fields.position).cast::<f64>().write(planner.curr_pos);
    joint.add(fields.coarse_position).cast::<f64>().write(planner.curr_pos);
    joint.add(fields.velocity).cast::<f64>().write(planner.curr_vel);
    joint.add(fields.acceleration).cast::<f64>().write(0.);
    let flags = &mut *joint.add(fields.flags).cast::<u16>();
    if planner.active != 0 {
        *flags &= !IN_POSITION;
    } else {
        *flags |= IN_POSITION;
        joint.add(fields.keyboard_jog).cast::<i32>().write(0);
        wheel.write(0);
    }
    planner.active
}

/// Queue a kinematic point for all controlled joints. Return the first invalid
/// joint index or -1 on success. Teleop also interpolates the accepted point.
///
/// # Safety
/// The position array and exclusive joint array must both contain count entries.
#[no_mangle]
pub unsafe extern "C" fn motion_joint_queue_point(
    joints: *mut u8, positions: *const f64, count: usize, interpolate: i32, fields: &JointFields,
) -> i32 {
    // Validate the whole point before any spline advances.
    for index in 0..count {
        if !positions.add(index).read().is_finite() {
            return index as i32;
        }
    }
    for index in 0..count {
        let joint = joints.add(index * fields.width);
        let position = positions.add(index).read();
        joint.add(fields.coarse_position).cast::<f64>().write(position);
        cubicAddPoint(joint.add(fields.cubic).cast::<Cubic>(), position);
        if interpolate != 0 {
            fields.interpolate(joint);
        }
    }
    -1
}

/// # Safety
/// The exclusive joint array must contain count initialized entries.
#[no_mangle]
pub unsafe extern "C" fn motion_joint_interpolate(
    joints: *mut u8, count: usize, fields: &JointFields,
) {
    for index in 0..count {
        fields.interpolate(joints.add(index * fields.width));
    }
}

/// # Safety
/// The exclusive joint array must contain count initialized entries.
#[no_mangle]
pub unsafe extern "C" fn motion_joint_hold_feedback(
    joints: *mut u8, count: usize, fields: &JointFields,
) {
    for index in 0..count {
        let joint = joints.add(index * fields.width);
        let position = joint.add(fields.feedback).cast::<f64>().read();
        joint.add(fields.position).cast::<f64>().write(position);
        joint.add(fields.velocity).cast::<f64>().write(0.);
        joint.add(fields.acceleration).cast::<f64>().write(0.);
    }
}

/// # Safety
/// The joint must be an initialized C joint matching the offsets.
#[no_mangle]
pub unsafe extern "C" fn motion_joint_soft_limit(joint: *const u8, fields: &JointFields) -> i32 {
    let position = joint.add(fields.position).cast::<f64>().read();
    if position > joint.add(fields.maximum).cast::<f64>().read() + LIMIT_EPSILON {
        1
    } else if position < joint.add(fields.minimum).cast::<f64>().read() - LIMIT_EPSILON {
        -1
    } else {
        0
    }
}

#[test]
fn invalid_point_does_not_change_any_joint() {
    #[repr(C)]
    struct Joint {
        coarse: f64,
        cubic: Cubic,
    }

    let mut joints = [
        Joint { coarse: 1., cubic: Cubic::default() },
        Joint { coarse: 2., cubic: Cubic::default() },
    ];
    let fields = JointFields {
        width: core::mem::size_of::<Joint>(),
        coarse_position: core::mem::offset_of!(Joint, coarse),
        cubic: core::mem::offset_of!(Joint, cubic),
        // This operation only uses the fields above when interpolation is off.
        acceleration_limit: 0, free_planner: 0, position: 0, velocity: 0,
        acceleration: 0, feedback: 0, flags: 0, keyboard_jog: 0,
        wheel_jog: 0, minimum: 0, maximum: 0,
        wheel_count: 0, velocity_limit: 0, minimum_jog: 0, maximum_jog: 0,
    };
    for joint in &mut joints {
        unsafe {
            crate::cubicInit(&mut joint.cubic);
            crate::cubicSetSegmentTime(&mut joint.cubic, 0.001);
            crate::cubicSetInterpolationRate(&mut joint.cubic, 1);
        }
    }
    for points in [[f64::NAN, 4.], [3., f64::INFINITY]] {
        let result = unsafe {
            motion_joint_queue_point(joints.as_mut_ptr().cast(), points.as_ptr(), points.len(), 0, &fields)
        };
        assert_eq!(result, if points[0].is_nan() { 0 } else { 1 });
        assert_eq!([joints[0].coarse, joints[1].coarse], [1., 2.]);
        assert!(joints.iter().all(|joint| unsafe { crate::cubicNeedNextPoint(&joint.cubic) } != 0));
    }
}
