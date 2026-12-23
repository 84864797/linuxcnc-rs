// SPDX-License-Identifier: GPL-2.0-only
//! Servo output values and shared status publication.
use crate::{joint::JointFields, SimpleTp};

#[repr(C)]
pub struct FeedOutput {
    program_units_per_minute: f64,
    inches_per_minute: f64,
    inches_per_second: f64,
    mm_per_minute: f64,
    mm_per_second: f64,
}

#[no_mangle]
pub extern "C" fn motion_feed_output(
    motion_type: i32, inches: i32, feed: f64, scale: f64,
) -> FeedOutput {
    if !matches!(motion_type, 2 | 3) {
        return FeedOutput {
            program_units_per_minute: 0., inches_per_minute: 0., inches_per_second: 0.,
            mm_per_minute: 0., mm_per_second: 0.,
        };
    }
    let program_units_per_minute = feed * scale;
    let inches_per_minute = program_units_per_minute * if inches != 0 { 1. } else { 1. / 25.4 };
    let mm_per_minute = inches_per_minute * 25.4;
    FeedOutput {
        program_units_per_minute,
        inches_per_minute,
        inches_per_second: inches_per_minute / 60.,
        mm_per_minute,
        mm_per_second: mm_per_minute / 60.,
    }
}

#[no_mangle]
pub extern "C" fn motion_motor_command(position: f64, backlash: f64, offset: f64) -> f64 {
    position + backlash + offset
}

/// # Safety
/// Pointers must describe initialized joints and match the supplied offsets.
#[no_mangle]
pub unsafe extern "C" fn motion_free_velocity(
    joints: *const u8, count: usize, fields: &JointFields,
) -> f64 {
    let mut squared = 0.;
    for index in 0..count {
        let joint = joints.add(index * fields.width);
        let flags = joint.add(fields.flags).cast::<u16>().read();
        let free = &*joint.add(fields.free_planner).cast::<SimpleTp>();
        if flags & 2 != 0 && free.active != 0 {
            let velocity = joint.add(fields.velocity).cast::<f64>().read();
            squared += velocity * velocity;
        }
    }
    if squared > 0. { crate::sqrt(squared) } else { 0. }
}

#[no_mangle]
pub extern "C" fn motion_publish_step(
    stepping: &mut i32, paused: &mut i32, first_id: i32, id: i32,
    pause: extern "C" fn(),
) {
    if *stepping != 0 && first_id != id {
        pause();
        *stepping = 0;
        *paused = 1;
    }
}
