// SPDX-License-Identifier: GPL-2.0-only
//! Cartesian jog and external offset planners from emc/motion/axis.c.
use crate::SimpleTp;

#[repr(C)]
pub struct Axis {
    position: f64,
    velocity: f64,
    maximum: f64,
    minimum: f64,
    velocity_limit: f64,
    acceleration_limit: f64,
    teleop: SimpleTp,
    jog_count: i32,
    keyboard_jog: i32,
    wheel_jog: i32,
    locking_joint: i32,
    offset_velocity_limit: f64,
    offset_acceleration_limit: f64,
    offset_count: i32,
    offset: SimpleTp,
}

#[repr(C)]
pub struct AxisWheel {
    scale: f64,
    acceleration_fraction: f64,
    count: i32,
    first: i32,
    teleop: i32,
    motion_enabled: i32,
    enabled: i32,
    homing: i32,
    velocity_mode: i32,
}

#[repr(C)]
pub struct ExternalOffset {
    scale: f64,
    count: i32,
    first: i32,
    enabled: i32,
    clear: i32,
    motion_enabled: i32,
    all_homed: i32,
}

impl Axis {
    fn limits_configured(&self) -> bool {
        self.maximum != 0. || self.minimum != 0.
    }

    fn start_jog(&mut self, position: f64, velocity: f64, acceleration: f64) {
        self.teleop.pos_cmd = position;
        self.teleop.max_vel = velocity;
        self.teleop.max_acc = acceleration;
        self.teleop.enable = 1;
    }
}

#[no_mangle]
pub extern "C" fn motion_axis_jog(axis: &mut Axis, distance: f64, velocity: f64, kind: i32) {
    if kind == 2 {
        axis.keyboard_jog = 1;
        if axis.wheel_jog != 0 {
            return;
        }
    }
    let positive = velocity > 0.;
    let position = if kind == 0 {
        if positive { axis.maximum } else { axis.minimum }
    } else {
        axis.teleop.pos_cmd + if positive { distance } else { -distance }
    };
    if kind != 0 && (position > axis.maximum || position < axis.minimum) {
        return;
    }
    axis.start_jog(position, velocity.abs(), axis.acceleration_limit);
    axis.keyboard_jog = 1;
}

#[no_mangle]
pub extern "C" fn motion_axis_abort(axis: &mut Axis, immediate: i32) -> i32 {
    let aborted = axis.teleop.enable != 0;
    axis.teleop.enable = 0;
    axis.keyboard_jog = 0;
    axis.wheel_jog = 0;
    if immediate != 0 {
        axis.teleop.curr_vel = 0.;
    }
    aborted as i32
}

/// Zero means continue the scan. One ends the scan and two reports a locking axis.
#[no_mangle]
pub extern "C" fn motion_axis_wheel(axis: &mut Axis, input: &AxisWheel) -> i32 {
    let delta = input.count.wrapping_sub(axis.jog_count);
    axis.jog_count = input.count;
    if input.first != 0 || delta == 0 {
        return 0;
    }
    if input.teleop == 0 {
        axis.teleop.enable = 0;
        return 1;
    }
    if input.motion_enabled == 0 || input.enabled == 0 || input.homing != 0 || axis.keyboard_jog != 0 {
        return 0;
    }
    if axis.locking_joint >= 0 {
        return 2;
    }
    let mut acceleration = axis.acceleration_limit;
    let fraction = input.acceleration_fraction;
    if !(fraction > 1. || fraction < 0.) {
        acceleration *= fraction;
    }
    let mut position = axis.teleop.pos_cmd + f64::from(delta) * input.scale;
    if input.velocity_mode != 0 {
        let velocity = axis.velocity_limit;
        let stop_distance = velocity * velocity / (2. * acceleration);
        if position > axis.position + stop_distance {
            position = axis.position + stop_distance;
        } else if position < axis.position - stop_distance {
            position = axis.position - stop_distance;
        }
    }
    if position > axis.maximum || position < axis.minimum {
        return 1;
    }
    axis.start_jog(position, axis.velocity_limit, acceleration);
    axis.wheel_jog = 1;
    0
}

#[no_mangle]
pub extern "C" fn motion_axis_offset_request(
    axis: &mut Axis, input: &ExternalOffset, period: f64, actual: &mut f64, requested: &mut f64,
) -> i32 {
    let offset = &mut axis.offset;
    offset.max_vel = axis.offset_velocity_limit;
    offset.max_acc = axis.offset_acceleration_limit;
    let delta = input.count.wrapping_sub(axis.offset_count);
    axis.offset_count = input.count;
    offset.enable = 1;
    if input.first != 0 {
        *actual = 0.;
        return 0;
    }
    *actual = offset.curr_pos;
    let active = actual.abs() > offset.max_acc * period * period * 0.001;
    if input.enabled == 0 {
        offset.enable = 0;
    } else if input.clear != 0 {
        offset.pos_cmd = 0.;
        *requested = 0.;
    } else if delta != 0 && input.all_homed != 0 && input.motion_enabled != 0 {
        offset.pos_cmd += f64::from(delta) * input.scale;
        *requested = offset.pos_cmd;
    }
    active as i32
}

#[no_mangle]
pub extern "C" fn motion_axis_coord_offset(axis: &mut Axis, position: &mut f64, period: f64) -> i32 {
    let base = *position;
    let old_target = axis.offset.pos_cmd;
    axis.offset.update(period);
    *position = base + axis.offset.curr_pos;
    if !axis.limits_configured() || axis.offset.curr_pos == 0. {
        return 0;
    }
    if *position >= axis.maximum {
        *position = axis.maximum;
        if axis.offset.pos_cmd > old_target {
            axis.offset.pos_cmd = old_target;
        }
    } else if *position <= axis.minimum {
        *position = axis.minimum;
        if axis.offset.pos_cmd < old_target {
            axis.offset.pos_cmd = old_target;
        }
    } else {
        return 0;
    }
    axis.offset.curr_pos = *position - base;
    axis.offset.curr_vel = 0.;
    1
}

fn update_with_limit(
    planner: &mut SimpleTp, offset: f64, minimum: f64, maximum: f64, period: f64,
) -> bool {
    let saved = planner.curr_pos;
    planner.update(period);
    if minimum == 0. && maximum == 0. {
        return false;
    }
    let total = offset + planner.curr_pos;
    if total >= maximum || total <= minimum {
        planner.curr_pos = saved;
        planner.curr_vel = 0.;
        true
    } else {
        false
    }
}

#[no_mangle]
pub extern "C" fn motion_axis_teleop(axis: &mut Axis, period: f64) -> i32 {
    if axis.teleop.max_vel > axis.velocity_limit {
        axis.teleop.max_vel = axis.velocity_limit;
    }
    let mut limited = update_with_limit(
        &mut axis.teleop, axis.offset.curr_pos, axis.minimum, axis.maximum, period,
    );
    axis.velocity = axis.teleop.curr_vel;
    axis.position = axis.teleop.curr_pos;
    if axis.teleop.active == 0 {
        axis.keyboard_jog = 0;
        axis.wheel_jog = 0;
    }
    if axis.offset.enable != 0 {
        limited |= update_with_limit(
            &mut axis.offset, axis.teleop.curr_pos, axis.minimum, axis.maximum, period,
        );
    }
    limited as i32
}

#[no_mangle]
pub extern "C" fn motion_axis_constraint(axis: &Axis, position: f64) -> i32 {
    if position > axis.maximum + 1e-12 {
        1
    } else if position < axis.minimum - 1e-12 {
        -1
    } else {
        0
    }
}

/// Synchronize teleop and Cartesian positions with signed external offsets.
/// The controller supplies the nine writable XYZABCUVW component pointers.
#[no_mangle]
pub unsafe extern "C" fn motion_axis_sync(
    axes: &mut [Axis; 9], commands: &[*mut f64; 9], factor: i32, operation: i32,
) {
    for (axis, &position) in axes.iter_mut().zip(commands) {
        let offset = factor as f64 * axis.offset.curr_pos;
        match operation {
            0 => axis.teleop.curr_pos = *position + offset,
            1 => *position = axis.teleop.curr_pos + offset,
            _ => *position += offset,
        }
    }
}
