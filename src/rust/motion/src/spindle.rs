// SPDX-License-Identifier: GPL-2.0-only
//! Spindle commands, encoder handshake and servo output.
#[repr(C)]
pub struct SpindleStatus {
    speed: f64,
    scale: f64,
    net_scale: f64,
    css_factor: f64,
    xoffset: f64,
    state: i32,
    direction: i32,
    brake: i32,
    locked: i32,
    orient_fault: i32,
    orient_state: i32,
    index_enable: i32,
    revolutions: f64,
    speed_feedback: f64,
    at_speed: i32,
    fault: i32,
    max_positive: f64,
    min_positive: f64,
    max_negative: f64,
    min_negative: f64,
    home_angle: f64,
    home_search_velocity: f64,
    home_sequence: i32,
    increment: f64,
}

#[repr(C)]
pub struct SpindleCommand {
    speed: f64,
    css_factor: f64,
    xoffset: f64,
    max_positive: f64,
    min_positive: f64,
    max_negative: f64,
    min_negative: f64,
    home_search_velocity: f64,
    increment: f64,
    scale: f64,
    action: i32,
    state: i32,
    home_sequence: i32,
}

impl SpindleStatus {
    fn limit_command_speed(&mut self) {
        if self.speed > 0. {
            if self.speed > self.max_positive {
                self.speed = self.max_positive;
            }
            if self.speed < self.min_positive {
                self.speed = self.min_positive;
            }
        } else if self.speed < 0. {
            if self.speed < self.min_negative {
                self.speed = self.min_negative;
            }
            if self.speed > self.max_negative {
                self.speed = self.max_negative;
            }
        }
    }

    fn stop(&mut self, brake: i32) {
        self.speed = 0.;
        self.direction = 0;
        self.brake = brake;
    }
}

#[no_mangle]
pub extern "C" fn motion_spindle_command(spindle: &mut SpindleStatus, command: &SpindleCommand) {
    match command.action {
        0 => {
            spindle.max_positive = command.max_positive;
            spindle.min_positive = command.min_positive;
            spindle.max_negative = command.max_negative;
            spindle.min_negative = command.min_negative;
            spindle.home_search_velocity = command.home_search_velocity;
            spindle.home_sequence = command.home_sequence;
            spindle.increment = command.increment;
        }
        1 => {
            spindle.orient_state = 0;
            spindle.state = command.state;
            spindle.speed = command.speed;
            spindle.css_factor = command.css_factor;
            spindle.xoffset = command.xoffset;
            if command.state != 0 {
                spindle.direction = if command.speed >= 0. { 1 } else { -1 };
                spindle.brake = 0;
            }
            spindle.limit_command_speed();
        }
        2 => {
            spindle.state = 0;
            spindle.orient_state = 0;
            spindle.stop(1);
        }
        3 => {
            spindle.state = 0;
            spindle.orient_state = 2;
            spindle.orient_fault = 0;
            spindle.locked = 0;
            spindle.stop(0);
        }
        4 => {
            if spindle.speed > 0. {
                spindle.speed += spindle.increment;
            } else if spindle.speed < 0. {
                spindle.speed -= spindle.increment;
            }
            spindle.limit_command_speed();
        }
        5 => {
            if spindle.speed > spindle.increment {
                spindle.speed -= spindle.increment;
            } else if spindle.speed < -spindle.increment {
                spindle.speed += spindle.increment;
            }
            spindle.limit_command_speed();
        }
        6 => spindle.stop(1),
        7 => spindle.brake = 0,
        8 => spindle.scale = if command.scale < 0. { 0. } else { command.scale },
        _ => {}
    }
}

#[no_mangle]
pub extern "C" fn motion_spindle_output(spindle: &SpindleStatus, x_command: f64) -> f64 {
    let mut speed = spindle.speed;
    if spindle.css_factor != 0. {
        let radius = (spindle.xoffset - x_command).abs();
        if radius > 0. {
            speed = spindle.css_factor / radius;
        }
        speed *= spindle.net_scale;
        let max = spindle.speed.abs();
        if speed < -max {
            speed = -max;
        }
        if speed > max {
            speed = max;
        }
    } else {
        speed *= spindle.net_scale;
    }

    if speed > 0. {
        if speed > spindle.max_positive {
            return spindle.max_positive;
        }
        if speed < spindle.min_positive {
            return spindle.min_positive;
        }
    } else if speed < 0. {
        if speed < spindle.min_negative {
            return spindle.min_negative;
        }
        if speed > spindle.max_negative {
            return spindle.max_negative;
        }
    }
    speed
}

/// Return one for an orient fault and two for a completed orient.
#[no_mangle]
pub extern "C" fn motion_spindle_orient_feedback(
    spindle: &mut SpindleStatus, amp_fault: i32, orient: i32, orient_fault: i32, oriented: i32,
) -> i32 {
    spindle.fault = amp_fault;
    if orient == 0 {
        return 0;
    }
    if orient_fault != 0 {
        spindle.orient_state = 3;
        spindle.orient_fault = orient_fault;
        return 1;
    }
    if oriented != 0 {
        spindle.locked = 1;
        spindle.brake = 1;
        spindle.orient_state = 1;
        return 2;
    }
    0
}

/// Bit 0 sends a new request. Bit 1 acknowledges the falling HAL edge.
#[no_mangle]
pub extern "C" fn motion_spindle_index(motion: i32, hal: i32, old_motion: i32, old_hal: i32) -> u32 {
    let send = motion != 0 && old_motion == 0;
    let acknowledge = !send && hal == 0 && old_hal != 0;
    send as u32 | (acknowledge as u32) << 1
}
