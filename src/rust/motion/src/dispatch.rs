// SPDX-License-Identifier: GPL-2.0-only
//! Command routing under the motion command mutex. Each callback is a synchronous
//! transfer to the HAL, shared-memory or module ABI.
use core::ffi::c_long;

#[repr(C)]
#[derive(Default)]
pub struct Dispatch {
    code: i32,
    joint: i32,
    axis: i32,
    count: i32,
    state: i32,
    spindle: i32,
    spindles: i32,
    capacity: i32,
    enabled: bool,
    teleop: bool,
    fault: bool,
    homing: bool,
    inhibit_home: bool,
    inhibit_jog: bool,
    now: bool,
    velocity: f64,
    offset: f64,
}
#[repr(C)]
pub struct Ops {
    apply_set_num_joints: extern "C" fn(),
    apply_set_num_spindles: extern "C" fn(),
    apply_set_world_home: extern "C" fn(),
    apply_set_joint_homing_params: extern "C" fn(),
    apply_update_joint_homing_params: extern "C" fn(),
    apply_override_limits: extern "C" fn(),
    apply_set_joint_motor_offset: extern "C" fn(),
    apply_set_joint_position_limits: extern "C" fn(),
    apply_set_joint_backlash: extern "C" fn(),
    apply_set_joint_max_ferror: extern "C" fn(),
    apply_set_joint_min_ferror: extern "C" fn(),
    apply_set_term_cond: extern "C" fn(),
    apply_set_spindlesync: extern "C" fn(),
    apply_set_vel: extern "C" fn(),
    apply_set_vel_limit: extern "C" fn(),
    apply_set_joint_vel_limit: extern "C" fn(),
    apply_set_joint_acc_limit: extern "C" fn(),
    apply_set_acc: extern "C" fn(),
    apply_feed_scale: extern "C" fn(),
    apply_rapid_scale: extern "C" fn(),
    apply_fs_enable: extern "C" fn(),
    apply_fh_enable: extern "C" fn(),
    apply_ss_enable: extern "C" fn(),
    apply_af_enable: extern "C" fn(),
    apply_joint_activate: extern "C" fn(),
    apply_joint_deactivate: extern "C" fn(),
    apply_clear_probe_flags: extern "C" fn(),
    apply_set_debug: extern "C" fn(),
    apply_set_joint_comp: extern "C" fn(),
    apply_set_offset: extern "C" fn(),
    apply_set_axis_position_limits: extern "C" fn(),
    apply_set_axis_vel_limit: extern "C" fn(),
    apply_set_axis_acc_limit: extern "C" fn(),
    apply_set_axis_locking_joint: extern "C" fn(),
    apply_set_max_feed_override: extern "C" fn(),
    apply_setup_arc_blends: extern "C" fn(),
    apply_set_probe_err_inhibit: extern "C" fn(),
    apply_home: extern "C" fn(),
    apply_unhome: extern "C" fn(),
    apply_mode: extern "C" fn(),
    apply_run: extern "C" fn(),
    apply_aout: extern "C" fn(),
    apply_dout: extern "C" fn(),
    queue_aout: extern "C" fn(),
    queue_dout: extern "C" fn(),
    stop_joint_planners: extern "C" fn(),
    switch_to_teleop_mode: extern "C" fn(),
    emcmot_config_change: extern "C" fn(),
    locking_joint: extern "C" fn(i32) -> i32,
    synchronized: extern "C" fn(i32) -> bool,
    idle: extern "C" fn(i32) -> bool,
    cancel: extern "C" fn(i32),
    joint_error: extern "C" fn(i32),
    stop_joint: extern "C" fn(i32),
    stop_axis: extern "C" fn(i32),
    jog: extern "C" fn(i32, i32),
    error: extern "C" fn(i32, i32),
    move_request: extern "C" fn(i32),
    spindle: extern "C" fn(i32, i32, i32),
    cont: extern "C" fn(i32, f64, c_long),
    incr: extern "C" fn(i32, f64, f64, c_long),
    absolute: extern "C" fn(i32, f64, f64),
}

// Matched by static assertions in command.c.
const ABORT: i32 = 1;
const ENABLE: i32 = 2;
const DISABLE: i32 = 3;
const PAUSE: i32 = 4;
const REVERSE: i32 = 5;
const FORWARD: i32 = 6;
const RESUME: i32 = 7;
const STEP: i32 = 8;
const FREE: i32 = 9;
const COORD: i32 = 10;
const TELEOP: i32 = 11;
const SPINDLE_SCALE: i32 = 12;
const SS_ENABLE: i32 = 13;
const FEED_SCALE: i32 = 14;
const RAPID_SCALE: i32 = 15;
const FS_ENABLE: i32 = 16;
const FH_ENABLE: i32 = 17;
const AF_ENABLE: i32 = 18;
const OVERRIDE_LIMITS: i32 = 19;
const SET_LINE: i32 = 20;
const SET_CIRCLE: i32 = 21;
const CLEAR_PROBE_FLAGS: i32 = 23;
const PROBE: i32 = 24;
const RIGID_TAP: i32 = 25;
const SET_VEL: i32 = 26;
const SET_VEL_LIMIT: i32 = 27;
const SET_ACC: i32 = 28;
const SET_TERM_COND: i32 = 29;
const SET_NUM_JOINTS: i32 = 30;
const SET_NUM_SPINDLES: i32 = 31;
const SET_WORLD_HOME: i32 = 32;
const SET_DEBUG: i32 = 33;
const SET_DOUT: i32 = 34;
const SET_AOUT: i32 = 35;
const SET_SPINDLESYNC: i32 = 36;
const SPINDLE_ON: i32 = 37;
const SPINDLE_OFF: i32 = 38;
const SPINDLE_INCREASE: i32 = 39;
const SPINDLE_DECREASE: i32 = 40;
const SPINDLE_BRAKE_ENGAGE: i32 = 41;
const SPINDLE_BRAKE_RELEASE: i32 = 42;
const SPINDLE_ORIENT: i32 = 43;
const SET_OFFSET: i32 = 44;
const SET_MAX_FEED_OVERRIDE: i32 = 45;
const SETUP_ARC_BLENDS: i32 = 46;
const SET_PROBE_ERR_INHIBIT: i32 = 47;
const JOG_CONT: i32 = 50;
const JOG_INCR: i32 = 51;
const JOG_ABS: i32 = 52;
const JOG_ABORT: i32 = 53;
const JOINT_ACTIVATE: i32 = 54;
const JOINT_DEACTIVATE: i32 = 55;
const JOINT_ENABLE_AMPLIFIER: i32 = 56;
const JOINT_DISABLE_AMPLIFIER: i32 = 57;
const JOINT_HOME: i32 = 58;
const JOINT_UNHOME: i32 = 59;
const SET_JOINT_POSITION_LIMITS: i32 = 60;
const SET_JOINT_BACKLASH: i32 = 61;
const SET_JOINT_MIN_FERROR: i32 = 62;
const SET_JOINT_MAX_FERROR: i32 = 63;
const SET_JOINT_VEL_LIMIT: i32 = 64;
const SET_JOINT_ACC_LIMIT: i32 = 65;
const SET_JOINT_HOMING_PARAMS: i32 = 66;
const UPDATE_JOINT_HOMING_PARAMS: i32 = 67;
const SET_JOINT_MOTOR_OFFSET: i32 = 68;
const SET_JOINT_COMP: i32 = 69;
const SET_AXIS_POSITION_LIMITS: i32 = 70;
const SET_AXIS_VEL_LIMIT: i32 = 71;
const SET_AXIS_ACC_LIMIT: i32 = 72;
const SET_AXIS_LOCKING_JOINT: i32 = 73;
const SET_SPINDLE_PARAMS: i32 = 74;

impl Dispatch {
    fn valid_joint(&self) -> bool {
        (0..self.count.min(16)).contains(&self.joint)
    }
    fn valid_axis(&self) -> bool {
        (0..9).contains(&self.axis)
    }
    fn spindle_range(&self, action: i32) -> Option<(i32, i32)> {
        if self.spindle == -1 && !matches!(action, 0 | 8) {
            let end = if action == 3 {
                self.spindles.min(self.capacity)
            } else {
                self.capacity
            };
            Some((0, end))
        } else if (0..self.spindles.min(self.capacity)).contains(&self.spindle) {
            Some((self.spindle, self.spindle + 1))
        } else {
            None
        }
    }
    fn jog_error(&self, locking: bool, synchronized: bool) -> Option<i32> {
        if self.teleop {
            if !self.valid_axis() {
                return Some(5);
            }
            if locking {
                return Some(6);
            }
        } else {
            if !self.valid_joint() {
                return Some(4);
            }
            if synchronized && !self.homing {
                return Some(7);
            }
        }
        if !self.enabled {
            Some(8)
        } else if self.inhibit_jog {
            Some(9)
        } else if self.homing {
            Some(10)
        } else {
            None
        }
    }
    fn jog(&self, period: c_long, ops: &Ops) {
        let locking = self.teleop && self.valid_axis() && (ops.locking_joint)(self.axis) >= 0;
        let synchronized = !self.teleop && self.valid_joint() && (ops.synchronized)(self.joint);
        if let Some(error) = self.jog_error(locking, synchronized) {
            (ops.error)(error, self.joint);
            if matches!(error, 8 | 10) && self.valid_joint() {
                (ops.joint_error)(self.joint)
            }
            return;
        }
        if self.code == JOG_ABS && !self.valid_joint() {
            return;
        }
        if !self.teleop {
            return (ops.jog)(self.joint, self.code - JOG_CONT);
        }
        if self.code != JOG_ABS && self.fault {
            return;
        }
        if self.code == JOG_INCR {
            (ops.incr)(self.axis, self.offset, self.velocity, period);
        }
        if self.code == JOG_ABS {
            (ops.absolute)(self.axis, self.offset, self.velocity);
        }
        (ops.stop_joint_planners)();
        if self.code == JOG_CONT {
            (ops.cont)(self.axis, self.velocity, period);
        }
    }
}

#[no_mangle]
pub extern "C" fn motion_dispatch(d: &Dispatch, period: c_long, ops: &Ops) {
    let j = d.joint;
    match d.code {
        ABORT | PAUSE | REVERSE | FORWARD | RESUME | STEP => (ops.apply_run)(),
        ENABLE | DISABLE | FREE | COORD => (ops.apply_mode)(),
        TELEOP => (ops.switch_to_teleop_mode)(),
        JOG_CONT | JOG_INCR | JOG_ABS => d.jog(period, ops),
        JOG_ABORT => {
            if d.teleop {
                if d.valid_axis() {
                    (ops.stop_axis)(d.axis)
                }
            } else if d.valid_joint() {
                (ops.stop_joint)(j);
                if !(ops.idle)(j) {
                    (ops.cancel)(j)
                }
            }
        }
        JOINT_HOME => {
            if d.state != 1 {
                (ops.error)(1, j)
            } else if d.inhibit_home {
                (ops.error)(2, j)
            } else if j != -1 && !d.valid_joint() {
                (ops.error)(4, j)
            } else if d.enabled {
                (ops.apply_home)()
            }
        }
        JOINT_UNHOME => {
            if !matches!(d.state, 0 | 1) {
                (ops.error)(3, j)
            } else if !matches!(j, -2 | -1) && !d.valid_joint() {
                (ops.error)(4, j)
            } else {
                (ops.apply_unhome)()
            }
        }
        SET_LINE => (ops.move_request)(0),
        SET_CIRCLE => (ops.move_request)(1),
        PROBE => (ops.move_request)(2),
        RIGID_TAP => (ops.move_request)(3),
        SET_AOUT => {
            if d.now {
                (ops.apply_aout)()
            } else {
                (ops.queue_aout)()
            }
        }
        SET_DOUT => {
            if d.now {
                (ops.apply_dout)()
            } else {
                (ops.queue_dout)()
            }
        }
        JOINT_ENABLE_AMPLIFIER | JOINT_DISABLE_AMPLIFIER => {}
        SET_SPINDLE_PARAMS | SPINDLE_SCALE | SPINDLE_ON..=SPINDLE_ORIENT => {
            let action = match d.code {
                SET_SPINDLE_PARAMS => 0,
                SPINDLE_ON => 1,
                SPINDLE_OFF => 2,
                SPINDLE_ORIENT => 3,
                SPINDLE_INCREASE => 4,
                SPINDLE_DECREASE => 5,
                SPINDLE_BRAKE_ENGAGE => 6,
                SPINDLE_BRAKE_RELEASE => 7,
                _ => 8,
            };
            if let Some((first, end)) = d.spindle_range(action) {
                (ops.spindle)(action, first, end)
            } else {
                (ops.error)(11, j)
            }
        }
        _ => {
            let handler = match d.code {
                SET_NUM_JOINTS => ops.apply_set_num_joints,
                SET_NUM_SPINDLES => ops.apply_set_num_spindles,
                SET_WORLD_HOME => ops.apply_set_world_home,
                SET_JOINT_HOMING_PARAMS => ops.apply_set_joint_homing_params,
                UPDATE_JOINT_HOMING_PARAMS => ops.apply_update_joint_homing_params,
                OVERRIDE_LIMITS => ops.apply_override_limits,
                SET_JOINT_MOTOR_OFFSET => ops.apply_set_joint_motor_offset,
                SET_JOINT_POSITION_LIMITS => ops.apply_set_joint_position_limits,
                SET_JOINT_BACKLASH => ops.apply_set_joint_backlash,
                SET_JOINT_MAX_FERROR => ops.apply_set_joint_max_ferror,
                SET_JOINT_MIN_FERROR => ops.apply_set_joint_min_ferror,
                SET_TERM_COND => ops.apply_set_term_cond,
                SET_SPINDLESYNC => ops.apply_set_spindlesync,
                SET_VEL => ops.apply_set_vel,
                SET_VEL_LIMIT => ops.apply_set_vel_limit,
                SET_JOINT_VEL_LIMIT => ops.apply_set_joint_vel_limit,
                SET_JOINT_ACC_LIMIT => ops.apply_set_joint_acc_limit,
                SET_ACC => ops.apply_set_acc,
                FEED_SCALE => ops.apply_feed_scale,
                RAPID_SCALE => ops.apply_rapid_scale,
                FS_ENABLE => ops.apply_fs_enable,
                FH_ENABLE => ops.apply_fh_enable,
                SS_ENABLE => ops.apply_ss_enable,
                AF_ENABLE => ops.apply_af_enable,
                JOINT_ACTIVATE => ops.apply_joint_activate,
                JOINT_DEACTIVATE => ops.apply_joint_deactivate,
                CLEAR_PROBE_FLAGS => ops.apply_clear_probe_flags,
                SET_DEBUG => ops.apply_set_debug,
                SET_JOINT_COMP => ops.apply_set_joint_comp,
                SET_OFFSET => ops.apply_set_offset,
                SET_AXIS_POSITION_LIMITS => ops.apply_set_axis_position_limits,
                SET_AXIS_VEL_LIMIT => ops.apply_set_axis_vel_limit,
                SET_AXIS_ACC_LIMIT => ops.apply_set_axis_acc_limit,
                SET_AXIS_LOCKING_JOINT => ops.apply_set_axis_locking_joint,
                SET_MAX_FEED_OVERRIDE => ops.apply_set_max_feed_override,
                SETUP_ARC_BLENDS => ops.apply_setup_arc_blends,
                SET_PROBE_ERR_INHIBIT => ops.apply_set_probe_err_inhibit,

                _ => return (ops.error)(0, j),
            };
            if matches!(d.code,SET_VEL_LIMIT|SET_JOINT_POSITION_LIMITS..=UPDATE_JOINT_HOMING_PARAMS|SET_AXIS_POSITION_LIMITS..=SET_AXIS_LOCKING_JOINT)
            {
                (ops.emcmot_config_change)();
            }
            if matches!(
                d.code,
                JOINT_ACTIVATE | JOINT_DEACTIVATE | SET_JOINT_POSITION_LIMITS..=SET_JOINT_COMP
            ) && !d.valid_joint()
            {
                return;
            }
            if matches!(d.code, SET_AXIS_POSITION_LIMITS..=SET_AXIS_LOCKING_JOINT)
                && !d.valid_axis()
            {
                return;
            }
            handler();
            if d.code == SET_DEBUG {
                (ops.emcmot_config_change)();
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn axis_and_joint_interlocks() {
        let mut d = Dispatch {
            count: 2,
            joint: 1,
            enabled: true,
            ..Dispatch::default()
        };
        assert_eq!(d.jog_error(false, false), None);
        assert_eq!(d.jog_error(false, true), Some(7));
        d.joint = 2;
        assert_eq!(d.jog_error(false, false), Some(4));
        d.teleop = true;
        d.axis = 9;
        assert_eq!(d.jog_error(false, false), Some(5));
        d.axis = 8;
        assert_eq!(d.jog_error(true, false), Some(6));
        d.inhibit_jog = true;
        assert_eq!(d.jog_error(false, false), Some(9));
        d.enabled = false;
        assert_eq!(d.jog_error(false, false), Some(8));
        d.enabled = true;
        d.inhibit_jog = false;
        d.homing = true;
        assert_eq!(d.jog_error(false, false), Some(10));
    }
    #[test]
    fn spindle_broadcast_and_address_limits() {
        let mut d = Dispatch {
            spindles: 2,
            capacity: 4,
            spindle: -1,
            ..Dispatch::default()
        };
        assert_eq!(d.spindle_range(0), None);
        assert_eq!(d.spindle_range(8), None);
        assert_eq!(d.spindle_range(1), Some((0, 4)));
        assert_eq!(d.spindle_range(3), Some((0, 2)));
        d.spindle = 2;
        assert_eq!(d.spindle_range(1), None);
        d.spindle = 1;
        assert_eq!(d.spindle_range(1), Some((1, 2)));
    }
}
