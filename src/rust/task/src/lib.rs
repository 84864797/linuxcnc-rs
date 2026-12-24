// SPDX-License-Identifier: GPL-2.0-only
//! Task execution state machine ported from src/emc/task/emctaskmain.cc
//! (emcTaskCheckPreconditions / emcTaskCheckPostconditions / emcTaskExecute /
//! emcSystemCmd+argvize).
//!
//! NML message classes, the interpreter list and the interpreter/canon/IO
//! interface stay in C++. C calls into this crate each task cycle with a
//! `TaskExecEnv` that carries pointers to the existing state variables and
//! callbacks for the NML/interpreter operations. No allocation, no Rust
//! global state and no panics.
#![no_std]

use core::ffi::{c_char, c_int, c_void};
use core::ptr;

pub const EMC_SYSTEM_CMD_LEN: usize = 256;
const MAX_ARGV: usize = EMC_SYSTEM_CMD_LEN / 2 + 2;

const RCS_DONE: i32 = 1;
const RCS_ERROR: i32 = 3;

const EXEC_ERROR: i32 = 1;
const EXEC_DONE: i32 = 2;
const EXEC_WAIT_MOTION: i32 = 3;
const EXEC_WAIT_MOTION_QUEUE: i32 = 4;
const EXEC_WAIT_IO: i32 = 5;
const EXEC_WAIT_MOTION_AND_IO: i32 = 7;
const EXEC_WAIT_DELAY: i32 = 8;
const EXEC_WAIT_SYSTEM_CMD: i32 = 9;
const EXEC_WAIT_SPINDLE_ORIENTED: i32 = 10;

const INTERP_IDLE: i32 = 1;
const INTERP_PAUSED: i32 = 3;

const WAIT_MODE_IMMEDIATE: i32 = 0;
const WAIT_MODE_RISE: i32 = 1;
const WAIT_MODE_FALL: i32 = 2;
const WAIT_MODE_HIGH: i32 = 3;
const WAIT_MODE_LOW: i32 = 4;

const ORIENT_NONE: i32 = 0;
const ORIENT_COMPLETE: i32 = 1;
const ORIENT_IN_PROGRESS: i32 = 2;
const ORIENT_FAULTED: i32 = 3;

const ABORT_TASK_EXEC_ERROR: i32 = 1;
const SIGINT: i32 = 2;
const WNOHANG: i32 = 1;

// NML command types (src/emc/nml_intf/emc.hh)
const EMC_OPERATOR_ERROR_TYPE: i32 = 11;
const EMC_OPERATOR_TEXT_TYPE: i32 = 12;
const EMC_OPERATOR_DISPLAY_TYPE: i32 = 13;
const EMC_SYSTEM_CMD_TYPE: i32 = 30;
const EMC_TRAJ_SET_VELOCITY_TYPE: i32 = 205;
const EMC_TRAJ_SET_ACCELERATION_TYPE: i32 = 206;
const EMC_TRAJ_DELAY_TYPE: i32 = 219;
const EMC_TRAJ_LINEAR_MOVE_TYPE: i32 = 220;
const EMC_TRAJ_CIRCULAR_MOVE_TYPE: i32 = 221;
const EMC_TRAJ_SET_TERM_COND_TYPE: i32 = 222;
const EMC_TRAJ_SET_OFFSET_TYPE: i32 = 223;
const EMC_TRAJ_SET_G5X_TYPE: i32 = 224;
const EMC_TRAJ_SET_ROTATION_TYPE: i32 = 226;
const EMC_TRAJ_SET_G92_TYPE: i32 = 227;
const EMC_TRAJ_CLEAR_PROBE_TRIPPED_FLAG_TYPE: i32 = 228;
const EMC_TRAJ_PROBE_TYPE: i32 = 229;
const EMC_TRAJ_SET_TELEOP_ENABLE_TYPE: i32 = 230;
const EMC_TRAJ_SET_SPINDLESYNC_TYPE: i32 = 232;
const EMC_TRAJ_SET_FO_ENABLE_TYPE: i32 = 234;
const EMC_TRAJ_SET_SO_ENABLE_TYPE: i32 = 235;
const EMC_TRAJ_SET_FH_ENABLE_TYPE: i32 = 236;
const EMC_TRAJ_RIGID_TAP_TYPE: i32 = 237;
const EMC_MOTION_SET_AOUT_TYPE: i32 = 304;
const EMC_MOTION_SET_DOUT_TYPE: i32 = 305;
const EMC_MOTION_ADAPTIVE_TYPE: i32 = 306;
const EMC_TASK_PLAN_RUN_TYPE: i32 = 507;
const EMC_TASK_PLAN_EXECUTE_TYPE: i32 = 509;
const EMC_TASK_PLAN_PAUSE_TYPE: i32 = 510;
const EMC_TASK_PLAN_END_TYPE: i32 = 513;
const EMC_TASK_PLAN_INIT_TYPE: i32 = 515;
const EMC_TASK_PLAN_SYNCH_TYPE: i32 = 516;
const EMC_TASK_PLAN_OPTIONAL_STOP_TYPE: i32 = 519;
const EMC_TOOL_PREPARE_TYPE: i32 = 1104;
const EMC_TOOL_LOAD_TYPE: i32 = 1105;
const EMC_TOOL_UNLOAD_TYPE: i32 = 1106;
const EMC_TOOL_LOAD_TOOL_TABLE_TYPE: i32 = 1107;
const EMC_TOOL_SET_OFFSET_TYPE: i32 = 1108;
const EMC_TOOL_SET_NUMBER_TYPE: i32 = 1109;
const EMC_TOOL_START_CHANGE_TYPE: i32 = 1110;
const EMC_EXEC_PLUGIN_CALL_TYPE: i32 = 1112;
const EMC_IO_PLUGIN_CALL_TYPE: i32 = 1113;
const EMC_AUX_INPUT_WAIT_TYPE: i32 = 1209;
const EMC_SPINDLE_ON_TYPE: i32 = 1304;
const EMC_SPINDLE_OFF_TYPE: i32 = 1305;
const EMC_SPINDLE_SPEED_TYPE: i32 = 1316;
const EMC_SPINDLE_ORIENT_TYPE: i32 = 1317;
const EMC_SPINDLE_WAIT_ORIENT_COMPLETE_TYPE: i32 = 1318;
const EMC_COOLANT_MIST_ON_TYPE: i32 = 1404;
const EMC_COOLANT_MIST_OFF_TYPE: i32 = 1405;
const EMC_COOLANT_FLOOD_ON_TYPE: i32 = 1406;
const EMC_COOLANT_FLOOD_OFF_TYPE: i32 = 1407;
const EMC_LUBE_ON_TYPE: i32 = 1504;
const EMC_LUBE_OFF_TYPE: i32 = 1505;

const EMC_JOG_CONT_TYPE: i32 = 124;
const EMC_JOG_INCR_TYPE: i32 = 125;
const EMC_JOG_ABS_TYPE: i32 = 126;
const EMC_JOG_STOP_TYPE: i32 = 136;
const INTERP_EXIT: i32 = 1;
const INTERP_EXECUTE_FINISH: i32 = 2;
const INTERP_ENDFILE: i32 = 3;
const INTERP_MIN_ERROR: i32 = 3;
const TASK_INTERP_READING: i32 = 2;
const TASK_INTERP_WAITING: i32 = 4;
const ABORT_INTERPRETER_ERROR: i32 = 9;

const TASK_MODE_MANUAL: i32 = 1;
const TASK_MODE_AUTO: i32 = 2;
const TASK_MODE_MDI: i32 = 3;
const TASK_STATE_ESTOP: i32 = 1;
const TASK_STATE_ESTOP_RESET: i32 = 2;
const TASK_STATE_OFF: i32 = 3;
const TASK_STATE_ON: i32 = 4;
const TRAJ_MODE_FREE: i32 = 1;
const TRAJ_MODE_COORD: i32 = 2;
const TRAJ_MODE_TELEOP: i32 = 3;
const ABORT_TASK_STATE_OFF: i32 = 4;
const ABORT_TASK_STATE_ESTOP_RESET: i32 = 5;
const ABORT_TASK_STATE_ESTOP: i32 = 6;
const ABORT_TASK_STATE_NOT_ON: i32 = 7;
const INTERP_ERROR: i32 = 5;
const TASK_INTERP_IDLE: i32 = 1;
const TASK_EXEC_DONE: i32 = 2;

#[repr(C)]
pub struct TaskExecEnv {
    // state variables owned by C++
    pub task_command: *mut *mut c_void,
    pub stepping: *mut i32,
    pub stepping_wait: *mut i32,
    pub stepped_line: *mut i32,
    pub task_eager: *mut i32,
    pub system_cmd_pid: *mut i32,
    pub aux_input_wait_index: *mut i32,
    pub aux_input_wait_type: *mut i32,
    pub task_exec_delay_timeout: *mut f64,
    // emcStatus->task / motion / io fields
    pub exec_state: *mut i32,
    pub current_line: *mut i32,
    pub call_level: *mut i32,
    pub delay_left: *mut f64,
    pub input_timeout: *mut bool,
    pub interp_state: *mut i32,
    pub queue_full: *mut bool,
    pub motion_status: *mut i32,
    pub io_status: *mut i32,
    // callbacks into C++
    pub issue_command: unsafe extern "C" fn(*mut c_void) -> i32,
    pub task_abort: unsafe extern "C" fn() -> i32,
    pub io_abort: unsafe extern "C" fn(i32) -> i32,
    pub spindle_abort: unsafe extern "C" fn(i32) -> i32,
    pub mdi_abort: unsafe extern "C" fn(),
    pub plan_close: unsafe extern "C" fn() -> i32,
    pub plan_reset: unsafe extern "C" fn() -> i32,
    pub abort_cleanup: unsafe extern "C" fn(i32),
    pub queue_synch: unsafe extern "C" fn(),
    pub plan_level: unsafe extern "C" fn() -> i32,
    pub set_motion_id: unsafe extern "C" fn(i32),
    pub operator_error_text: unsafe extern "C" fn(*const c_char),
    pub operator_error_orient_fault: unsafe extern "C" fn(i32),
    pub orient_state: unsafe extern "C" fn() -> i32,
    pub report_orient_faults: unsafe extern "C" fn(),
    pub synch_di: unsafe extern "C" fn(i32) -> i32,
    pub spindle_count: unsafe extern "C" fn() -> i32,
    pub now: unsafe extern "C" fn() -> f64,
    pub interp_get: unsafe extern "C" fn() -> *mut c_void,
    pub interp_line_number: unsafe extern "C" fn() -> i32,
    pub interp_clear: unsafe extern "C" fn(),
    pub command_type: unsafe extern "C" fn(*mut c_void) -> i32,
    pub command_now: unsafe extern "C" fn(*mut c_void) -> i32,
    pub log_line: unsafe extern "C" fn(*const c_char),
}

extern "C" {
    fn fork() -> i32;
    fn execvp(file: *const c_char, argv: *const *const c_char) -> i32;
    fn _exit(code: c_int) -> !;
    fn waitpid(pid: i32, status: *mut i32, options: i32) -> i32;
    fn kill(pid: i32, sig: i32) -> i32;
}

fn is_space(c: u8) -> bool {
    c == b' ' || c == b'\t' || c == b'\n' || c == 0x0b || c == 0x0c || c == b'\r'
}

unsafe fn stepping_ok(e: &TaskExecEnv) -> bool {
    if *e.stepping != 0 {
        if *e.stepping_wait == 0 {
            *e.stepping_wait = 1;
            *e.stepped_line = *e.current_line;
            true
        } else {
            *e.current_line == *e.stepped_line
        }
    } else {
        true
    }
}

/// `emcTaskCheckPreconditions`: map a command type to the waiting state.
fn check_preconditions(cmd_type: i32, now: i32) -> i32 {
    match cmd_type {
        EMC_OPERATOR_ERROR_TYPE
        | EMC_OPERATOR_TEXT_TYPE
        | EMC_OPERATOR_DISPLAY_TYPE
        | EMC_SYSTEM_CMD_TYPE
        | EMC_TRAJ_PROBE_TYPE
        | EMC_TRAJ_RIGID_TAP_TYPE
        | EMC_TRAJ_CLEAR_PROBE_TRIPPED_FLAG_TYPE
        | EMC_AUX_INPUT_WAIT_TYPE
        | EMC_SPINDLE_WAIT_ORIENT_COMPLETE_TYPE => EXEC_WAIT_MOTION_AND_IO,

        EMC_TRAJ_LINEAR_MOVE_TYPE
        | EMC_TRAJ_CIRCULAR_MOVE_TYPE
        | EMC_TRAJ_SET_VELOCITY_TYPE
        | EMC_TRAJ_SET_ACCELERATION_TYPE
        | EMC_TRAJ_SET_TERM_COND_TYPE
        | EMC_TRAJ_SET_SPINDLESYNC_TYPE
        | EMC_TRAJ_SET_FO_ENABLE_TYPE
        | EMC_TRAJ_SET_FH_ENABLE_TYPE
        | EMC_TRAJ_SET_SO_ENABLE_TYPE => EXEC_WAIT_IO,

        EMC_TRAJ_SET_OFFSET_TYPE
        | EMC_TRAJ_SET_G5X_TYPE
        | EMC_TRAJ_SET_G92_TYPE
        | EMC_TRAJ_SET_ROTATION_TYPE => EXEC_WAIT_MOTION,

        EMC_TOOL_LOAD_TYPE
        | EMC_TOOL_UNLOAD_TYPE
        | EMC_TOOL_START_CHANGE_TYPE
        | EMC_COOLANT_MIST_ON_TYPE
        | EMC_COOLANT_MIST_OFF_TYPE
        | EMC_COOLANT_FLOOD_ON_TYPE
        | EMC_COOLANT_FLOOD_OFF_TYPE
        | EMC_SPINDLE_SPEED_TYPE
        | EMC_SPINDLE_ON_TYPE
        | EMC_SPINDLE_OFF_TYPE
        | EMC_SPINDLE_ORIENT_TYPE => EXEC_WAIT_MOTION_AND_IO,

        EMC_TOOL_PREPARE_TYPE | EMC_LUBE_ON_TYPE | EMC_LUBE_OFF_TYPE => EXEC_WAIT_IO,

        EMC_TOOL_LOAD_TOOL_TABLE_TYPE | EMC_TOOL_SET_OFFSET_TYPE => EXEC_WAIT_MOTION_AND_IO,

        EMC_TOOL_SET_NUMBER_TYPE => EXEC_WAIT_IO,

        EMC_TASK_PLAN_PAUSE_TYPE
        | EMC_TASK_PLAN_OPTIONAL_STOP_TYPE
        | EMC_TASK_PLAN_END_TYPE
        | EMC_TASK_PLAN_INIT_TYPE
        | EMC_TASK_PLAN_RUN_TYPE
        | EMC_TASK_PLAN_SYNCH_TYPE
        | EMC_TASK_PLAN_EXECUTE_TYPE
        | EMC_TRAJ_DELAY_TYPE => EXEC_WAIT_MOTION_AND_IO,

        EMC_MOTION_SET_AOUT_TYPE | EMC_MOTION_SET_DOUT_TYPE => {
            if now != 0 {
                EXEC_WAIT_MOTION
            } else {
                EXEC_DONE
            }
        }
        EMC_MOTION_ADAPTIVE_TYPE => EXEC_WAIT_MOTION,
        EMC_EXEC_PLUGIN_CALL_TYPE | EMC_IO_PLUGIN_CALL_TYPE => EXEC_DONE,
        _ => EXEC_ERROR,
    }
}

/// `emcTaskCheckPostconditions`.
fn check_postconditions(cmd_type: i32) -> i32 {
    match cmd_type {
        EMC_OPERATOR_ERROR_TYPE | EMC_OPERATOR_TEXT_TYPE | EMC_OPERATOR_DISPLAY_TYPE => EXEC_DONE,
        EMC_SYSTEM_CMD_TYPE => EXEC_WAIT_SYSTEM_CMD,
        EMC_TRAJ_LINEAR_MOVE_TYPE
        | EMC_TRAJ_CIRCULAR_MOVE_TYPE
        | EMC_TRAJ_SET_VELOCITY_TYPE
        | EMC_TRAJ_SET_ACCELERATION_TYPE
        | EMC_TRAJ_SET_TERM_COND_TYPE
        | EMC_TRAJ_SET_SPINDLESYNC_TYPE
        | EMC_TRAJ_SET_OFFSET_TYPE
        | EMC_TRAJ_SET_G5X_TYPE
        | EMC_TRAJ_SET_G92_TYPE
        | EMC_TRAJ_SET_ROTATION_TYPE
        | EMC_TRAJ_PROBE_TYPE
        | EMC_TRAJ_RIGID_TAP_TYPE
        | EMC_TRAJ_CLEAR_PROBE_TRIPPED_FLAG_TYPE
        | EMC_TRAJ_SET_TELEOP_ENABLE_TYPE
        | EMC_TRAJ_SET_FO_ENABLE_TYPE
        | EMC_TRAJ_SET_FH_ENABLE_TYPE
        | EMC_TRAJ_SET_SO_ENABLE_TYPE => EXEC_DONE,
        EMC_TOOL_PREPARE_TYPE
        | EMC_TOOL_LOAD_TYPE
        | EMC_TOOL_UNLOAD_TYPE
        | EMC_TOOL_LOAD_TOOL_TABLE_TYPE
        | EMC_TOOL_START_CHANGE_TYPE
        | EMC_TOOL_SET_OFFSET_TYPE
        | EMC_TOOL_SET_NUMBER_TYPE
        | EMC_SPINDLE_SPEED_TYPE
        | EMC_SPINDLE_ON_TYPE
        | EMC_SPINDLE_OFF_TYPE
        | EMC_SPINDLE_ORIENT_TYPE
        | EMC_COOLANT_MIST_ON_TYPE
        | EMC_COOLANT_MIST_OFF_TYPE
        | EMC_COOLANT_FLOOD_ON_TYPE
        | EMC_COOLANT_FLOOD_OFF_TYPE
        | EMC_LUBE_ON_TYPE
        | EMC_LUBE_OFF_TYPE => EXEC_DONE,
        EMC_TASK_PLAN_RUN_TYPE
        | EMC_TASK_PLAN_PAUSE_TYPE
        | EMC_TASK_PLAN_END_TYPE
        | EMC_TASK_PLAN_INIT_TYPE
        | EMC_TASK_PLAN_SYNCH_TYPE
        | EMC_TASK_PLAN_EXECUTE_TYPE
        | EMC_TASK_PLAN_OPTIONAL_STOP_TYPE => EXEC_DONE,
        EMC_SPINDLE_WAIT_ORIENT_COMPLETE_TYPE => EXEC_WAIT_SPINDLE_ORIENTED,
        EMC_TRAJ_DELAY_TYPE | EMC_AUX_INPUT_WAIT_TYPE => EXEC_WAIT_DELAY,
        EMC_MOTION_SET_AOUT_TYPE
        | EMC_MOTION_SET_DOUT_TYPE
        | EMC_MOTION_ADAPTIVE_TYPE
        | EMC_EXEC_PLUGIN_CALL_TYPE
        | EMC_IO_PLUGIN_CALL_TYPE => EXEC_DONE,
        _ => EXEC_DONE,
    }
}

/// `while (il->len() > 0) { cmd = il->get(); ... }` for the operator-error
/// messages in checkInterpList. The C++ wrapper pops each message and calls
/// back into C++ for display; here only the classification is provided for
/// callers that need it.
#[no_mangle]
pub extern "C" fn rust_task_check_preconditions(cmd_type: i32, now: i32) -> i32 {
    check_preconditions(cmd_type, now)
}

#[no_mangle]
pub extern "C" fn rust_task_check_postconditions(cmd_type: i32) -> i32 {
    check_postconditions(cmd_type)
}

/// `argvize`: split a command string in place. `dst` receives the NUL
/// terminated copy (truncated to `dst_len-1`); `argv` receives pointers into
/// `dst` and is terminated with NULL. Returns argc.
#[no_mangle]
pub unsafe extern "C" fn rust_task_argvize(
    src: *const c_char,
    dst: *mut c_char,
    dst_len: i32,
    argv: *mut *mut c_char,
    argv_len: i32,
) -> i32 {
    if dst.is_null() || dst_len <= 0 {
        return 0;
    }
    let d = dst as *mut u8;
    let len = dst_len as usize;
    let mut i = 0usize;
    if !src.is_null() {
        while i + 1 < len {
            let c = *(src as *const u8).add(i);
            *d.add(i) = c;
            if c == 0 {
                break;
            }
            i += 1;
        }
    }
    *d.add(i) = 0;

    let mut argc: i32 = 0;
    let max_argv = if argv_len > 0 { argv_len as usize } else { 0 };
    let mut inquote = false;
    let mut looking = true;
    let mut p = 0usize;
    while p < len {
        let c = *d.add(p);
        if c == 0 {
            break;
        }
        if c == b'"' {
            *d.add(p) = 0;
            if inquote {
                inquote = false;
                looking = true;
            } else {
                inquote = true;
            }
        } else if is_space(c) && !inquote {
            looking = true;
            *d.add(p) = 0;
        } else if looking {
            looking = false;
            if !argv.is_null() && (argc as usize) < max_argv {
                *argv.add(argc as usize) = dst.add(p);
            }
            argc += 1;
        }
        p += 1;
    }
    if !argv.is_null() && max_argv > 0 {
        let term = if (argc as usize) < max_argv {
            argc as usize
        } else {
            max_argv - 1
        };
        *argv.add(term) = ptr::null_mut();
    }
    argc
}

/// `emcSystemCmd`: fork/execvp the parsed command. `*pid` mirrors the C++
/// `emcSystemCmdPid` variable (0 = none).
#[no_mangle]
pub unsafe extern "C" fn rust_task_system_cmd(
    s: *mut c_char,
    pid: *mut i32,
    _debug: i32,
) -> i32 {
    if s.is_null() || pid.is_null() {
        return -1;
    }
    let p = fork();
    if p == -1 {
        return -1;
    }
    if p == 0 {
        let mut buf = [0u8; EMC_SYSTEM_CMD_LEN];
        let mut argv: [*mut c_char; MAX_ARGV] = [ptr::null_mut(); MAX_ARGV];
        rust_task_argvize(
            s,
            buf.as_mut_ptr() as *mut c_char,
            EMC_SYSTEM_CMD_LEN as i32,
            argv.as_mut_ptr(),
            MAX_ARGV as i32,
        );
        if argv[0].is_null() {
            _exit(127);
        }
        execvp(argv[0], argv.as_ptr() as *const *const c_char);
        _exit(127);
    }
    *pid = p;
    0
}

fn wifexited(status: i32) -> bool {
    (status & 0x7f) == 0
}

fn wexitstatus(status: i32) -> i32 {
    (status >> 8) & 0xff
}

fn wifsignaled(status: i32) -> bool {
    ((status & 0x7f) + 1) as i8 >> 1 > 0
}

fn wifstopped(status: i32) -> bool {
    (status & 0xff) == 0x7f
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_execute(env: *mut TaskExecEnv) -> i32 {
    if env.is_null() {
        return -1;
    }
    // Snapshot callback pointers. A nested C++ call can refill the shared
    // environment, but its status fields must still be read through pointers.
    let e = &env.read();
    let mut retval = 0i32;

    // first check for an abandoned system command and abort it
    let pid = *e.system_cmd_pid;
    if pid != 0 && *e.exec_state != EXEC_WAIT_SYSTEM_CMD {
        kill(pid, SIGINT);
        *e.system_cmd_pid = 0;
    }

    match *e.exec_state {
        EXEC_ERROR => {
            let _ = (e.task_abort)();
            let _ = (e.io_abort)(ABORT_TASK_EXEC_ERROR);
            let n = (e.spindle_count)();
            let mut s = 0i32;
            while s < n {
                let _ = (e.spindle_abort)(s);
                s += 1;
            }
            (e.mdi_abort)();
            let _ = (e.plan_close)();
            let _ = (e.plan_reset)();
            *e.task_command = ptr::null_mut();
            (e.interp_clear)();
            (e.abort_cleanup)(ABORT_TASK_EXEC_ERROR);
            *e.current_line = 0;
            *e.interp_state = INTERP_IDLE;
            *e.exec_state = EXEC_DONE;
            *e.stepping = 0;
            *e.stepping_wait = 0;
            (e.queue_synch)();
            retval = -1;
        }
        EXEC_DONE => {
            if stepping_ok(e) && !*e.queue_full && *e.interp_state != INTERP_PAUSED {
                if (*e.task_command).is_null() {
                    let cmd = (e.interp_get)();
                    *e.task_command = cmd;
                    if !cmd.is_null() {
                        *e.task_eager = 1;
                        *e.current_line = (e.interp_line_number)();
                        *e.call_level = (e.plan_level)();
                        let line = *e.current_line;
                        (e.set_motion_id)(line);
                        if *e.queue_full {
                            *e.exec_state = EXEC_WAIT_MOTION_QUEUE;
                        } else {
                            let ctype = (e.command_type)(cmd);
                            let now = (e.command_now)(cmd);
                            *e.exec_state = check_preconditions(ctype, now);
                        }
                    }
                } else {
                    let cmd = *e.task_command;
                    if (e.issue_command)(cmd) != 0 {
                        *e.exec_state = EXEC_ERROR;
                        retval = -1;
                    } else {
                        let ctype = (e.command_type)(cmd);
                        *e.exec_state = check_postconditions(ctype);
                        *e.task_eager = 1;
                    }
                    *e.task_command = ptr::null_mut();
                }
            }
        }
        EXEC_WAIT_MOTION_QUEUE => {
            if stepping_ok(e) && !*e.queue_full {
                if !(*e.task_command).is_null() {
                    let cmd = *e.task_command;
                    let ctype = (e.command_type)(cmd);
                    let now = (e.command_now)(cmd);
                    *e.exec_state = check_preconditions(ctype, now);
                    *e.task_eager = 1;
                } else {
                    *e.exec_state = EXEC_DONE;
                    *e.task_eager = 1;
                }
            }
        }
        EXEC_WAIT_MOTION => {
            if stepping_ok(e) {
                if *e.motion_status == RCS_ERROR {
                    *e.exec_state = EXEC_ERROR;
                } else if *e.motion_status == RCS_DONE {
                    *e.exec_state = EXEC_DONE;
                    *e.task_eager = 1;
                }
            }
        }
        EXEC_WAIT_IO => {
            if stepping_ok(e) {
                if *e.io_status == RCS_ERROR {
                    *e.exec_state = EXEC_ERROR;
                } else if *e.io_status == RCS_DONE {
                    *e.exec_state = EXEC_DONE;
                    *e.task_eager = 1;
                }
            }
        }
        EXEC_WAIT_MOTION_AND_IO => {
            if stepping_ok(e) {
                if *e.motion_status == RCS_ERROR {
                    *e.exec_state = EXEC_ERROR;
                } else if *e.io_status == RCS_ERROR {
                    *e.exec_state = EXEC_ERROR;
                } else if *e.motion_status == RCS_DONE && *e.io_status == RCS_DONE {
                    *e.exec_state = EXEC_DONE;
                    *e.task_eager = 1;
                }
            }
        }
        EXEC_WAIT_SPINDLE_ORIENTED => {
            if stepping_ok(e) {
                let state = (e.orient_state)();
                match state {
                    ORIENT_NONE | ORIENT_COMPLETE => {
                        *e.exec_state = EXEC_DONE;
                        *e.delay_left = 0.0;
                        *e.task_eager = 1;
                        (e.log_line)(c"wait for orient complete: nothing to do".as_ptr());
                    }
                    ORIENT_IN_PROGRESS => {
                        let now = (e.now)();
                        let timeout = *e.task_exec_delay_timeout;
                        *e.delay_left = timeout - now;
                        if now >= timeout {
                            *e.exec_state = EXEC_ERROR;
                            *e.delay_left = 0.0;
                            *e.task_eager = 1;
                            (e.operator_error_text)(
                                c"wait for orient complete: TIMED OUT".as_ptr(),
                            );
                        }
                    }
                    ORIENT_FAULTED => {
                        *e.exec_state = EXEC_ERROR;
                        *e.delay_left = 0.0;
                        *e.task_eager = 1;
                        (e.report_orient_faults)();
                    }
                    _ => {}
                }
            }
        }
        EXEC_WAIT_DELAY => {
            if stepping_ok(e) {
                let now = (e.now)();
                let timeout = *e.task_exec_delay_timeout;
                *e.delay_left = timeout - now;
                if now >= timeout {
                    *e.exec_state = EXEC_DONE;
                    *e.delay_left = 0.0;
                    if *e.input_timeout {
                        *e.input_timeout = true;
                    }
                    *e.task_eager = 1;
                }
                if *e.aux_input_wait_index >= 0 {
                    let idx = *e.aux_input_wait_index;
                    match *e.aux_input_wait_type {
                        WAIT_MODE_HIGH => {
                            if (e.synch_di)(idx) != 0 {
                                *e.input_timeout = false;
                                *e.aux_input_wait_index = -1;
                                *e.exec_state = EXEC_DONE;
                                *e.delay_left = 0.0;
                            }
                        }
                        WAIT_MODE_RISE => {
                            if (e.synch_di)(idx) == 0 {
                                *e.aux_input_wait_type = WAIT_MODE_HIGH;
                            }
                        }
                        WAIT_MODE_LOW => {
                            if (e.synch_di)(idx) == 0 {
                                *e.input_timeout = false;
                                *e.aux_input_wait_index = -1;
                                *e.exec_state = EXEC_DONE;
                                *e.delay_left = 0.0;
                            }
                        }
                        WAIT_MODE_FALL => {
                            if (e.synch_di)(idx) != 0 {
                                *e.aux_input_wait_type = WAIT_MODE_LOW;
                            }
                        }
                        WAIT_MODE_IMMEDIATE => {
                            *e.input_timeout = false;
                            *e.aux_input_wait_index = -1;
                            *e.exec_state = EXEC_DONE;
                            *e.delay_left = 0.0;
                        }
                        _ => {
                            (e.operator_error_text)(c"Unknown Wait Mode".as_ptr());
                        }
                    }
                }
            }
        }
        EXEC_WAIT_SYSTEM_CMD => {
            if stepping_ok(e) {
                if *e.system_cmd_pid == 0 {
                    *e.exec_state = EXEC_DONE;
                } else {
                    let mut status: c_int = 0;
                    let child = waitpid(*e.system_cmd_pid, &mut status, WNOHANG);
                    if child == 0 {
                        // child still executing
                    } else if child == -1 {
                        *e.system_cmd_pid = 0;
                        *e.exec_state = EXEC_ERROR;
                    } else if *e.system_cmd_pid != child {
                        *e.system_cmd_pid = 0;
                        *e.exec_state = EXEC_ERROR;
                    } else if wifexited(status) {
                        if wexitstatus(status) == 0 {
                            *e.system_cmd_pid = 0;
                            *e.exec_state = EXEC_DONE;
                            *e.task_eager = 1;
                        } else {
                            *e.system_cmd_pid = 0;
                            *e.exec_state = EXEC_ERROR;
                        }
                    } else if wifsignaled(status) {
                        *e.system_cmd_pid = 0;
                        *e.exec_state = EXEC_ERROR;
                    } else if wifstopped(status) {
                        // child is currently traced, keep waiting
                    } else {
                        *e.system_cmd_pid = 0;
                        *e.exec_state = EXEC_ERROR;
                    }
                }
            }
        }
        _ => {
            retval = -1;
        }
    }
    retval
}

/// C++-owned state and callbacks for the task mode/state machine
/// (emctask.cc).
#[repr(C)]
pub struct TaskCtlEnv {
    pub mdi_or_auto: *mut i32,
    pub task_mode: *mut i32,
    pub task_state: *mut i32,
    pub task_interp_state: *mut i32,
    pub task_exec_state: *mut i32,
    pub task_paused: *mut i32,
    pub task_motion_line: *mut i32,
    pub task_read_line: *mut i32,
    pub task_command: *mut c_char,
    pub task_call_level: *mut i32,
    pub task_file: *mut c_char,
    pub task_active_gcodes: *mut i32,
    pub task_active_mcodes: *mut i32,
    pub task_active_settings: *mut f64,
    pub task_optional_stop: *mut bool,
    pub task_block_delete: *mut bool,
    pub task_heartbeat: *mut i32,
    pub motion_mode: *mut i32,
    pub motion_enabled: *mut bool,
    pub motion_spindles: *mut i32,
    pub motion_joints: *mut i32,
    pub motion_id: *mut i32,
    pub motion_tag: *mut c_void,
    pub io_estop: *mut i32,
    pub emc_task_command: *mut *mut c_void,
    pub stepping: *mut i32,
    pub stepping_wait: *mut i32,

    pub jogging_is_active: unsafe extern "C" fn() -> i32,
    pub all_homed: unsafe extern "C" fn() -> i32,
    pub operator_error_text: unsafe extern "C" fn(*const c_char),
    pub traj_set_mode: unsafe extern "C" fn(i32) -> i32,
    pub plan_synch: unsafe extern "C" fn() -> i32,
    pub motion_abort: unsafe extern "C" fn() -> i32,
    pub spindle_abort: unsafe extern "C" fn(i32) -> i32,
    pub joint_disable: unsafe extern "C" fn(i32) -> i32,
    pub traj_disable: unsafe extern "C" fn() -> i32,
    pub io_abort: unsafe extern "C" fn(i32) -> i32,
    pub lube_off: unsafe extern "C" fn() -> i32,
    pub joint_unhome: unsafe extern "C" fn(i32) -> i32,
    pub abort_cleanup: unsafe extern "C" fn(i32),
    pub traj_enable: unsafe extern "C" fn() -> i32,
    pub joint_enable: unsafe extern "C" fn(i32) -> i32,
    pub lube_on: unsafe extern "C" fn() -> i32,
    pub aux_estop_off: unsafe extern "C" fn() -> i32,
    pub aux_estop_on: unsafe extern "C" fn() -> i32,
    pub plan_close: unsafe extern "C" fn() -> i32,
    pub plan_reset: unsafe extern "C" fn() -> i32,
    pub interp_list_clear: unsafe extern "C" fn(),
    pub queue_synch: unsafe extern "C" fn(),
    pub restore_from_tag: unsafe extern "C" fn(*const c_void) -> i32,
    pub interp_file: unsafe extern "C" fn(*mut c_char),
    pub interp_active_modes:
        unsafe extern "C" fn(*mut i32, *mut i32, *mut f64, *const c_void) -> i32,
    pub interp_active_g_codes: unsafe extern "C" fn(*mut i32),
    pub interp_active_m_codes: unsafe extern "C" fn(*mut i32),
    pub interp_active_settings: unsafe extern "C" fn(*mut f64),
    pub optional_stop: unsafe extern "C" fn() -> i32,
    pub block_delete: unsafe extern "C" fn() -> i32,
}

fn determine_mode(traj_mode: i32, mdi_or_auto: i32) -> i32 {
    if traj_mode == TRAJ_MODE_FREE || traj_mode == TRAJ_MODE_TELEOP {
        TASK_MODE_MANUAL
    } else {
        mdi_or_auto
    }
}

fn determine_state(io_estop: i32, traj_enabled: bool) -> i32 {
    if io_estop != 0 {
        TASK_STATE_ESTOP
    } else if !traj_enabled {
        TASK_STATE_ESTOP_RESET
    } else {
        TASK_STATE_ON
    }
}

#[no_mangle]
pub extern "C" fn rust_task_determine_mode(traj_mode: i32, mdi_or_auto: i32) -> i32 {
    determine_mode(traj_mode, mdi_or_auto)
}

#[no_mangle]
pub extern "C" fn rust_task_determine_state(io_estop: i32, traj_enabled: i32) -> i32 {
    determine_state(io_estop, traj_enabled != 0)
}

unsafe fn task_abort_ctl(e: &TaskCtlEnv) -> i32 {
    let _ = (e.motion_abort)();
    *e.emc_task_command = ptr::null_mut();
    (e.interp_list_clear)();
    *e.task_interp_state = TASK_INTERP_IDLE;
    *e.task_exec_state = TASK_EXEC_DONE;
    *e.task_paused = 0;
    *e.task_motion_line = 0;
    *e.task_read_line = 0;
    *e.task_command = 0;
    *e.task_call_level = 0;
    *e.stepping = 0;
    *e.stepping_wait = 0;
    (e.queue_synch)();
    let _ = (e.plan_close)();
    let _ = (e.plan_reset)();
    0
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_abort(env: *mut TaskCtlEnv) -> i32 {
    if env.is_null() {
        return -1;
    }
    task_abort_ctl(&env.read())
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_state_restore(env: *mut TaskCtlEnv) -> i32 {
    if env.is_null() {
        return -1;
    }
    let e = &env.read();
    if *e.task_mode == TASK_MODE_AUTO {
        (e.restore_from_tag)(e.motion_tag as *const c_void)
    } else {
        0
    }
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_set_mode(env: *mut TaskCtlEnv, mode: i32) -> i32 {
    if env.is_null() {
        return -1;
    }
    let e = &env.read();
    if (e.jogging_is_active)() != 0 {
        (e.operator_error_text)(c"Ignoring task mode change while jogging".as_ptr());
        return 0;
    }
    match mode {
        TASK_MODE_MANUAL => {
            if (e.all_homed)() != 0 {
                (e.traj_set_mode)(TRAJ_MODE_TELEOP);
            } else {
                (e.traj_set_mode)(TRAJ_MODE_FREE);
            }
            *e.mdi_or_auto = TASK_MODE_AUTO;
        }
        TASK_MODE_MDI => {
            (e.traj_set_mode)(TRAJ_MODE_COORD);
            task_abort_ctl(e);
            let _ = (e.plan_synch)();
            *e.mdi_or_auto = TASK_MODE_MDI;
        }
        TASK_MODE_AUTO => {
            (e.traj_set_mode)(TRAJ_MODE_COORD);
            task_abort_ctl(e);
            let _ = (e.plan_synch)();
            *e.mdi_or_auto = TASK_MODE_AUTO;
        }
        _ => return -1,
    }
    0
}

unsafe fn abort_spindles(e: &TaskCtlEnv) {
    let n = *e.motion_spindles;
    let mut s = 0i32;
    while s < n {
        let _ = (e.spindle_abort)(s);
        s += 1;
    }
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_set_state(env: *mut TaskCtlEnv, state: i32) -> i32 {
    if env.is_null() {
        return -1;
    }
    let e = &env.read();
    match state {
        TASK_STATE_OFF => {
            let _ = (e.motion_abort)();
            abort_spindles(e);
            let n = *e.motion_joints;
            let mut t = 0i32;
            while t < n {
                let _ = (e.joint_disable)(t);
                t += 1;
            }
            let _ = (e.traj_disable)();
            let _ = (e.io_abort)(ABORT_TASK_STATE_OFF);
            let _ = (e.lube_off)();
            task_abort_ctl(e);
            let _ = (e.joint_unhome)(-2);
            (e.abort_cleanup)(ABORT_TASK_STATE_OFF);
            let _ = (e.plan_synch)();
        }
        TASK_STATE_ON => {
            let _ = (e.traj_enable)();
            let n = *e.motion_joints;
            let mut t = 0i32;
            while t < n {
                let _ = (e.joint_enable)(t);
                t += 1;
            }
            let _ = (e.lube_on)();
        }
        TASK_STATE_ESTOP_RESET => {
            let _ = (e.aux_estop_off)();
            let _ = (e.lube_off)();
            task_abort_ctl(e);
            let _ = (e.io_abort)(ABORT_TASK_STATE_ESTOP_RESET);
            abort_spindles(e);
            (e.abort_cleanup)(ABORT_TASK_STATE_ESTOP_RESET);
            let _ = (e.plan_synch)();
        }
        TASK_STATE_ESTOP => {
            let _ = (e.motion_abort)();
            abort_spindles(e);
            let _ = (e.aux_estop_on)();
            let n = *e.motion_joints;
            let mut t = 0i32;
            while t < n {
                let _ = (e.joint_disable)(t);
                t += 1;
            }
            let _ = (e.traj_disable)();
            let _ = (e.lube_off)();
            task_abort_ctl(e);
            let _ = (e.io_abort)(ABORT_TASK_STATE_ESTOP);
            abort_spindles(e);
            let _ = (e.joint_unhome)(-2);
            (e.abort_cleanup)(ABORT_TASK_STATE_ESTOP);
            let _ = (e.plan_synch)();
        }
        _ => return -1,
    }
    0
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_update_state(env: *mut TaskCtlEnv) -> i32 {
    if env.is_null() {
        return -1;
    }
    let e = &env.read();
    *e.task_mode = determine_mode(*e.motion_mode, *e.mdi_or_auto);
    let old_state = *e.task_state;
    let new_state = determine_state(*e.io_estop, *e.motion_enabled);
    *e.task_state = new_state;

    if old_state == TASK_STATE_ON && old_state != new_state {
        task_abort_ctl(e);
        abort_spindles(e);
        let _ = (e.io_abort)(ABORT_TASK_STATE_NOT_ON);
        (e.abort_cleanup)(ABORT_TASK_STATE_NOT_ON);
    }

    if *e.motion_id > 0 {
        *e.task_motion_line = *e.motion_id;
    }
    (e.interp_file)(e.task_file);

    let mut res_state = INTERP_ERROR;
    if *e.task_interp_state != TASK_INTERP_IDLE {
        res_state = (e.interp_active_modes)(
            e.task_active_gcodes,
            e.task_active_mcodes,
            e.task_active_settings,
            e.motion_tag as *const c_void,
        );
    }
    if *e.task_mode != TASK_MODE_AUTO || res_state == INTERP_ERROR {
        (e.interp_active_g_codes)(e.task_active_gcodes);
        (e.interp_active_m_codes)(e.task_active_mcodes);
        (e.interp_active_settings)(e.task_active_settings);
    }

    *e.task_optional_stop = (e.optional_stop)() != 0;
    *e.task_block_delete = (e.block_delete)() != 0;
    *e.task_heartbeat = (*e.task_heartbeat).wrapping_add(1);
    0
}

/// C++-owned state and callbacks for readahead / MDI helper flows
/// (checkInterpList, readahead_reading/waiting, mdi_execute_*).
#[repr(C)]
pub struct TaskPlanEnv {
    pub interp_state: *mut i32,
    pub exec_state: *mut i32,
    pub read_line: *mut i32,
    pub motion_line: *mut i32,
    pub task_command: *mut c_char,
    pub task_queued_mdi: *mut i32,
    pub motion_queue: *mut i32,
    pub io_status: *mut i32,
    pub program_start_line: *mut i32,
    pub mdi_level: *mut i32,
    pub mdi_next: *mut i32,
    pub mdi_wait: *mut i32,
    pub emc_task_command: *mut *mut c_void,
    pub taskplanopen: *mut i32,
    pub interp_max_len: *mut i32,

    pub plan_is_wait: unsafe extern "C" fn() -> i32,
    pub plan_clear_wait: unsafe extern "C" fn() -> i32,
    pub plan_read: unsafe extern "C" fn() -> i32,
    pub plan_line: unsafe extern "C" fn() -> i32,
    pub plan_command: unsafe extern "C" fn(*mut c_char) -> i32,
    pub plan_execute_null: unsafe extern "C" fn() -> i32,
    pub plan_set_wait: unsafe extern "C" fn() -> i32,
    pub plan_synch: unsafe extern "C" fn() -> i32,
    pub plan_close: unsafe extern "C" fn() -> i32,
    pub plan_reset: unsafe extern "C" fn() -> i32,
    pub plan_level: unsafe extern "C" fn() -> i32,
    pub queue_synch: unsafe extern "C" fn(),
    pub interp_list_len: unsafe extern "C" fn() -> i32,
    pub interp_list_get: unsafe extern "C" fn() -> *mut c_void,
    pub interp_list_clear: unsafe extern "C" fn(),
    pub mdi_queue_len: unsafe extern "C" fn() -> i32,
    pub mdi_queue_pop_to_interp: unsafe extern "C" fn() -> i32,
    pub mdi_queue_clear: unsafe extern "C" fn() -> i32,
    pub mdi_queue_empty_execute: unsafe extern "C" fn(),
    pub mdi_abort_log: unsafe extern "C" fn(i32),
    pub mdi_done_log: unsafe extern "C" fn(*const c_char),
    pub operator_error_from_msg: unsafe extern "C" fn(*mut c_void),
    pub abort_cleanup_msg: unsafe extern "C" fn(i32, *const c_char),
    pub command_type: unsafe extern "C" fn(*mut c_void) -> i32,
    pub current_command_type: unsafe extern "C" fn() -> i32,
    pub canon_update_end_point: unsafe extern "C" fn(),
}

unsafe fn check_interp_list(e: &TaskPlanEnv) -> i32 {
    loop {
        if (e.interp_list_len)() <= 0 {
            break;
        }
        let cmd = (e.interp_list_get)();
        if cmd.is_null() {
            break;
        }
        if (e.command_type)(cmd) == EMC_OPERATOR_ERROR_TYPE {
            (e.operator_error_from_msg)(cmd);
        }
    }
    0
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_check_interp_list(env: *mut TaskPlanEnv) -> i32 {
    if env.is_null() {
        return 0;
    }
    check_interp_list(&env.read())
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_readahead_reading(env: *mut TaskPlanEnv) {
    if env.is_null() {
        return;
    }
    let e = &env.read();
    let max = *e.interp_max_len;
    if (e.interp_list_len)() > max {
        return;
    }
    let mut count = 0i32;
    loop {
        if (e.plan_is_wait)() != 0 {
            if (e.interp_list_len)() == 0
                && (*e.emc_task_command).is_null()
                && *e.exec_state == EXEC_DONE
            {
                let _ = (e.plan_clear_wait)();
            }
            break;
        }
        let read_ret = (e.plan_read)();
        if read_ret > INTERP_MIN_ERROR
            || read_ret == INTERP_ENDFILE
            || read_ret == INTERP_EXIT
            || read_ret == INTERP_EXECUTE_FINISH
        {
            *e.interp_state = TASK_INTERP_WAITING;
            break;
        }
        *e.read_line = (e.plan_line)();
        let _ = (e.plan_command)(e.task_command);
        let exec_ret = (e.plan_execute_null)();
        *e.read_line = (e.plan_line)();

        if exec_ret > INTERP_MIN_ERROR {
            *e.interp_state = TASK_INTERP_WAITING;
            (e.interp_list_clear)();
            (e.abort_cleanup_msg)(ABORT_INTERPRETER_ERROR, c"interpreter error".as_ptr());
        } else if exec_ret == -1 || exec_ret == INTERP_EXIT {
            *e.interp_state = TASK_INTERP_WAITING;
        } else if exec_ret == INTERP_EXECUTE_FINISH {
            let _ = (e.plan_set_wait)();
            (e.queue_synch)();
        } else if exec_ret != 0 {
            *e.interp_state = TASK_INTERP_WAITING;
            *e.motion_line = 0;
            *e.read_line = 0;
        }

        if *e.program_start_line != 0
            && (e.plan_level)() == 0
            && (*e.program_start_line < 0
                || (e.plan_line)() <= *e.program_start_line)
        {
            if check_interp_list(e) != 0 {
                *e.interp_state = TASK_INTERP_WAITING;
            }
            (e.interp_list_clear)();
        }

        if *e.read_line < *e.program_start_line && (e.plan_level)() == 0 {
            (e.canon_update_end_point)();
            if *e.read_line + 1 == *e.program_start_line && (e.plan_level)() == 0 {
                let _ = (e.plan_synch)();
                *e.program_start_line = 0;
            }
        }

        if count >= max { break; }
        count += 1;
        if !(*e.interp_state == TASK_INTERP_READING
            && (e.interp_list_len)() <= ((max as i64 * 2) / 3) as i32)
        {
            break;
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_readahead_waiting(env: *mut TaskPlanEnv) {
    if env.is_null() {
        return;
    }
    let e = &env.read();
    if (e.interp_list_len)() == 0
        && (*e.emc_task_command).is_null()
        && *e.motion_queue == 0
        && *e.io_status == RCS_DONE
    {
        let was_open = *e.taskplanopen;
        if was_open != 0 {
            let _ = (e.plan_close)();
            (e.queue_synch)();
        } else {
            *e.interp_state = TASK_INTERP_IDLE;
        }
        *e.read_line = 0;
    }
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_mdi_execute_abort(env: *mut TaskPlanEnv) {
    if env.is_null() {
        return;
    }
    let e = &env.read();
    if *e.mdi_wait != 0 || *e.mdi_next != 0 {
        let _ = (e.plan_reset)();
    }
    *e.mdi_level = -1;
    *e.mdi_wait = 0;
    *e.mdi_next = 0;
    let queued = (e.mdi_queue_clear)();
    if queued > 0 {
        (e.mdi_abort_log)(queued);
    }
    *e.task_queued_mdi = 0;
    *e.interp_state = TASK_INTERP_IDLE;
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_mdi_execute_hook(env: *mut TaskPlanEnv) {
    if env.is_null() {
        return;
    }
    let e = &env.read();
    if *e.mdi_wait != 0 && (e.plan_is_wait)() != 0 {
        if (e.interp_list_len)() == 0
            && (*e.emc_task_command).is_null()
            && *e.exec_state == EXEC_DONE
        {
            let _ = (e.plan_clear_wait)();
            *e.mdi_wait = 0;
        } else {
            return;
        }
    }

    if *e.mdi_level < 0
        && *e.mdi_wait == 0
        && (e.mdi_queue_len)() > 0
        && (e.interp_list_len)() == 0
        && (*e.emc_task_command).is_null()
    {
        let remaining = (e.mdi_queue_pop_to_interp)();
        *e.task_queued_mdi = remaining;
        return;
    }

    if (e.interp_list_len)() == 0
        && (*e.emc_task_command).is_null()
        && *e.exec_state == EXEC_DONE
        && *e.interp_state != TASK_INTERP_IDLE
        && *e.motion_queue == 0
        && *e.io_status == RCS_DONE
        && *e.mdi_wait == 0
        && *e.mdi_next == 0
    {
        (e.mdi_done_log)(e.task_command as *const c_char);
        *e.task_command = 0;
        *e.interp_state = TASK_INTERP_IDLE;
    }

    if *e.mdi_next == 0 {
        return;
    }
    let max = *e.interp_max_len;
    if (e.interp_list_len)() > max {
        return;
    }
    *e.mdi_next = 0;
    (e.mdi_queue_empty_execute)();
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_allow_while_idle_type(env: *mut TaskPlanEnv) -> i32 {
    if env.is_null() {
        return 0;
    }
    let e = &env.read();
    match (e.current_command_type)() {
        EMC_JOG_CONT_TYPE
        | EMC_JOG_INCR_TYPE
        | EMC_JOG_ABS_TYPE
        | EMC_JOG_STOP_TYPE
        | EMC_TRAJ_SET_TELEOP_ENABLE_TYPE => 1,
        _ => 0,
    }
}

// Additional NML message types used by emcTaskPlan.
const EMC_JOINT_ABORT_TYPE: i32 = 120;
const EMC_JOINT_DISABLE_TYPE: i32 = 122;
const EMC_JOINT_ENABLE_TYPE: i32 = 121;
const EMC_JOINT_HALT_TYPE: i32 = 119;
const EMC_JOINT_HOME_TYPE: i32 = 123;
const EMC_JOINT_LOAD_COMP_TYPE: i32 = 131;
const EMC_JOINT_OVERRIDE_LIMITS_TYPE: i32 = 129;
const EMC_JOINT_SET_BACKLASH_TYPE: i32 = 134;
const EMC_JOINT_SET_FERROR_TYPE: i32 = 111;
const EMC_JOINT_SET_HOMING_PARAMS_TYPE: i32 = 112;
const EMC_JOINT_SET_MAX_POSITION_LIMIT_TYPE: i32 = 108;
const EMC_JOINT_SET_MIN_FERROR_TYPE: i32 = 115;
const EMC_JOINT_SET_MIN_POSITION_LIMIT_TYPE: i32 = 107;
const EMC_JOINT_UNHOME_TYPE: i32 = 135;
const EMC_NULL_TYPE: i32 = 21;
const EMC_SET_DEBUG_TYPE: i32 = 22;
const EMC_SPINDLE_BRAKE_ENGAGE_TYPE: i32 = 1313;
const EMC_SPINDLE_BRAKE_RELEASE_TYPE: i32 = 1312;
const EMC_SPINDLE_CONSTANT_TYPE: i32 = 1311;
const EMC_SPINDLE_DECREASE_TYPE: i32 = 1310;
const EMC_SPINDLE_INCREASE_TYPE: i32 = 1309;
const EMC_TASK_ABORT_TYPE: i32 = 503;
const EMC_TASK_INIT_TYPE: i32 = 501;
const EMC_TASK_PLAN_CLOSE_TYPE: i32 = 514;
const EMC_TASK_PLAN_FORWARD_TYPE: i32 = 521;
const EMC_TASK_PLAN_OPEN_TYPE: i32 = 506;
const EMC_TASK_PLAN_RESUME_TYPE: i32 = 512;
const EMC_TASK_PLAN_REVERSE_TYPE: i32 = 520;
const EMC_TASK_PLAN_SET_BLOCK_DELETE_TYPE: i32 = 518;
const EMC_TASK_PLAN_SET_OPTIONAL_STOP_TYPE: i32 = 517;
const EMC_TASK_PLAN_STEP_TYPE: i32 = 511;
const EMC_TASK_SET_MODE_TYPE: i32 = 504;
const EMC_TASK_SET_STATE_TYPE: i32 = 505;
const EMC_TRAJ_ABORT_TYPE: i32 = 215;
const EMC_TRAJ_PAUSE_TYPE: i32 = 216;
const EMC_TRAJ_RESUME_TYPE: i32 = 218;
const EMC_TRAJ_SET_MAX_VELOCITY_TYPE: i32 = 207;
const EMC_TRAJ_SET_RAPID_SCALE_TYPE: i32 = 238;
const EMC_TRAJ_SET_SCALE_TYPE: i32 = 209;
const EMC_TRAJ_SET_SPINDLE_SCALE_TYPE: i32 = 233;
const TASK_INTERP_PAUSED: i32 = 3;

/// C++-owned state and callbacks for `emcTaskPlan` (scheduling switch).
#[repr(C)]
pub struct TaskPlanCmdEnv {
    pub task_state: *mut i32,
    pub task_mode: *mut i32,
    pub task_interp_state: *mut i32,
    pub task_paused: *mut i32,
    pub echo_serial: *mut i32,
    pub motion_paused: *mut bool,
    pub motion_queue: *mut i32,
    pub interp_resume_state: *mut i32,
    pub stepping: *mut i32,
    pub stepping_wait: *mut i32,
    pub mdi_execute_queue_len: unsafe extern "C" fn() -> i32,
    pub mdi_execute_queue_append: unsafe extern "C" fn(*mut c_void),
    pub task_queued_mdi: *mut i32,
    pub interp_list_len: unsafe extern "C" fn() -> i32,
    pub emc_task_command: *mut *mut c_void,
    pub current_command: unsafe extern "C" fn() -> *mut c_void,
    pub command_type: unsafe extern "C" fn(*mut c_void) -> i32,
    pub command_serial: unsafe extern "C" fn(*mut c_void) -> i32,
    pub issue_command: unsafe extern "C" fn(*mut c_void) -> i32,
    pub queue_command: unsafe extern "C" fn(*mut c_void) -> i32,
    pub queue_synch: unsafe extern "C" fn(),
    pub issue_synch: unsafe extern "C" fn() -> i32,
    pub issue_run_from_start: unsafe extern "C" fn() -> i32,
    pub plan_set_wait: unsafe extern "C" fn() -> i32,
    pub plan_is_wait: unsafe extern "C" fn() -> i32,
    pub readahead_reading: unsafe extern "C" fn(),
    pub readahead_waiting: unsafe extern "C" fn(),
    pub mdi_execute_hook: unsafe extern "C" fn(),
    pub allow_while_idle_type: unsafe extern "C" fn() -> i32,
    pub traj_pause: unsafe extern "C" fn() -> i32,
    pub traj_step: unsafe extern "C" fn() -> i32,
    pub operator_error_type: unsafe extern "C" fn(i32, i32),
    pub external_offset_applied: unsafe extern "C" fn() -> i32,
}

const KIND_ESTOP: i32 = 0;
const KIND_MANUAL: i32 = 1;
const KIND_AUTO_IDLE: i32 = 2;
const KIND_AUTO_READING: i32 = 3;
const KIND_AUTO_PAUSED: i32 = 4;
const KIND_AUTO_WAITING: i32 = 5;
const KIND_MDI: i32 = 6;

#[no_mangle]
pub unsafe extern "C" fn rust_task_plan(env: *mut TaskPlanCmdEnv) -> i32 {
    if env.is_null() {
        return 0;
    }
    let e = &env.read();
    let cmd = (e.current_command)();
    let cmd_serial = if cmd.is_null() { 0 } else { (e.command_serial)(cmd) };
    let t = if cmd_serial != *e.echo_serial {
        if cmd.is_null() {
            0
        } else {
            (e.command_type)(cmd)
        }
    } else {
        0
    };
    let mut retval = 0i32;
    if t == EMC_OPERATOR_ERROR_TYPE || t == EMC_OPERATOR_TEXT_TYPE || t == EMC_OPERATOR_DISPLAY_TYPE {
        return (e.issue_command)(cmd);
    }
    match *e.task_state {
        TASK_STATE_OFF | TASK_STATE_ESTOP | TASK_STATE_ESTOP_RESET => {
            match *e.task_mode {
                TASK_MODE_MANUAL | TASK_MODE_AUTO | TASK_MODE_MDI => {
                    match t {
                        0 | EMC_NULL_TYPE => {}
                        EMC_JOINT_SET_BACKLASH_TYPE        | EMC_JOINT_SET_HOMING_PARAMS_TYPE        | EMC_JOINT_DISABLE_TYPE        | EMC_JOINT_ENABLE_TYPE        | EMC_JOINT_SET_FERROR_TYPE        | EMC_JOINT_SET_MIN_FERROR_TYPE
        | EMC_JOINT_ABORT_TYPE        | EMC_JOINT_LOAD_COMP_TYPE        | EMC_JOINT_UNHOME_TYPE        | EMC_TRAJ_SET_SCALE_TYPE        | EMC_TRAJ_SET_RAPID_SCALE_TYPE        | EMC_TRAJ_SET_MAX_VELOCITY_TYPE
        | EMC_TRAJ_SET_SPINDLE_SCALE_TYPE        | EMC_TRAJ_SET_FO_ENABLE_TYPE        | EMC_TRAJ_SET_FH_ENABLE_TYPE        | EMC_TRAJ_SET_SO_ENABLE_TYPE        | EMC_TRAJ_SET_VELOCITY_TYPE        | EMC_TRAJ_SET_ACCELERATION_TYPE
        | EMC_TASK_INIT_TYPE        | EMC_TASK_SET_MODE_TYPE        | EMC_TASK_SET_STATE_TYPE        | EMC_TASK_PLAN_INIT_TYPE        | EMC_TASK_PLAN_OPEN_TYPE        | EMC_TASK_PLAN_CLOSE_TYPE
        | EMC_TASK_PLAN_SET_OPTIONAL_STOP_TYPE        | EMC_TASK_PLAN_SET_BLOCK_DELETE_TYPE        | EMC_TASK_ABORT_TYPE        | EMC_TASK_PLAN_SYNCH_TYPE        | EMC_TRAJ_CLEAR_PROBE_TRIPPED_FLAG_TYPE        | EMC_TRAJ_PROBE_TYPE
        | EMC_AUX_INPUT_WAIT_TYPE        | EMC_MOTION_SET_DOUT_TYPE        | EMC_MOTION_ADAPTIVE_TYPE        | EMC_MOTION_SET_AOUT_TYPE        | EMC_TRAJ_RIGID_TAP_TYPE        | EMC_TRAJ_SET_TELEOP_ENABLE_TYPE
        | EMC_SET_DEBUG_TYPE => {
                            retval = (e.issue_command)(cmd);
                        }
                        EMC_JOINT_OVERRIDE_LIMITS_TYPE => {
                            retval = 0;
                            if *e.task_mode == TASK_MODE_MANUAL {
                                retval = (e.issue_command)(cmd);
                            }
                        }
                        EMC_TOOL_LOAD_TOOL_TABLE_TYPE | EMC_TOOL_SET_OFFSET_TYPE => {
                            (e.queue_command)(cmd);
                            let _ = (e.plan_set_wait)();
                            (e.queue_synch)();
                        }
                        EMC_TOOL_SET_NUMBER_TYPE => {
                            (e.queue_command)(cmd);
                            (e.queue_synch)();
                        }
                        _ => {
                            (e.operator_error_type)(KIND_ESTOP, t);
                            retval = -1;
                        }
                    }
                }
                _ => {}
            }
        }
        TASK_STATE_ON => {
            match *e.task_mode {
                TASK_MODE_MANUAL => {
                    match t {
                        0 | EMC_NULL_TYPE => {}
                        EMC_JOINT_DISABLE_TYPE        | EMC_JOINT_ENABLE_TYPE        | EMC_JOINT_SET_BACKLASH_TYPE        | EMC_JOINT_SET_HOMING_PARAMS_TYPE        | EMC_JOINT_SET_FERROR_TYPE        | EMC_JOINT_SET_MIN_FERROR_TYPE
        | EMC_JOINT_SET_MAX_POSITION_LIMIT_TYPE        | EMC_JOINT_SET_MIN_POSITION_LIMIT_TYPE        | EMC_JOINT_HALT_TYPE        | EMC_JOINT_HOME_TYPE        | EMC_JOINT_UNHOME_TYPE        | EMC_JOG_CONT_TYPE
        | EMC_JOG_INCR_TYPE        | EMC_JOG_ABS_TYPE        | EMC_JOG_STOP_TYPE        | EMC_JOINT_OVERRIDE_LIMITS_TYPE        | EMC_TRAJ_PAUSE_TYPE        | EMC_TRAJ_RESUME_TYPE
        | EMC_TRAJ_ABORT_TYPE        | EMC_TRAJ_SET_SCALE_TYPE        | EMC_TRAJ_SET_RAPID_SCALE_TYPE        | EMC_TRAJ_SET_MAX_VELOCITY_TYPE        | EMC_TRAJ_SET_SPINDLE_SCALE_TYPE        | EMC_TRAJ_SET_FO_ENABLE_TYPE
        | EMC_TRAJ_SET_FH_ENABLE_TYPE        | EMC_TRAJ_SET_SO_ENABLE_TYPE        | EMC_SPINDLE_SPEED_TYPE        | EMC_SPINDLE_ON_TYPE        | EMC_SPINDLE_OFF_TYPE        | EMC_SPINDLE_BRAKE_RELEASE_TYPE
        | EMC_SPINDLE_BRAKE_ENGAGE_TYPE        | EMC_SPINDLE_INCREASE_TYPE        | EMC_SPINDLE_DECREASE_TYPE        | EMC_SPINDLE_CONSTANT_TYPE        | EMC_COOLANT_MIST_ON_TYPE        | EMC_COOLANT_MIST_OFF_TYPE
        | EMC_COOLANT_FLOOD_ON_TYPE        | EMC_COOLANT_FLOOD_OFF_TYPE        | EMC_LUBE_ON_TYPE        | EMC_LUBE_OFF_TYPE        | EMC_TASK_SET_MODE_TYPE        | EMC_TASK_SET_STATE_TYPE
        | EMC_TASK_ABORT_TYPE        | EMC_TASK_PLAN_OPEN_TYPE        | EMC_TASK_PLAN_CLOSE_TYPE        | EMC_TASK_PLAN_PAUSE_TYPE        | EMC_TASK_PLAN_REVERSE_TYPE        | EMC_TASK_PLAN_FORWARD_TYPE
        | EMC_TASK_PLAN_RESUME_TYPE        | EMC_TASK_PLAN_INIT_TYPE        | EMC_TASK_PLAN_SYNCH_TYPE        | EMC_TASK_PLAN_SET_OPTIONAL_STOP_TYPE        | EMC_TASK_PLAN_SET_BLOCK_DELETE_TYPE        | EMC_TASK_PLAN_OPTIONAL_STOP_TYPE
        | EMC_TRAJ_CLEAR_PROBE_TRIPPED_FLAG_TYPE        | EMC_TRAJ_PROBE_TYPE        | EMC_AUX_INPUT_WAIT_TYPE        | EMC_MOTION_SET_DOUT_TYPE        | EMC_MOTION_SET_AOUT_TYPE        | EMC_MOTION_ADAPTIVE_TYPE
        | EMC_TRAJ_RIGID_TAP_TYPE        | EMC_TRAJ_SET_TELEOP_ENABLE_TYPE        | EMC_SET_DEBUG_TYPE => {
                            retval = (e.issue_command)(cmd);
                        }
                        EMC_TASK_PLAN_EXECUTE_TYPE => {
                            let _ = (e.issue_synch)();
                            retval = (e.issue_command)(cmd);
                        }
                        EMC_TOOL_LOAD_TOOL_TABLE_TYPE | EMC_TOOL_SET_OFFSET_TYPE => {
                            (e.queue_command)(cmd);
                            let _ = (e.plan_set_wait)();
                            (e.queue_synch)();
                        }
                        EMC_TOOL_SET_NUMBER_TYPE => {
                            (e.queue_command)(cmd);
                            (e.queue_synch)();
                        }
                        EMC_TASK_PLAN_RUN_TYPE => {
                            if (e.external_offset_applied)() != 0 {
                                retval = -1;
                            }
                        }
                        _ => {
                            (e.operator_error_type)(KIND_MANUAL, t);
                            retval = -1;
                        }
                    }
                }
                TASK_MODE_AUTO => {
                    match *e.task_interp_state {
                        TASK_INTERP_IDLE => {
                            match t {
                                0 | EMC_NULL_TYPE => {}
                                EMC_JOINT_SET_BACKLASH_TYPE        | EMC_JOINT_SET_HOMING_PARAMS_TYPE        | EMC_JOINT_SET_FERROR_TYPE        | EMC_JOINT_SET_MIN_FERROR_TYPE        | EMC_JOINT_UNHOME_TYPE        | EMC_TRAJ_PAUSE_TYPE
        | EMC_TRAJ_RESUME_TYPE        | EMC_TRAJ_ABORT_TYPE        | EMC_TRAJ_SET_SCALE_TYPE        | EMC_TRAJ_SET_RAPID_SCALE_TYPE        | EMC_TRAJ_SET_MAX_VELOCITY_TYPE        | EMC_TRAJ_SET_SPINDLE_SCALE_TYPE
        | EMC_TRAJ_SET_FO_ENABLE_TYPE        | EMC_TRAJ_SET_FH_ENABLE_TYPE        | EMC_TRAJ_SET_SO_ENABLE_TYPE        | EMC_SPINDLE_SPEED_TYPE        | EMC_SPINDLE_ORIENT_TYPE        | EMC_SPINDLE_WAIT_ORIENT_COMPLETE_TYPE
        | EMC_SPINDLE_ON_TYPE        | EMC_SPINDLE_OFF_TYPE        | EMC_SPINDLE_BRAKE_RELEASE_TYPE        | EMC_SPINDLE_BRAKE_ENGAGE_TYPE        | EMC_SPINDLE_INCREASE_TYPE        | EMC_SPINDLE_DECREASE_TYPE
        | EMC_SPINDLE_CONSTANT_TYPE        | EMC_COOLANT_MIST_ON_TYPE        | EMC_COOLANT_MIST_OFF_TYPE        | EMC_COOLANT_FLOOD_ON_TYPE        | EMC_COOLANT_FLOOD_OFF_TYPE        | EMC_LUBE_ON_TYPE
        | EMC_LUBE_OFF_TYPE        | EMC_TASK_SET_MODE_TYPE        | EMC_TASK_SET_STATE_TYPE        | EMC_TASK_ABORT_TYPE        | EMC_TASK_PLAN_INIT_TYPE        | EMC_TASK_PLAN_OPEN_TYPE
        | EMC_TASK_PLAN_CLOSE_TYPE        | EMC_TASK_PLAN_RUN_TYPE        | EMC_TASK_PLAN_EXECUTE_TYPE        | EMC_TASK_PLAN_PAUSE_TYPE        | EMC_TASK_PLAN_REVERSE_TYPE        | EMC_TASK_PLAN_FORWARD_TYPE
        | EMC_TASK_PLAN_RESUME_TYPE        | EMC_TASK_PLAN_SET_OPTIONAL_STOP_TYPE        | EMC_TASK_PLAN_SET_BLOCK_DELETE_TYPE        | EMC_TASK_PLAN_OPTIONAL_STOP_TYPE        | EMC_TRAJ_CLEAR_PROBE_TRIPPED_FLAG_TYPE        | EMC_TRAJ_PROBE_TYPE
        | EMC_AUX_INPUT_WAIT_TYPE        | EMC_TRAJ_RIGID_TAP_TYPE        | EMC_SET_DEBUG_TYPE => {
                                    retval = (e.issue_command)(cmd);
                                }
                                EMC_TASK_PLAN_STEP_TYPE => {
                                    retval = (e.issue_run_from_start)();
                                    if retval == 0 {
                                        let _ = (e.traj_pause)();
                                        if *e.task_interp_state != TASK_INTERP_PAUSED {
                                            *e.interp_resume_state = *e.task_interp_state;
                                        }
                                        *e.task_interp_state = TASK_INTERP_PAUSED;
                                        *e.task_paused = 1;
                                        retval = 0;
                                    }
                                }
                                EMC_TOOL_LOAD_TOOL_TABLE_TYPE | EMC_TOOL_SET_OFFSET_TYPE => {
                                    (e.queue_command)(cmd);
                                    let _ = (e.plan_set_wait)();
                                    (e.queue_synch)();
                                }
                                _ => {
                                    if (e.allow_while_idle_type)() != 0 {
                                        retval = (e.issue_command)(cmd);
                                    } else {
                                        (e.operator_error_type)(KIND_AUTO_IDLE, t);
                                        retval = -1;
                                    }
                                }
                            }
                        }
                        TASK_INTERP_READING => {
                            match t {
                                0 | EMC_NULL_TYPE => {}
                                EMC_JOINT_SET_BACKLASH_TYPE        | EMC_JOINT_SET_HOMING_PARAMS_TYPE        | EMC_JOINT_SET_FERROR_TYPE        | EMC_JOINT_SET_MIN_FERROR_TYPE        | EMC_JOINT_UNHOME_TYPE        | EMC_TRAJ_PAUSE_TYPE
        | EMC_TRAJ_RESUME_TYPE        | EMC_TRAJ_ABORT_TYPE        | EMC_TRAJ_SET_SCALE_TYPE        | EMC_TRAJ_SET_RAPID_SCALE_TYPE        | EMC_TRAJ_SET_MAX_VELOCITY_TYPE        | EMC_TRAJ_SET_SPINDLE_SCALE_TYPE
        | EMC_TRAJ_SET_FO_ENABLE_TYPE        | EMC_TRAJ_SET_FH_ENABLE_TYPE        | EMC_TRAJ_SET_SO_ENABLE_TYPE        | EMC_SPINDLE_INCREASE_TYPE        | EMC_SPINDLE_DECREASE_TYPE        | EMC_SPINDLE_CONSTANT_TYPE
        | EMC_TASK_PLAN_PAUSE_TYPE        | EMC_TASK_PLAN_REVERSE_TYPE        | EMC_TASK_PLAN_FORWARD_TYPE        | EMC_TASK_PLAN_RESUME_TYPE        | EMC_TASK_PLAN_SET_OPTIONAL_STOP_TYPE        | EMC_TASK_PLAN_SET_BLOCK_DELETE_TYPE
        | EMC_TASK_PLAN_OPTIONAL_STOP_TYPE        | EMC_TASK_SET_MODE_TYPE        | EMC_TASK_SET_STATE_TYPE        | EMC_TASK_ABORT_TYPE        | EMC_TRAJ_CLEAR_PROBE_TRIPPED_FLAG_TYPE        | EMC_TRAJ_PROBE_TYPE
        | EMC_AUX_INPUT_WAIT_TYPE        | EMC_TRAJ_RIGID_TAP_TYPE        | EMC_SET_DEBUG_TYPE        | EMC_COOLANT_MIST_ON_TYPE        | EMC_COOLANT_MIST_OFF_TYPE        | EMC_COOLANT_FLOOD_ON_TYPE
        | EMC_COOLANT_FLOOD_OFF_TYPE        | EMC_LUBE_ON_TYPE        | EMC_LUBE_OFF_TYPE => {
                                    retval = (e.issue_command)(cmd);
                                    return retval;
                                }
                                EMC_TASK_PLAN_STEP_TYPE => {
                                    *e.stepping = 1;
                                    *e.stepping_wait = 0;
                                }
                                _ => {
                                    (e.operator_error_type)(KIND_AUTO_READING, t);
                                    retval = -1;
                                }
                            }
                            (e.readahead_reading)();
                        }
                        TASK_INTERP_PAUSED => {
                            match t {
                                0 | EMC_NULL_TYPE => {}
                                EMC_JOINT_SET_BACKLASH_TYPE        | EMC_JOINT_SET_HOMING_PARAMS_TYPE        | EMC_JOINT_SET_FERROR_TYPE        | EMC_JOINT_SET_MIN_FERROR_TYPE        | EMC_JOINT_UNHOME_TYPE        | EMC_TRAJ_PAUSE_TYPE
        | EMC_TRAJ_RESUME_TYPE        | EMC_TRAJ_ABORT_TYPE        | EMC_TRAJ_SET_SCALE_TYPE        | EMC_TRAJ_SET_RAPID_SCALE_TYPE        | EMC_TRAJ_SET_MAX_VELOCITY_TYPE        | EMC_TRAJ_SET_SPINDLE_SCALE_TYPE
        | EMC_TRAJ_SET_FO_ENABLE_TYPE        | EMC_TRAJ_SET_FH_ENABLE_TYPE        | EMC_TRAJ_SET_SO_ENABLE_TYPE        | EMC_SPINDLE_SPEED_TYPE        | EMC_SPINDLE_ORIENT_TYPE        | EMC_SPINDLE_WAIT_ORIENT_COMPLETE_TYPE
        | EMC_SPINDLE_ON_TYPE        | EMC_SPINDLE_OFF_TYPE        | EMC_SPINDLE_BRAKE_RELEASE_TYPE        | EMC_SPINDLE_BRAKE_ENGAGE_TYPE        | EMC_SPINDLE_INCREASE_TYPE        | EMC_SPINDLE_DECREASE_TYPE
        | EMC_SPINDLE_CONSTANT_TYPE        | EMC_COOLANT_MIST_ON_TYPE        | EMC_COOLANT_MIST_OFF_TYPE        | EMC_COOLANT_FLOOD_ON_TYPE        | EMC_COOLANT_FLOOD_OFF_TYPE        | EMC_LUBE_ON_TYPE
        | EMC_LUBE_OFF_TYPE        | EMC_TASK_SET_MODE_TYPE        | EMC_TASK_SET_STATE_TYPE        | EMC_TASK_ABORT_TYPE        | EMC_TASK_PLAN_EXECUTE_TYPE        | EMC_TASK_PLAN_PAUSE_TYPE
        | EMC_TASK_PLAN_REVERSE_TYPE        | EMC_TASK_PLAN_FORWARD_TYPE        | EMC_TASK_PLAN_RESUME_TYPE        | EMC_TASK_PLAN_SET_OPTIONAL_STOP_TYPE        | EMC_TASK_PLAN_SET_BLOCK_DELETE_TYPE        | EMC_TASK_PLAN_OPTIONAL_STOP_TYPE
        | EMC_TRAJ_CLEAR_PROBE_TRIPPED_FLAG_TYPE        | EMC_TRAJ_PROBE_TYPE        | EMC_AUX_INPUT_WAIT_TYPE        | EMC_TRAJ_RIGID_TAP_TYPE        | EMC_SET_DEBUG_TYPE => {
                                    retval = (e.issue_command)(cmd);
                                }
                                EMC_TASK_PLAN_STEP_TYPE => {
                                    *e.stepping = 1;
                                    *e.stepping_wait = 0;
                                    if *e.motion_paused && *e.motion_queue > 0 {
                                        let _ = (e.traj_step)();
                                    } else {
                                        *e.task_interp_state = *e.interp_resume_state;
                                    }
                                    *e.task_paused = 1;
                                }
                                _ => {
                                    (e.operator_error_type)(KIND_AUTO_PAUSED, t);
                                    retval = -1;
                                }
                            }
                        }
                        TASK_INTERP_WAITING => {
                            match t {
                                0 | EMC_NULL_TYPE => {}
                                EMC_JOINT_SET_BACKLASH_TYPE        | EMC_JOINT_SET_HOMING_PARAMS_TYPE        | EMC_JOINT_SET_FERROR_TYPE        | EMC_JOINT_SET_MIN_FERROR_TYPE        | EMC_JOINT_UNHOME_TYPE        | EMC_TRAJ_PAUSE_TYPE
        | EMC_TRAJ_RESUME_TYPE        | EMC_TRAJ_ABORT_TYPE        | EMC_TRAJ_SET_SCALE_TYPE        | EMC_TRAJ_SET_RAPID_SCALE_TYPE        | EMC_TRAJ_SET_MAX_VELOCITY_TYPE        | EMC_TRAJ_SET_SPINDLE_SCALE_TYPE
        | EMC_TRAJ_SET_FO_ENABLE_TYPE        | EMC_TRAJ_SET_FH_ENABLE_TYPE        | EMC_TRAJ_SET_SO_ENABLE_TYPE        | EMC_SPINDLE_INCREASE_TYPE        | EMC_SPINDLE_DECREASE_TYPE        | EMC_SPINDLE_CONSTANT_TYPE
        | EMC_TASK_PLAN_EXECUTE_TYPE        | EMC_TASK_PLAN_PAUSE_TYPE        | EMC_TASK_PLAN_REVERSE_TYPE        | EMC_TASK_PLAN_FORWARD_TYPE        | EMC_TASK_PLAN_RESUME_TYPE        | EMC_TASK_PLAN_SET_OPTIONAL_STOP_TYPE
        | EMC_TASK_PLAN_SET_BLOCK_DELETE_TYPE        | EMC_TASK_PLAN_OPTIONAL_STOP_TYPE        | EMC_TASK_SET_MODE_TYPE        | EMC_TASK_SET_STATE_TYPE        | EMC_TASK_ABORT_TYPE        | EMC_TRAJ_CLEAR_PROBE_TRIPPED_FLAG_TYPE
        | EMC_TRAJ_PROBE_TYPE        | EMC_AUX_INPUT_WAIT_TYPE        | EMC_TRAJ_RIGID_TAP_TYPE        | EMC_SET_DEBUG_TYPE        | EMC_COOLANT_MIST_ON_TYPE        | EMC_COOLANT_MIST_OFF_TYPE
        | EMC_COOLANT_FLOOD_ON_TYPE        | EMC_COOLANT_FLOOD_OFF_TYPE        | EMC_LUBE_ON_TYPE        | EMC_LUBE_OFF_TYPE => {
                                    retval = (e.issue_command)(cmd);
                                }
                                EMC_TASK_PLAN_STEP_TYPE => {
                                    *e.stepping = 1;
                                    *e.stepping_wait = 0;
                                }
                                _ => {
                                    (e.operator_error_type)(KIND_AUTO_WAITING, t);
                                    retval = -1;
                                }
                            }
                            (e.readahead_waiting)();
                        }
                        _ => {
                            retval = -1;
                        }
                    }
                }
                TASK_MODE_MDI => {
                    match t {
                        0 | EMC_NULL_TYPE => {}
                        EMC_JOINT_SET_BACKLASH_TYPE        | EMC_JOINT_SET_HOMING_PARAMS_TYPE        | EMC_JOINT_SET_FERROR_TYPE        | EMC_JOINT_SET_MIN_FERROR_TYPE        | EMC_JOINT_UNHOME_TYPE        | EMC_TRAJ_SET_SCALE_TYPE
        | EMC_TRAJ_SET_RAPID_SCALE_TYPE        | EMC_TRAJ_SET_MAX_VELOCITY_TYPE        | EMC_TRAJ_SET_SPINDLE_SCALE_TYPE        | EMC_TRAJ_SET_FO_ENABLE_TYPE        | EMC_TRAJ_SET_FH_ENABLE_TYPE        | EMC_TRAJ_SET_SO_ENABLE_TYPE
        | EMC_SPINDLE_SPEED_TYPE        | EMC_SPINDLE_ORIENT_TYPE        | EMC_SPINDLE_WAIT_ORIENT_COMPLETE_TYPE        | EMC_SPINDLE_ON_TYPE        | EMC_SPINDLE_OFF_TYPE        | EMC_SPINDLE_BRAKE_RELEASE_TYPE
        | EMC_SPINDLE_BRAKE_ENGAGE_TYPE        | EMC_SPINDLE_INCREASE_TYPE        | EMC_SPINDLE_DECREASE_TYPE        | EMC_SPINDLE_CONSTANT_TYPE        | EMC_COOLANT_MIST_ON_TYPE        | EMC_COOLANT_MIST_OFF_TYPE
        | EMC_COOLANT_FLOOD_ON_TYPE        | EMC_COOLANT_FLOOD_OFF_TYPE        | EMC_LUBE_ON_TYPE        | EMC_LUBE_OFF_TYPE        | EMC_TASK_SET_MODE_TYPE        | EMC_TASK_SET_STATE_TYPE
        | EMC_TASK_PLAN_INIT_TYPE        | EMC_TASK_PLAN_OPEN_TYPE        | EMC_TASK_PLAN_CLOSE_TYPE        | EMC_TASK_PLAN_PAUSE_TYPE        | EMC_TASK_PLAN_REVERSE_TYPE        | EMC_TASK_PLAN_FORWARD_TYPE
        | EMC_TASK_PLAN_SET_OPTIONAL_STOP_TYPE        | EMC_TASK_PLAN_SET_BLOCK_DELETE_TYPE        | EMC_TASK_PLAN_RESUME_TYPE        | EMC_TASK_PLAN_OPTIONAL_STOP_TYPE        | EMC_TASK_PLAN_SYNCH_TYPE        | EMC_TASK_ABORT_TYPE
        | EMC_TRAJ_CLEAR_PROBE_TRIPPED_FLAG_TYPE        | EMC_TRAJ_PROBE_TYPE        | EMC_AUX_INPUT_WAIT_TYPE        | EMC_MOTION_SET_DOUT_TYPE        | EMC_MOTION_SET_AOUT_TYPE        | EMC_MOTION_ADAPTIVE_TYPE
        | EMC_TRAJ_RIGID_TAP_TYPE        | EMC_SET_DEBUG_TYPE => {
                            retval = (e.issue_command)(cmd);
                        }
                        EMC_TASK_PLAN_EXECUTE_TYPE => {
                            if (e.mdi_execute_queue_len)() == 0
                                && (e.interp_list_len)() == 0
                                && (*e.emc_task_command).is_null()
                                && (e.plan_is_wait)() == 0
                            {
                                retval = (e.issue_command)(cmd);
                            } else {
                                (e.mdi_execute_queue_append)(cmd);
                                *e.task_queued_mdi = (e.mdi_execute_queue_len)();
                                retval = 0;
                            }
                        }
                        EMC_TOOL_LOAD_TOOL_TABLE_TYPE | EMC_TOOL_SET_OFFSET_TYPE => {
                            (e.queue_command)(cmd);
                            let _ = (e.plan_set_wait)();
                            (e.queue_synch)();
                        }
                        _ => {
                            if (e.allow_while_idle_type)() != 0 {
                                retval = (e.issue_command)(cmd);
                            } else {
                                (e.operator_error_type)(KIND_MDI, t);
                                retval = -1;
                            }
                        }
                    }
                    (e.mdi_execute_hook)();
                }
                _ => {}
            }
        }
        _ => {}
    }
    retval
}

// ---------------------------------------------------------------------------
// P2-04 E: emcTaskIssueCommand command dispatch
// ---------------------------------------------------------------------------

extern "C" {
    fn task_rust_emc_operator_error(id: i32, msg: *const c_char) -> i32;
    fn task_rust_emc_operator_text(id: i32, msg: *const c_char) -> i32;
    fn task_rust_emc_operator_display(id: i32, msg: *const c_char) -> i32;
    fn task_rust_emc_operator_error_kind(kind: i32, msg: *const c_char) -> i32;
    fn task_rust_emc_system_cmd(s: *const c_char) -> i32;
    fn task_rust_emc_joint_disable(joint: i32) -> i32;
    fn task_rust_emc_joint_enable(joint: i32) -> i32;
    fn task_rust_emc_joint_home(joint: i32) -> i32;
    fn task_rust_emc_joint_unhome(joint: i32) -> i32;
    fn task_rust_emc_joint_set_backlash(joint: i32, backlash: f64) -> i32;
    fn task_rust_emc_joint_set_homing_params(
        joint: i32, home: f64, offset: f64, home_vel: f64, search_vel: f64,
        latch_vel: f64, use_index: i32, encoder_does_not_reset: i32,
        ignore_limits: i32, is_shared: i32, home_sequence: i32,
        volatile_home: i32, locking_indexer: i32, absolute_encoder: i32,
    ) -> i32;
    fn task_rust_emc_joint_set_ferror(joint: i32, ferror: f64) -> i32;
    fn task_rust_emc_joint_set_min_ferror(joint: i32, ferror: f64) -> i32;
    fn task_rust_emc_joint_set_max_position_limit(joint: i32, limit: f64) -> i32;
    fn task_rust_emc_joint_set_min_position_limit(joint: i32, limit: f64) -> i32;
    fn task_rust_emc_joint_halt(joint: i32) -> i32;
    fn task_rust_emc_joint_override_limits(joint: i32) -> i32;
    fn task_rust_emc_joint_load_comp(joint: i32, file: *const c_char, kind: i32) -> i32;
    fn task_rust_emc_jog_cont(nr: i32, vel: f64, jjogmode: i32) -> i32;
    fn task_rust_emc_jog_stop(nr: i32, jjogmode: i32) -> i32;
    fn task_rust_emc_jog_incr(nr: i32, incr: f64, vel: f64, jjogmode: i32) -> i32;
    fn task_rust_emc_jog_abs(nr: i32, pos: f64, vel: f64, jjogmode: i32) -> i32;
    fn task_rust_emc_traj_set_scale(scale: f64) -> i32;
    fn task_rust_emc_traj_set_rapid_scale(scale: f64) -> i32;
    fn task_rust_emc_traj_set_max_velocity(vel: f64) -> i32;
    fn task_rust_emc_traj_set_spindle_scale(spindle: i32, scale: f64) -> i32;
    fn task_rust_emc_traj_set_fo_enable(mode: i32) -> i32;
    fn task_rust_emc_traj_set_fh_enable(mode: i32) -> i32;
    fn task_rust_emc_traj_set_so_enable(mode: i32) -> i32;
    fn task_rust_emc_traj_set_velocity(vel: f64, ini_maxvel: f64) -> i32;
    fn task_rust_emc_traj_set_acceleration(acc: f64) -> i32;
    fn task_rust_emc_traj_update_tag(cmd: *mut c_void) -> i32;
    fn task_rust_emc_traj_linear_move(
        end9: *const f64, kind: i32, vel: f64, ini_maxvel: f64, acc: f64,
        indexer_jnum: i32,
    ) -> i32;
    fn task_rust_emc_traj_circular_move(
        end9: *const f64, center3: *const f64, normal3: *const f64, turn: i32,
        kind: i32, vel: f64, ini_maxvel: f64, acc: f64,
    ) -> i32;
    fn task_rust_emc_traj_pause() -> i32;
    fn task_rust_emc_traj_resume() -> i32;
    fn task_rust_emc_traj_abort() -> i32;
    fn task_rust_emc_traj_reverse() -> i32;
    fn task_rust_emc_traj_forward() -> i32;
    fn task_rust_emc_traj_set_term_cond(cond: i32, tolerance: f64) -> i32;
    fn task_rust_emc_traj_set_spindlesync(
        spindle: i32, feed_per_revolution: f64, wait_for_index: i32,
    ) -> i32;
    fn task_rust_emc_traj_set_offset(offset9: *const f64) -> i32;
    fn task_rust_emc_traj_clear_probe_tripped_flag() -> i32;
    fn task_rust_emc_traj_probe(
        pos9: *const f64, kind: i32, vel: f64, ini_maxvel: f64, acc: f64,
        probe_type: i32,
    ) -> i32;
    fn task_rust_emc_traj_rigid_tap(
        pos9: *const f64, vel: f64, ini_maxvel: f64, acc: f64, scale: f64,
    ) -> i32;
    fn task_rust_emc_traj_set_mode(mode: i32) -> i32;
    fn task_rust_emc_motion_set_aout(index: i32, start: f64, end: f64, now: i32) -> i32;
    fn task_rust_emc_motion_set_dout(index: i32, start: i32, end: i32, now: i32) -> i32;
    fn task_rust_emc_traj_set_af_enable(enable: i32) -> i32;
    fn task_rust_emc_io_set_debug(debug: i32) -> i32;
    fn task_rust_emc_motion_set_debug(debug: i32) -> i32;
    fn task_rust_emc_spindle_speed(spindle: i32, speed: f64, factor: f64, xoffset: f64) -> i32;
    fn task_rust_emc_spindle_orient(spindle: i32, angle: f64, mode: i32) -> i32;
    fn task_rust_emc_spindle_on(
        spindle: i32, speed: f64, factor: f64, xoffset: f64, wait_for: i32,
    ) -> i32;
    fn task_rust_emc_spindle_off(spindle: i32) -> i32;
    fn task_rust_emc_spindle_brake_release(spindle: i32) -> i32;
    fn task_rust_emc_spindle_brake_engage(spindle: i32) -> i32;
    fn task_rust_emc_spindle_increase(spindle: i32) -> i32;
    fn task_rust_emc_spindle_decrease(spindle: i32) -> i32;
    fn task_rust_emc_spindle_constant(spindle: i32) -> i32;
    fn task_rust_emc_coolant_mist_on() -> i32;
    fn task_rust_emc_coolant_mist_off() -> i32;
    fn task_rust_emc_coolant_flood_on() -> i32;
    fn task_rust_emc_coolant_flood_off() -> i32;
    fn task_rust_emc_lube_on() -> i32;
    fn task_rust_emc_lube_off() -> i32;
    fn task_rust_emc_tool_prepare(tool: i32) -> i32;
    fn task_rust_emc_tool_start_change() -> i32;
    fn task_rust_emc_tool_load() -> i32;
    fn task_rust_emc_tool_unload() -> i32;
    fn task_rust_emc_tool_load_tool_table(file: *const c_char) -> i32;
    fn task_rust_emc_tool_set_offset(
        pocket: i32, toolno: i32, offset9: *const f64, diameter: f64,
        frontangle: f64, backangle: f64, orientation: i32,
    ) -> i32;
    fn task_rust_emc_tool_set_number(number: i32) -> i32;
    fn task_rust_emc_task_init() -> i32;
    fn task_rust_emc_task_abort() -> i32;
    fn task_rust_emc_motion_abort() -> i32;
    fn task_rust_emc_task_state_restore() -> i32;
    fn task_rust_emc_io_abort(reason: i32) -> i32;
    fn task_rust_emc_spindle_abort(spindle: i32) -> i32;
    fn task_rust_emc_abort_cleanup(reason: i32, msg: *const c_char) -> i32;
    fn task_rust_emc_task_set_mode(mode: i32) -> i32;
    fn task_rust_emc_task_set_state(state: i32) -> i32;
    fn task_rust_emc_plan_close() -> i32;
    fn task_rust_emc_plan_open(file: *const c_char) -> i32;
    fn task_rust_emc_plan_execute(command: *const c_char, line: i32) -> i32;
    fn task_rust_emc_plan_level() -> i32;
    fn task_rust_emc_plan_init() -> i32;
    fn task_rust_emc_plan_synch() -> i32;
    fn task_rust_emc_plan_set_optional_stop(state: i32) -> i32;
    fn task_rust_emc_plan_set_block_delete(state: i32) -> i32;
    fn task_rust_emc_plan_set_wait() -> i32;
    fn task_rust_emc_plugin_call(cmd: *mut c_void) -> i32;
    fn task_rust_emc_io_plugin_call(cmd: *mut c_void) -> i32;
    fn task_rust_emc_all_homed() -> i32;
    fn task_rust_emc_optional_stop() -> i32;
    fn task_rust_emc_now() -> f64;
    fn task_rust_emc_interp_list_clear();
}

const LINELEN: usize = 255;

#[repr(C)]
pub struct TaskIssueCmd {
    pub cmd_type: i32,
    pub cmd_ptr: *mut c_void,
    pub id: i32,
    pub joint: i32,
    pub joint_or_axis: i32,
    pub jjogmode: i32,
    pub tool: i32,
    pub toolno: i32,
    pub pocket: i32,
    pub orientation: i32,
    pub spindle: i32,
    pub mode: i32,
    pub state: i32,
    pub index: i32,
    pub input_type: i32,
    pub wait_type: i32,
    pub probe_type: i32,
    pub indexer_jnum: i32,
    pub g5x_index: i32,
    pub turn: i32,
    pub use_index: i32,
    pub encoder_does_not_reset: i32,
    pub ignore_limits: i32,
    pub is_shared: i32,
    pub home_sequence: i32,
    pub volatile_home: i32,
    pub locking_indexer: i32,
    pub absolute_encoder: i32,
    pub debug: i32,
    pub line: i32,
    pub enable: i32,
    pub now: i32,
    pub dout_start: i32,
    pub dout_end: i32,
    pub velocity_mode: i32,
    pub state_bool: i32,
    pub adaptive_status: i32,
    pub comp_type: i32,
    pub wait_for_speed: i32,
    pub move_type: i32,
    pub cond: i32,
    pub scale: f64,
    pub velocity: f64,
    pub ini_maxvel: f64,
    pub acceleration: f64,
    pub vel: f64,
    pub incr: f64,
    pub pos: f64,
    pub backlash: f64,
    pub home: f64,
    pub home_offset: f64,
    pub home_final_vel: f64,
    pub search_vel: f64,
    pub latch_vel: f64,
    pub ferror: f64,
    pub limit: f64,
    pub delay: f64,
    pub tolerance: f64,
    pub feed_per_revolution: f64,
    pub rotation: f64,
    pub diameter: f64,
    pub frontangle: f64,
    pub backangle: f64,
    pub speed: f64,
    pub factor: f64,
    pub xoffset: f64,
    pub orient_angle: f64,
    pub start: f64,
    pub end: f64,
    pub timeout: f64,
    pub pose1: [f64; 9],
    pub cart1: [f64; 3],
    pub cart2: [f64; 3],
    pub str1: *const c_char,
}

#[repr(C)]
pub struct TaskIssueEnv {
    pub task_mode: *mut i32,
    pub task_interp_state: *mut i32,
    pub task_current_line: *mut i32,
    pub task_exec_state: *mut i32,
    pub task_paused: *mut i32,
    pub task_file: *mut c_char,
    pub task_command: *mut c_char,
    pub task_tool_offset: *mut f64,
    pub task_g5x_offset: *mut f64,
    pub task_g5x_index: *mut i32,
    pub task_g92_offset: *mut f64,
    pub task_rotation_xy: *mut f64,
    pub task_input_timeout: *mut bool,
    pub task_debug: *mut i32,
    pub taskplanopen: *mut i32,
    pub no_force_homing: *mut i32,
    pub program_start_line: *mut i32,
    pub interp_resume_state: *mut i32,
    pub mdi_level: *mut i32,
    pub mdi_next: *mut i32,
    pub mdi_wait: *mut i32,
    pub stepping: *mut i32,
    pub stepping_wait: *mut i32,
    pub aux_input_wait_index: *mut i32,
    pub aux_input_wait_type: *mut i32,
    pub task_exec_delay_timeout: *mut f64,
    pub emc_debug: *mut i32,
    pub motion_spindles: *mut i32,
    pub emc_task_command: *mut *mut c_void,
    pub mdi_execute_abort: unsafe extern "C" fn(),
    pub queue_synch: unsafe extern "C" fn(),
}

const EMC_TRAJ_MODE_FREE: i32 = 1;
const EMC_TRAJ_MODE_TELEOP: i32 =3;
const EMC_ABORT_TASK_ABORT: i32 = 8;
const EMC_ABORT_INTERPRETER_ERROR_MDI: i32 = 10;
const INTERP_FILE_NOT_OPEN: i32 = 4;

unsafe fn copy_linelen(dst: *mut c_char, src: *const c_char) {
    if dst.is_null() || src.is_null() {
        return;
    }
    let mut i = 0usize;
    while i + 1 < LINELEN {
        let ch = *src.add(i);
        *dst.add(i) = ch;
        if ch == 0 {
            return;
        }
        i += 1;
    }
    *dst.add(LINELEN - 1) = 0;
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_issue_command(
    env: *mut TaskIssueEnv,
    cmd: *const TaskIssueCmd,
) -> i32 {
    if env.is_null() || cmd.is_null() {
        return 0;
    }
    let e = &env.read();
    let c = &*cmd;
    let mut retval = 0i32;
    match c.cmd_type {
        EMC_OPERATOR_ERROR_TYPE => retval = task_rust_emc_operator_error(c.id, c.str1),
        EMC_OPERATOR_TEXT_TYPE => retval = task_rust_emc_operator_text(c.id, c.str1),
        EMC_OPERATOR_DISPLAY_TYPE => retval = task_rust_emc_operator_display(c.id, c.str1),
        EMC_SYSTEM_CMD_TYPE => retval = task_rust_emc_system_cmd(c.str1),
        EMC_JOINT_DISABLE_TYPE => retval = task_rust_emc_joint_disable(c.joint),
        EMC_JOINT_ENABLE_TYPE => retval = task_rust_emc_joint_enable(c.joint),
        EMC_JOINT_HOME_TYPE => retval = task_rust_emc_joint_home(c.joint),
        EMC_JOINT_UNHOME_TYPE => retval = task_rust_emc_joint_unhome(c.joint),
        EMC_JOG_CONT_TYPE => retval = task_rust_emc_jog_cont(c.joint_or_axis, c.vel, c.jjogmode),
        EMC_JOG_STOP_TYPE => retval = task_rust_emc_jog_stop(c.joint_or_axis, c.jjogmode),
        EMC_JOG_INCR_TYPE => {
            retval = task_rust_emc_jog_incr(c.joint_or_axis, c.incr, c.vel, c.jjogmode)
        }
        EMC_JOG_ABS_TYPE => retval = task_rust_emc_jog_abs(c.joint_or_axis, c.pos, c.vel, c.jjogmode),
        EMC_JOINT_SET_BACKLASH_TYPE => retval = task_rust_emc_joint_set_backlash(c.joint, c.backlash),
        EMC_JOINT_SET_HOMING_PARAMS_TYPE => {
            retval = task_rust_emc_joint_set_homing_params(
                c.joint, c.home, c.home_offset, c.home_final_vel, c.search_vel, c.latch_vel,
                c.use_index, c.encoder_does_not_reset, c.ignore_limits, c.is_shared,
                c.home_sequence, c.volatile_home, c.locking_indexer, c.absolute_encoder,
            )
        }
        EMC_JOINT_SET_FERROR_TYPE => retval = task_rust_emc_joint_set_ferror(c.joint, c.ferror),
        EMC_JOINT_SET_MIN_FERROR_TYPE => retval = task_rust_emc_joint_set_min_ferror(c.joint, c.ferror),
        EMC_JOINT_SET_MAX_POSITION_LIMIT_TYPE => {
            retval = task_rust_emc_joint_set_max_position_limit(c.joint, c.limit)
        }
        EMC_JOINT_SET_MIN_POSITION_LIMIT_TYPE => {
            retval = task_rust_emc_joint_set_min_position_limit(c.joint, c.limit)
        }
        EMC_JOINT_HALT_TYPE => retval = task_rust_emc_joint_halt(c.joint),
        EMC_JOINT_OVERRIDE_LIMITS_TYPE => retval = task_rust_emc_joint_override_limits(c.joint),
        EMC_JOINT_LOAD_COMP_TYPE => {
            retval = task_rust_emc_joint_load_comp(c.joint, c.str1, c.comp_type)
        }
        EMC_TRAJ_SET_SCALE_TYPE => retval = task_rust_emc_traj_set_scale(c.scale),
        EMC_TRAJ_SET_RAPID_SCALE_TYPE => retval = task_rust_emc_traj_set_rapid_scale(c.scale),
        EMC_TRAJ_SET_MAX_VELOCITY_TYPE => retval = task_rust_emc_traj_set_max_velocity(c.velocity),
        EMC_TRAJ_SET_SPINDLE_SCALE_TYPE => {
            retval = task_rust_emc_traj_set_spindle_scale(c.spindle, c.scale)
        }
        EMC_TRAJ_SET_FO_ENABLE_TYPE => retval = task_rust_emc_traj_set_fo_enable(c.mode),
        EMC_TRAJ_SET_FH_ENABLE_TYPE => retval = task_rust_emc_traj_set_fh_enable(c.mode),
        EMC_TRAJ_SET_SO_ENABLE_TYPE => retval = task_rust_emc_traj_set_so_enable(c.mode),
        EMC_TRAJ_SET_VELOCITY_TYPE => {
            retval = task_rust_emc_traj_set_velocity(c.velocity, c.ini_maxvel)
        }
        EMC_TRAJ_SET_ACCELERATION_TYPE => {
            retval = task_rust_emc_traj_set_acceleration(c.acceleration)
        }
        EMC_TRAJ_LINEAR_MOVE_TYPE => {
            let _ = task_rust_emc_traj_update_tag(c.cmd_ptr);
            retval = task_rust_emc_traj_linear_move(
                c.pose1.as_ptr(), c.move_type, c.vel, c.ini_maxvel, c.acceleration,
                c.indexer_jnum,
            );
        }
        EMC_TRAJ_CIRCULAR_MOVE_TYPE => {
            let _ = task_rust_emc_traj_update_tag(c.cmd_ptr);
            retval = task_rust_emc_traj_circular_move(
                c.pose1.as_ptr(), c.cart1.as_ptr(), c.cart2.as_ptr(), c.turn, c.move_type,
                c.vel, c.ini_maxvel, c.acceleration,
            );
        }
        EMC_TRAJ_PAUSE_TYPE => {
            *e.task_paused = 1;
            retval = task_rust_emc_traj_pause();
        }
        EMC_TRAJ_RESUME_TYPE => {
            *e.task_paused = 0;
            retval = task_rust_emc_traj_resume();
        }
        EMC_TRAJ_ABORT_TYPE => retval = task_rust_emc_traj_abort(),
        EMC_TRAJ_DELAY_TYPE => {
            *e.task_exec_delay_timeout = task_rust_emc_now() + c.delay;
            retval = 0;
        }
        EMC_TRAJ_SET_TERM_COND_TYPE => {
            retval = task_rust_emc_traj_set_term_cond(c.cond, c.tolerance)
        }
        EMC_TRAJ_SET_SPINDLESYNC_TYPE => {
            retval = task_rust_emc_traj_set_spindlesync(
                c.spindle, c.feed_per_revolution, c.velocity_mode,
            )
        }
        EMC_TRAJ_SET_OFFSET_TYPE => {
            core::ptr::copy_nonoverlapping(c.pose1.as_ptr(), e.task_tool_offset, 9);
            retval = task_rust_emc_traj_set_offset(e.task_tool_offset);
        }
        EMC_TRAJ_SET_ROTATION_TYPE => {
            *e.task_rotation_xy = c.rotation;
            retval = 0;
        }
        EMC_TRAJ_SET_G5X_TYPE => {
            core::ptr::copy_nonoverlapping(c.pose1.as_ptr(), e.task_g5x_offset, 9);
            *e.task_g5x_index = c.g5x_index;
            retval = 0;
        }
        EMC_TRAJ_SET_G92_TYPE => {
            core::ptr::copy_nonoverlapping(c.pose1.as_ptr(), e.task_g92_offset, 9);
            retval = 0;
        }
        EMC_TRAJ_CLEAR_PROBE_TRIPPED_FLAG_TYPE => {
            retval = task_rust_emc_traj_clear_probe_tripped_flag()
        }
        EMC_TRAJ_PROBE_TYPE => {
            retval = task_rust_emc_traj_probe(
                c.pose1.as_ptr(), c.move_type, c.vel, c.ini_maxvel, c.acceleration,
                c.probe_type,
            )
        }
        EMC_TRAJ_RIGID_TAP_TYPE => {
            let _ = task_rust_emc_traj_update_tag(c.cmd_ptr);
            retval = task_rust_emc_traj_rigid_tap(
                c.pose1.as_ptr(), c.vel, c.ini_maxvel, c.acceleration, c.scale,
            );
        }
        EMC_TRAJ_SET_TELEOP_ENABLE_TYPE => {
            let mode = if c.enable != 0 {
                EMC_TRAJ_MODE_TELEOP
            } else {
                EMC_TRAJ_MODE_FREE
            };
            retval = task_rust_emc_traj_set_mode(mode);
        }
        EMC_AUX_INPUT_WAIT_TYPE => {
            if c.timeout == 0.0 {
                *e.task_input_timeout = false;
                *e.aux_input_wait_index = -1;
                *e.task_exec_delay_timeout = 0.0;
            } else {
                *e.aux_input_wait_type = c.wait_type;
                *e.aux_input_wait_index = c.index;
                *e.task_input_timeout = true;
                *e.task_exec_delay_timeout = task_rust_emc_now() + c.timeout;
            }
            retval = 0;
        }
        EMC_SPINDLE_WAIT_ORIENT_COMPLETE_TYPE => {
            *e.task_exec_delay_timeout = task_rust_emc_now() + c.timeout;
            retval = 0;
        }
        EMC_MOTION_SET_AOUT_TYPE => {
            retval = task_rust_emc_motion_set_aout(c.index, c.start, c.end, c.now)
        }
        EMC_MOTION_SET_DOUT_TYPE => {
            retval = task_rust_emc_motion_set_dout(c.index, c.dout_start, c.dout_end, c.now)
        }
        EMC_MOTION_ADAPTIVE_TYPE => {
            retval = task_rust_emc_traj_set_af_enable(c.adaptive_status)
        }
        EMC_SET_DEBUG_TYPE => {
            *e.emc_debug = c.debug;
            let _ = task_rust_emc_io_set_debug(c.debug);
            let _ = task_rust_emc_motion_set_debug(c.debug);
            *e.task_debug = c.debug;
            retval = 0;
        }
        EMC_SPINDLE_SPEED_TYPE => {
            retval = task_rust_emc_spindle_speed(c.spindle, c.speed, c.factor, c.xoffset)
        }
        EMC_SPINDLE_ORIENT_TYPE => {
            retval = task_rust_emc_spindle_orient(c.spindle, c.orient_angle, c.mode)
        }
        EMC_SPINDLE_ON_TYPE => {
            retval = task_rust_emc_spindle_on(
                c.spindle, c.speed, c.factor, c.xoffset, c.wait_for_speed,
            )
        }
        EMC_SPINDLE_OFF_TYPE => retval = task_rust_emc_spindle_off(c.spindle),
        EMC_SPINDLE_BRAKE_RELEASE_TYPE => retval = task_rust_emc_spindle_brake_release(c.spindle),
        EMC_SPINDLE_BRAKE_ENGAGE_TYPE => retval = task_rust_emc_spindle_brake_engage(c.spindle),
        EMC_SPINDLE_INCREASE_TYPE => retval = task_rust_emc_spindle_increase(c.spindle),
        EMC_SPINDLE_DECREASE_TYPE => retval = task_rust_emc_spindle_decrease(c.spindle),
        EMC_SPINDLE_CONSTANT_TYPE => retval = task_rust_emc_spindle_constant(c.spindle),
        EMC_COOLANT_MIST_ON_TYPE => retval = task_rust_emc_coolant_mist_on(),
        EMC_COOLANT_MIST_OFF_TYPE => retval = task_rust_emc_coolant_mist_off(),
        EMC_COOLANT_FLOOD_ON_TYPE => retval = task_rust_emc_coolant_flood_on(),
        EMC_COOLANT_FLOOD_OFF_TYPE => retval = task_rust_emc_coolant_flood_off(),
        EMC_LUBE_ON_TYPE => retval = task_rust_emc_lube_on(),
        EMC_LUBE_OFF_TYPE => retval = task_rust_emc_lube_off(),
        EMC_TOOL_PREPARE_TYPE => retval = task_rust_emc_tool_prepare(c.tool),
        EMC_TOOL_START_CHANGE_TYPE => retval = task_rust_emc_tool_start_change(),
        EMC_TOOL_LOAD_TYPE => retval = task_rust_emc_tool_load(),
        EMC_TOOL_UNLOAD_TYPE => retval = task_rust_emc_tool_unload(),
        EMC_TOOL_LOAD_TOOL_TABLE_TYPE => retval = task_rust_emc_tool_load_tool_table(c.str1),
        EMC_TOOL_SET_OFFSET_TYPE => {
            retval = task_rust_emc_tool_set_offset(
                c.pocket, c.toolno, c.pose1.as_ptr(), c.diameter, c.frontangle,
                c.backangle, c.orientation,
            )
        }
        EMC_TOOL_SET_NUMBER_TYPE => retval = task_rust_emc_tool_set_number(c.tool),
        EMC_TASK_INIT_TYPE => retval = task_rust_emc_task_init(),
        EMC_TASK_ABORT_TYPE => {
            let _ = task_rust_emc_task_abort();
            let _ = task_rust_emc_motion_abort();
            let _ = task_rust_emc_task_state_restore();
            let _ = task_rust_emc_io_abort(EMC_ABORT_TASK_ABORT);
            let n = *e.motion_spindles;
            let mut s = 0;
            while s < n {
                let _ = task_rust_emc_spindle_abort(s);
                s += 1;
            }
            (e.mdi_execute_abort)();
            let _ = task_rust_emc_abort_cleanup(EMC_ABORT_TASK_ABORT, ptr::null());
            retval = 0;
        }
        EMC_TASK_SET_MODE_TYPE => {
            if *e.task_mode == TASK_MODE_AUTO
                && *e.task_interp_state != TASK_INTERP_IDLE
                && c.mode != TASK_MODE_AUTO
            {
                let _ = task_rust_emc_operator_error_kind(0, ptr::null());
            } else {
                if c.mode == TASK_MODE_MANUAL && *e.task_mode != TASK_MODE_MANUAL {
                    let _ = task_rust_emc_task_abort();
                    (e.mdi_execute_abort)();
                    let _was_open = *e.taskplanopen;
                    let _ = task_rust_emc_plan_close();
                    *e.emc_task_command = ptr::null_mut();
                    task_rust_emc_interp_list_clear();
                    *e.task_current_line = 0;
                    *e.task_interp_state = TASK_INTERP_IDLE;
                    *e.task_exec_state = EXEC_DONE;
                    *e.stepping = 0;
                    *e.stepping_wait = 0;
                    (e.queue_synch)();
                }
                retval = task_rust_emc_task_set_mode(c.mode);
            }
        }
        EMC_TASK_SET_STATE_TYPE => retval = task_rust_emc_task_set_state(c.state),
        EMC_TASK_PLAN_CLOSE_TYPE => {
            retval = task_rust_emc_plan_close();
            if retval > INTERP_MIN_ERROR {
                let _ = task_rust_emc_operator_error_kind(1, ptr::null());
                retval = -1;
            } else {
                retval = 0;
            }
        }
        EMC_TASK_PLAN_OPEN_TYPE => {
            retval = task_rust_emc_plan_open(c.str1);
            if retval > INTERP_MIN_ERROR {
                retval = -1;
            }
            if retval == -1 {
                let _ = task_rust_emc_operator_error_kind(2, c.str1);
            } else {
                copy_linelen(e.task_file, c.str1);
                retval = 0;
            }
        }
        EMC_TASK_PLAN_EXECUTE_TYPE => {
            *e.stepping = 0;
            *e.stepping_wait = 0;
            if task_rust_emc_all_homed() == 0 && *e.no_force_homing == 0 {
                let _ = task_rust_emc_operator_error_kind(3, ptr::null());
                retval = -1;
            } else if *e.task_mode != TASK_MODE_MDI {
                let _ = task_rust_emc_operator_error_kind(4, ptr::null());
                retval = -1;
            } else {
                *e.task_interp_state = TASK_INTERP_READING;
                let command0 = if c.str1.is_null() { 0 } else { *c.str1 as u8 };
                if command0 != 0 {
                    let cmd_ptr = if command0 == 0xff {
                        ptr::null()
                    } else {
                        copy_linelen(e.task_command, c.str1);
                        c.str1
                    };
                    let mut level = task_rust_emc_plan_level();
                    if *e.task_mode == TASK_MODE_MDI && *e.mdi_level < 0 {
                        *e.mdi_level = level;
                    }
                    let exec_ret = task_rust_emc_plan_execute(cmd_ptr, 0);
                    level = task_rust_emc_plan_level();
                    if *e.task_mode == TASK_MODE_MDI {
                        if *e.mdi_level == level {
                            *e.mdi_level = -1;
                        } else if level > 0 {
                            if exec_ret == INTERP_ERROR {
                                *e.mdi_next = 0;
                            } else {
                                *e.mdi_next = 1;
                            }
                        }
                    }
                    if exec_ret == INTERP_EXECUTE_FINISH {
                        *e.mdi_wait = 1;
                        let _ = task_rust_emc_plan_set_wait();
                        (e.queue_synch)();
                        retval = 0;
                    } else if exec_ret == INTERP_ERROR {
                        task_rust_emc_interp_list_clear();
                        let _ = task_rust_emc_task_abort();
                        let _ = task_rust_emc_io_abort(EMC_ABORT_INTERPRETER_ERROR_MDI);
                        let n = *e.motion_spindles;
                        let mut s = 0;
                        while s < n {
                            let _ = task_rust_emc_spindle_abort(s);
                            s += 1;
                        }
                        (e.mdi_execute_abort)();
                        let _ = task_rust_emc_abort_cleanup(
                            EMC_ABORT_INTERPRETER_ERROR_MDI,
                            c"interpreter error during MDI".as_ptr(),
                        );
                        retval = -1;
                    } else if exec_ret == INTERP_EXIT
                        || exec_ret == INTERP_ENDFILE
                        || exec_ret == INTERP_FILE_NOT_OPEN
                    {
                        retval = -1;
                    } else {
                        retval = 0;
                    }
                }
            }
        }
        EMC_TASK_PLAN_RUN_TYPE => {
            if task_rust_emc_all_homed() == 0 && *e.no_force_homing == 0 {
                let _ = task_rust_emc_operator_error_kind(5, ptr::null());
                retval = -1;
            } else {
                *e.stepping = 0;
                *e.stepping_wait = 0;
                if *e.taskplanopen == 0 && *e.task_file != 0 {
                    let _ = task_rust_emc_plan_open(e.task_file);
                }
                *e.program_start_line = c.line;
                *e.task_interp_state = TASK_INTERP_READING;
                *e.task_paused = 0;
                retval = 0;
            }
        }
        EMC_TASK_PLAN_PAUSE_TYPE => {
            let _ = task_rust_emc_traj_pause();
            if *e.task_interp_state != TASK_INTERP_PAUSED {
                *e.interp_resume_state = *e.task_interp_state;
            }
            *e.task_interp_state = TASK_INTERP_PAUSED;
            *e.task_paused = 1;
            retval = 0;
        }
        EMC_TASK_PLAN_OPTIONAL_STOP_TYPE => {
            if task_rust_emc_optional_stop() != 0 {
                let _ = task_rust_emc_traj_pause();
                if *e.task_interp_state != TASK_INTERP_PAUSED {
                    *e.interp_resume_state = *e.task_interp_state;
                }
                *e.task_interp_state = TASK_INTERP_PAUSED;
                *e.task_paused = 1;
            }
            retval = 0;
        }
        EMC_TASK_PLAN_REVERSE_TYPE => {
            let _ = task_rust_emc_traj_reverse();
            retval = 0;
        }
        EMC_TASK_PLAN_FORWARD_TYPE => {
            let _ = task_rust_emc_traj_forward();
            retval = 0;
        }
        EMC_TASK_PLAN_RESUME_TYPE => {
            let _ = task_rust_emc_traj_resume();
            *e.task_interp_state = *e.interp_resume_state;
            *e.task_paused = 0;
            *e.stepping = 0;
            *e.stepping_wait = 0;
            retval = 0;
        }
        EMC_TASK_PLAN_END_TYPE => retval = 0,
        EMC_TASK_PLAN_INIT_TYPE => {
            retval = task_rust_emc_plan_init();
            if retval > INTERP_MIN_ERROR {
                retval = -1;
            }
        }
        EMC_TASK_PLAN_SYNCH_TYPE => {
            retval = task_rust_emc_plan_synch();
            if retval > INTERP_MIN_ERROR {
                retval = -1;
            }
        }
        EMC_TASK_PLAN_SET_OPTIONAL_STOP_TYPE => {
            let _ = task_rust_emc_plan_set_optional_stop(c.state_bool);
            retval = 0;
        }
        EMC_TASK_PLAN_SET_BLOCK_DELETE_TYPE => {
            let _ = task_rust_emc_plan_set_block_delete(c.state_bool);
            retval = 0;
        }
        EMC_EXEC_PLUGIN_CALL_TYPE => retval = task_rust_emc_plugin_call(c.cmd_ptr),
        EMC_IO_PLUGIN_CALL_TYPE => retval = task_rust_emc_io_plugin_call(c.cmd_ptr),
        _ => retval = 0,
    }
    retval
}

// ---------------------------------------------------------------------------
// P2-04 F: interpreter/plan adapter functions (emctask.cc)
// ---------------------------------------------------------------------------

extern "C" {
    fn task_rust_interp_open(filename: *const c_char) -> i32;
    fn task_rust_interp_read() -> i32;
    fn task_rust_interp_execute(command: *const c_char) -> i32;
    fn task_rust_interp_execute_line(command: *const c_char, line: i32) -> i32;
    fn task_rust_interp_synch() -> i32;
    fn task_rust_interp_close() -> i32;
    fn task_rust_interp_reset() -> i32;
    fn task_rust_interp_line() -> i32;
    fn task_rust_interp_call_level() -> i32;
    fn task_rust_interp_command(dst: *mut c_char);
    fn task_rust_interp_on_abort(reason: i32, message: *const c_char) -> i32;
    fn task_rust_interp_exit();
    fn task_rust_canon_finish();
    fn task_rust_canon_set_optional_stop(state: i32);
    fn task_rust_canon_set_block_delete(state: i32);
}

#[repr(C)]
pub struct InterpEnv {
    pub plan_wait: *mut i32,
    pub taskplanopen: *mut i32,
    pub task_motion_line: *mut i32,
    pub task_current_line: *mut i32,
    pub task_read_line: *mut i32,
    pub task_file: *mut c_char,
    pub motion_inpos: *mut bool,
    pub print_interp_error: unsafe extern "C" fn(i32),
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_plan_set_wait(env: *mut InterpEnv) -> i32 {
    if !env.is_null() {
        *(*env).plan_wait = 1;
    }
    0
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_plan_is_wait(env: *mut InterpEnv) -> i32 {
    if env.is_null() {
        0
    } else {
        *(*env).plan_wait
    }
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_plan_clear_wait(env: *mut InterpEnv) -> i32 {
    if !env.is_null() {
        *(*env).plan_wait = 0;
    }
    0
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_plan_set_optional_stop(env: *mut InterpEnv, state: i32) -> i32 {
    let _ = env;
    task_rust_canon_set_optional_stop(if state != 0 { 1 } else { 0 });
    0
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_plan_set_block_delete(env: *mut InterpEnv, state: i32) -> i32 {
    let _ = env;
    task_rust_canon_set_block_delete(if state != 0 { 1 } else { 0 });
    0
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_plan_synch(env: *mut InterpEnv) -> i32 {
    let _ = env;
    let retval = task_rust_interp_synch();
    if retval == INTERP_ERROR {
        let _ = task_rust_emc_task_abort();
    }
    retval
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_plan_exit(env: *mut InterpEnv) {
    let _ = env;
    task_rust_interp_exit();
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_plan_open(
    env: *mut InterpEnv,
    file: *const c_char,
) -> i32 {
    if env.is_null() {
        return -1;
    }
    let e = &env.read();
    if !e.task_motion_line.is_null() {
        *e.task_motion_line = 0;
    }
    if !e.task_current_line.is_null() {
        *e.task_current_line = 0;
    }
    if !e.task_read_line.is_null() {
        *e.task_read_line = 0;
    }
    let retval = task_rust_interp_open(file);
    if retval > INTERP_MIN_ERROR {
        (e.print_interp_error)(retval);
        return retval;
    }
    *e.taskplanopen = 1;
    retval
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_plan_read(env: *mut InterpEnv) -> i32 {
    if env.is_null() {
        return -1;
    }
    let e = &env.read();
    let mut retval = task_rust_interp_read();
    if retval == INTERP_FILE_NOT_OPEN {
        if !e.task_file.is_null() && *e.task_file != 0 {
            retval = task_rust_interp_open(e.task_file);
            if retval > INTERP_MIN_ERROR {
                (e.print_interp_error)(retval);
            }
            retval = task_rust_interp_read();
        }
    }
    if retval > INTERP_MIN_ERROR {
        (e.print_interp_error)(retval);
    }
    retval
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_plan_execute(
    env: *mut InterpEnv,
    command: *const c_char,
) -> i32 {
    if env.is_null() {
        return -1;
    }
    let e = &env.read();
    let inpos = if e.motion_inpos.is_null() {
        false
    } else {
        *e.motion_inpos
    };
    if !command.is_null() {
        if *command != 0 && inpos {
            let _ = task_rust_interp_synch();
        }
    }
    let retval = task_rust_interp_execute(command);
    if retval > INTERP_MIN_ERROR {
        (e.print_interp_error)(retval);
    }
    if !command.is_null() {
        task_rust_canon_finish();
    }
    retval
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_plan_execute_line(
    env: *mut InterpEnv,
    command: *const c_char,
    line: i32,
) -> i32 {
    if env.is_null() {
        return -1;
    }
    let e = &env.read();
    let retval = task_rust_interp_execute_line(command, line);
    if retval > INTERP_MIN_ERROR {
        (e.print_interp_error)(retval);
    }
    if !command.is_null() {
        task_rust_canon_finish();
    }
    retval
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_plan_close(env: *mut InterpEnv) -> i32 {
    if env.is_null() {
        return -1;
    }
    let e = &env.read();
    let retval = task_rust_interp_close();
    if retval > INTERP_MIN_ERROR {
        (e.print_interp_error)(retval);
    }
    *e.taskplanopen = 0;
    retval
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_plan_reset(env: *mut InterpEnv) -> i32 {
    if env.is_null() {
        return -1;
    }
    let e = &env.read();
    let retval = task_rust_interp_reset();
    if retval > INTERP_MIN_ERROR {
        (e.print_interp_error)(retval);
    }
    retval
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_plan_line(env: *mut InterpEnv) -> i32 {
    let _ = env;
    task_rust_interp_line()
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_plan_level(env: *mut InterpEnv) -> i32 {
    let _ = env;
    task_rust_interp_call_level()
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_plan_command(
    env: *mut InterpEnv,
    cmd: *mut c_char,
) -> i32 {
    let _ = env;
    task_rust_interp_command(cmd);
    0
}

#[no_mangle]
pub unsafe extern "C" fn rust_task_abort_cleanup(
    env: *mut InterpEnv,
    reason: i32,
    message: *const c_char,
) -> i32 {
    let status = task_rust_interp_on_abort(reason, message);
    if status > INTERP_MIN_ERROR && !env.is_null() {
        ((*env).print_interp_error)(status);
    }
    status
}
