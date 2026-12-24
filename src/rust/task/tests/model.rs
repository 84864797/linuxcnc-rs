// SPDX-License-Identifier: GPL-2.0-only
//! Tests for the task execution state machine ported from emctaskmain.cc.
use linuxcnc_task::*;
use std::collections::{HashMap, VecDeque};
use std::ffi::CStr;
use std::os::raw::c_char;
use std::ptr;
use std::sync::Mutex;
use std::sync::atomic::{AtomicI32, AtomicUsize, Ordering};


static ISSUE_LOG: Mutex<Vec<String>> = Mutex::new(Vec::new());
static ISSUE_PLAN_EXECUTE_RC: AtomicI32 = AtomicI32::new(0);
static ISSUE_PLAN_LEVEL: AtomicI32 = AtomicI32::new(0);
static ISSUE_PLAN_OPEN_RC: AtomicI32 = AtomicI32::new(0);
static ISSUE_PLAN_CLOSE_RC: AtomicI32 = AtomicI32::new(0);
static ISSUE_PLAN_INIT_RC: AtomicI32 = AtomicI32::new(0);
static ISSUE_PLAN_SYNCH_RC: AtomicI32 = AtomicI32::new(0);
static ISSUE_ALL_HOMED: AtomicI32 = AtomicI32::new(0);
static ISSUE_OPTIONAL_STOP: AtomicI32 = AtomicI32::new(0);
static ISSUE_NOW: Mutex<f64> = Mutex::new(0.0);
fn issue_now() -> f64 { *ISSUE_NOW.lock().unwrap() }
static ISSUE_MDI_ABORT_CALLS: AtomicUsize = AtomicUsize::new(0);
static ISSUE_QUEUE_SYNCH_CALLS: AtomicUsize = AtomicUsize::new(0);
static ISSUE_INTERP_OPEN_RC: AtomicI32 = AtomicI32::new(0);
static ISSUE_INTERP_READ_RC: AtomicI32 = AtomicI32::new(0);
static ISSUE_INTERP_EXECUTE_RC: AtomicI32 = AtomicI32::new(0);
static ISSUE_INTERP_EXECUTE_LINE_RC: AtomicI32 = AtomicI32::new(0);
static ISSUE_INTERP_SYNCH_RC: AtomicI32 = AtomicI32::new(0);
static ISSUE_INTERP_CLOSE_RC: AtomicI32 = AtomicI32::new(0);
static ISSUE_INTERP_RESET_RC: AtomicI32 = AtomicI32::new(0);
static ISSUE_INTERP_LINE: AtomicI32 = AtomicI32::new(0);
static ISSUE_INTERP_CALL_LEVEL: AtomicI32 = AtomicI32::new(0);
static ISSUE_INTERP_ON_ABORT_RC: AtomicI32 = AtomicI32::new(0);
static ISSUE_PRINT_ERRORS: Mutex<Vec<i32>> = Mutex::new(Vec::new());
unsafe extern "C" fn cb_interp_print_error(retval: i32) {
    ISSUE_PRINT_ERRORS.lock().unwrap().push(retval);
}

fn issue_log(name: &str, nums: &[f64], strs: &[*const c_char]) {
    let mut s = String::new();
    s.push_str(name);
    s.push_str(" nums=[");
    for (i, n) in nums.iter().enumerate() {
        if i > 0 { s.push(','); }
        s.push_str(&format!("{:.6}", n));
    }
    s.push_str("] strs=[");
    for (i, p) in strs.iter().enumerate() {
        if i > 0 { s.push(','); }
        if p.is_null() {
            s.push_str("<null>");
        } else {
            s.push_str(&format!("{:?}", unsafe { CStr::from_ptr(*p) }.to_string_lossy()));
        }
    }
    s.push(']');
    ISSUE_LOG.lock().unwrap().push(s);
}

fn issue_log_take() -> Vec<String> {
    let mut g = ISSUE_LOG.lock().unwrap();
    let v = g.clone();
    g.clear();
    v
}

include!("issue_mocks.inc");

const EXEC_ERROR: i32 = 1;
const EXEC_DONE: i32 = 2;
const EXEC_WAIT_MOTION: i32 = 3;
const EXEC_WAIT_MOTION_QUEUE: i32 = 4;
const EXEC_WAIT_IO: i32 = 5;
const EXEC_WAIT_MOTION_AND_IO: i32 = 7;
const EXEC_WAIT_DELAY: i32 = 8;
const EXEC_WAIT_SYSTEM_CMD: i32 = 9;
const EXEC_WAIT_SPINDLE_ORIENTED: i32 = 10;

const RCS_DONE: i32 = 1;
const RCS_ERROR: i32 = 3;

const EMC_OPERATOR_ERROR_TYPE: i32 = 11;
const EMC_SYSTEM_CMD_TYPE: i32 = 30;
const EMC_TRAJ_SET_VELOCITY_TYPE: i32 = 205;
const EMC_TRAJ_DELAY_TYPE: i32 = 219;
const EMC_TRAJ_LINEAR_MOVE_TYPE: i32 = 220;
const EMC_TRAJ_SET_OFFSET_TYPE: i32 = 223;
const EMC_TRAJ_PROBE_TYPE: i32 = 229;
const EMC_MOTION_SET_AOUT_TYPE: i32 = 304;
const EMC_MOTION_SET_DOUT_TYPE: i32 = 305;
const EMC_MOTION_ADAPTIVE_TYPE: i32 = 306;
const EMC_TASK_PLAN_END_TYPE: i32 = 513;
const EMC_TASK_PLAN_RUN_TYPE: i32 = 507;
const EMC_TOOL_PREPARE_TYPE: i32 = 1104;
const EMC_TOOL_LOAD_TYPE: i32 = 1105;
const EMC_AUX_INPUT_WAIT_TYPE: i32 = 1209;
const EMC_SPINDLE_WAIT_ORIENT_COMPLETE_TYPE: i32 = 1318;
const EMC_COOLANT_MIST_ON_TYPE: i32 = 1404;
const EMC_LUBE_ON_TYPE: i32 = 1504;
const EMC_EXEC_PLUGIN_CALL_TYPE: i32 = 1112;
const EMC_UNKNOWN_TYPE: i32 = 999999;

#[derive(Default)]
struct Mock {
    issue_rc: i32,
    issue_calls: i32,
    abort_calls: i32,
    io_aborts: Vec<i32>,
    spindle_aborts: Vec<i32>,
    mdi_aborts: i32,
    plan_close_calls: i32,
    plan_reset_calls: i32,
    abort_cleanup: Vec<i32>,
    queue_synch_calls: i32,
    plan_level: i32,
    motion_ids: Vec<i32>,
    operator_errors: Vec<String>,
    orient_state: i32,
    report_faults_calls: i32,
    synch_di: Vec<i32>,
    spindle_count: i32,
    now: f64,
    interp_cmds: VecDeque<usize>,
    interp_next_line: i32,
    interp_clear_calls: i32,
    command_types: HashMap<usize, i32>,
    command_now: HashMap<usize, i32>,
    log_lines: Vec<String>,
    // task control (P2-04 B)
    jogging: i32,
    all_homed: i32,
    traj_modes: Vec<i32>,
    plan_synch_calls: i32,
    motion_abort_calls: i32,
    joint_disabled: Vec<i32>,
    traj_disable_calls: i32,
    lube_off_calls: i32,
    joint_unhomes: Vec<i32>,
    traj_enable_calls: i32,
    joint_enabled: Vec<i32>,
    lube_on_calls: i32,
    aux_estop_off_calls: i32,
    aux_estop_on_calls: i32,
    interp_list_clear_calls: i32,
    restore_calls: i32,
    restore_tag: i32,
    interp_file_calls: i32,
    active_modes_calls: i32,
    active_modes_rc: i32,
    active_g_codes_calls: i32,
    active_m_codes_calls: i32,
    active_settings_calls: i32,
    optional_stop: i32,
    block_delete: i32,
    // task plan/readahead/MDI (P2-04 C)
    plan_wait: i32,
    plan_clear_wait_calls: i32,
    plan_read_calls: i32,
    plan_read_q: VecDeque<i32>,
    plan_line_q: VecDeque<i32>,
    plan_command_calls: i32,
    plan_execute_rc: i32,
    plan_set_wait_calls: i32,
    plan_interp_len: i32,
    plan_interp_q: VecDeque<usize>,
    plan_mdi_q: VecDeque<usize>,
    mdi_queue_len_calls: i32,
    mdi_pop_to_interp_calls: i32,
    mdi_empty_execute_calls: i32,
    mdi_abort_logs: Vec<i32>,
    mdi_done_logs: i32,
    operator_error_msgs: Vec<usize>,
    abort_cleanup_msgs: Vec<(i32, String)>,
    current_command_type: i32,
    canon_update_calls: i32,
    // emcTaskPlan dispatch (P2-04 D)
    plan_cmd_serials: HashMap<usize, i32>,
    current_command_ptr: usize,
    issue_cmds: Vec<usize>,
    queue_cmds: Vec<usize>,
    issue_synch_calls: i32,
    issue_run_rc: i32,
    issue_run_calls: i32,
    operator_error_type_log: Vec<(i32, i32)>,
    allow_idle: i32,
    traj_pause_calls: i32,
    traj_step_calls: i32,
    readahead_reading_calls: i32,
    readahead_waiting_calls: i32,
    mdi_hook_calls: i32,
    external_offset_applied: i32,
    mdi_append_calls: i32,
}

static MOCK: Mutex<Option<Mock>> = Mutex::new(None);
static TEST_LOCK: Mutex<()> = Mutex::new(());

struct MockGuard;
impl Drop for MockGuard {
    fn drop(&mut self) {
        *MOCK.lock().unwrap() = None;
    }
}

fn reset_mock() -> MockGuard {
    *MOCK.lock().unwrap() = Some(Mock {
        spindle_count: 0,
        ..Default::default()
    });
    MockGuard
}

fn reset_mock_data() {
    *MOCK.lock().unwrap() = Some(Mock {
        spindle_count: 0,
        ..Default::default()
    });
}

fn mock<F: FnOnce(&mut Mock)>(f: F) {
    let mut g = MOCK.lock().unwrap();
    f(g.as_mut().unwrap());
}

fn with_mock<F: FnOnce(&Mock) -> R, R>(f: F) -> R {
    let g = MOCK.lock().unwrap();
    f(g.as_ref().unwrap())
}

unsafe extern "C" fn cb_issue_command(_cmd: *mut std::ffi::c_void) -> i32 {
    let mut m = MOCK.lock().unwrap();
    let m = m.as_mut().unwrap();
    m.issue_calls += 1;
    m.issue_rc
}
unsafe extern "C" fn cb_task_abort() -> i32 {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().abort_calls += 1;
    0
}
unsafe extern "C" fn cb_io_abort(reason: i32) -> i32 {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().io_aborts.push(reason);
    0
}
unsafe extern "C" fn cb_spindle_abort(s: i32) -> i32 {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().spindle_aborts.push(s);
    0
}
unsafe extern "C" fn cb_mdi_abort() {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().mdi_aborts += 1;
}
unsafe extern "C" fn cb_plan_close() -> i32 {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().plan_close_calls += 1;
    0
}
unsafe extern "C" fn cb_plan_reset() -> i32 {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().plan_reset_calls += 1;
    0
}
unsafe extern "C" fn cb_abort_cleanup(reason: i32) {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().abort_cleanup.push(reason);
}
unsafe extern "C" fn cb_queue_synch() {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().queue_synch_calls += 1;
}
unsafe extern "C" fn cb_plan_level() -> i32 {
    with_mock(|m| m.plan_level)
}
unsafe extern "C" fn cb_set_motion_id(line: i32) {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().motion_ids.push(line);
}
unsafe extern "C" fn cb_operator_error_text(msg: *const c_char) {
    let s = unsafe { CStr::from_ptr(msg) }.to_str().unwrap().to_string();
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().operator_errors.push(s);
}
unsafe extern "C" fn cb_operator_error_orient_fault(code: i32) {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().operator_errors.push(format!("fault {code}"));
}
unsafe extern "C" fn cb_orient_state() -> i32 {
    with_mock(|m| m.orient_state)
}
unsafe extern "C" fn cb_report_orient_faults() {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().report_faults_calls += 1;
}
unsafe extern "C" fn cb_synch_di(index: i32) -> i32 {
    with_mock(|m| m.synch_di.get(index as usize).copied().unwrap_or(0))
}
unsafe extern "C" fn cb_spindle_count() -> i32 {
    with_mock(|m| m.spindle_count)
}
unsafe extern "C" fn cb_now() -> f64 {
    with_mock(|m| m.now)
}
unsafe extern "C" fn cb_interp_get() -> *mut std::ffi::c_void {
    let mut g = MOCK.lock().unwrap();
    let m = g.as_mut().unwrap();
    match m.interp_cmds.pop_front() {
        Some(v) => v as *mut std::ffi::c_void,
        None => ptr::null_mut(),
    }
}
unsafe extern "C" fn cb_interp_line_number() -> i32 {
    with_mock(|m| m.interp_next_line)
}
unsafe extern "C" fn cb_interp_clear() {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().interp_clear_calls += 1;
}
unsafe extern "C" fn cb_command_type(cmd: *mut std::ffi::c_void) -> i32 {
    let key = cmd as usize;
    with_mock(|m| m.command_types.get(&key).copied().unwrap_or(0))
}
unsafe extern "C" fn cb_command_now(cmd: *mut std::ffi::c_void) -> i32 {
    let key = cmd as usize;
    with_mock(|m| m.command_now.get(&key).copied().unwrap_or(0))
}
unsafe extern "C" fn cb_log_line(msg: *const c_char) {
    let s = unsafe { CStr::from_ptr(msg) }.to_str().unwrap().to_string();
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().log_lines.push(s);
}

struct Fixture {
    task_command: *mut std::ffi::c_void,
    stepping: i32,
    stepping_wait: i32,
    stepped_line: i32,
    task_eager: i32,
    system_cmd_pid: i32,
    aux_input_wait_index: i32,
    aux_input_wait_type: i32,
    task_exec_delay_timeout: f64,
    exec_state: i32,
    current_line: i32,
    call_level: i32,
    delay_left: f64,
    input_timeout: bool,
    interp_state: i32,
    queue_full: bool,
    motion_status: i32,
    io_status: i32,
}

impl Fixture {
    fn new() -> Fixture {
        Fixture {
            task_command: ptr::null_mut(),
            stepping: 0,
            stepping_wait: 0,
            stepped_line: 0,
            task_eager: 0,
            system_cmd_pid: 0,
            aux_input_wait_index: -1,
            aux_input_wait_type: 0,
            task_exec_delay_timeout: 0.0,
            exec_state: EXEC_DONE,
            current_line: 0,
            call_level: 0,
            delay_left: 0.0,
            input_timeout: false,
            interp_state: 1,
            queue_full: false,
            motion_status: RCS_DONE,
            io_status: RCS_DONE,
        }
    }

    fn env(&mut self) -> TaskExecEnv {
        TaskExecEnv {
            task_command: &mut self.task_command,
            stepping: &mut self.stepping,
            stepping_wait: &mut self.stepping_wait,
            stepped_line: &mut self.stepped_line,
            task_eager: &mut self.task_eager,
            system_cmd_pid: &mut self.system_cmd_pid,
            aux_input_wait_index: &mut self.aux_input_wait_index,
            aux_input_wait_type: &mut self.aux_input_wait_type,
            task_exec_delay_timeout: &mut self.task_exec_delay_timeout,
            exec_state: &mut self.exec_state,
            current_line: &mut self.current_line,
            call_level: &mut self.call_level,
            delay_left: &mut self.delay_left,
            input_timeout: &mut self.input_timeout,
            interp_state: &mut self.interp_state,
            queue_full: &mut self.queue_full,
            motion_status: &mut self.motion_status,
            io_status: &mut self.io_status,
            issue_command: cb_issue_command,
            task_abort: cb_task_abort,
            io_abort: cb_io_abort,
            spindle_abort: cb_spindle_abort,
            mdi_abort: cb_mdi_abort,
            plan_close: cb_plan_close,
            plan_reset: cb_plan_reset,
            abort_cleanup: cb_abort_cleanup,
            queue_synch: cb_queue_synch,
            plan_level: cb_plan_level,
            set_motion_id: cb_set_motion_id,
            operator_error_text: cb_operator_error_text,
            operator_error_orient_fault: cb_operator_error_orient_fault,
            orient_state: cb_orient_state,
            report_orient_faults: cb_report_orient_faults,
            synch_di: cb_synch_di,
            spindle_count: cb_spindle_count,
            now: cb_now,
            interp_get: cb_interp_get,
            interp_line_number: cb_interp_line_number,
            interp_clear: cb_interp_clear,
            command_type: cb_command_type,
            command_now: cb_command_now,
            log_line: cb_log_line,
        }
    }
}

fn execute(f: &mut Fixture) -> i32 {
    let mut env = f.env();
    unsafe { rust_task_execute(&mut env) }
}

#[test]
fn preconditions_mapping() {
    let done = EXEC_DONE;
    let motion = EXEC_WAIT_MOTION;
    let mio = EXEC_WAIT_MOTION_AND_IO;
    let io = EXEC_WAIT_IO;
    let cases = [
        (EMC_OPERATOR_ERROR_TYPE, 0, mio),
        (EMC_SYSTEM_CMD_TYPE, 0, mio),
        (EMC_TRAJ_PROBE_TYPE, 0, mio),
        (EMC_AUX_INPUT_WAIT_TYPE, 0, mio),
        (EMC_SPINDLE_WAIT_ORIENT_COMPLETE_TYPE, 0, mio),
        (EMC_TRAJ_LINEAR_MOVE_TYPE, 0, io),
        (EMC_TRAJ_SET_VELOCITY_TYPE, 0, io),
        (EMC_TRAJ_SET_OFFSET_TYPE, 0, motion),
        (EMC_TRAJ_DELAY_TYPE, 0, mio),
        (EMC_TOOL_LOAD_TYPE, 0, mio),
        (EMC_TOOL_PREPARE_TYPE, 0, io),
        (EMC_COOLANT_MIST_ON_TYPE, 0, mio),
        (EMC_LUBE_ON_TYPE, 0, io),
        (EMC_TASK_PLAN_RUN_TYPE, 0, mio),
        (EMC_TASK_PLAN_END_TYPE, 0, mio),
        (EMC_MOTION_SET_AOUT_TYPE, 0, done),
        (EMC_MOTION_SET_AOUT_TYPE, 1, motion),
        (EMC_MOTION_SET_DOUT_TYPE, 0, done),
        (EMC_MOTION_SET_DOUT_TYPE, 1, motion),
        (EMC_MOTION_ADAPTIVE_TYPE, 0, motion),
        (EMC_EXEC_PLUGIN_CALL_TYPE, 0, done),
        (EMC_UNKNOWN_TYPE, 0, EXEC_ERROR),
    ];
    for &(t, now, exp) in &cases {
        assert_eq!(
            rust_task_check_preconditions(t, now),
            exp,
            "type={t} now={now}"
        );
    }
}
#[test]
fn postconditions_mapping() {
    let cases = [
        (EMC_OPERATOR_ERROR_TYPE, EXEC_DONE),
        (EMC_SYSTEM_CMD_TYPE, EXEC_WAIT_SYSTEM_CMD),
        (EMC_TRAJ_LINEAR_MOVE_TYPE, EXEC_DONE),
        (EMC_TRAJ_SET_OFFSET_TYPE, EXEC_DONE),
        (EMC_TRAJ_PROBE_TYPE, EXEC_DONE),
        (EMC_TOOL_LOAD_TYPE, EXEC_DONE),
        (EMC_SPINDLE_WAIT_ORIENT_COMPLETE_TYPE, EXEC_WAIT_SPINDLE_ORIENTED),
        (EMC_TRAJ_DELAY_TYPE, EXEC_WAIT_DELAY),
        (EMC_AUX_INPUT_WAIT_TYPE, EXEC_WAIT_DELAY),
        (EMC_MOTION_SET_AOUT_TYPE, EXEC_DONE),
        (EMC_TASK_PLAN_RUN_TYPE, EXEC_DONE),
        (EMC_EXEC_PLUGIN_CALL_TYPE, EXEC_DONE),
        (EMC_UNKNOWN_TYPE, EXEC_DONE),
    ];
    for &(t, exp) in &cases {
        assert_eq!(rust_task_check_postconditions(t), exp, "type={t}");
    }
}
#[test]
fn done_fetches_command_then_issues_it() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    mock(|m| {
        m.interp_cmds.push_back(0x1000);
        m.command_types.insert(0x1000, EMC_TRAJ_LINEAR_MOVE_TYPE);
        m.plan_level = 3;
        m.interp_next_line = 7;
    });
    let mut f = Fixture::new();
    assert_eq!(execute(&mut f), 0);
    assert_eq!(f.task_command as usize, 0x1000);
    assert_eq!(f.current_line, 7);
    assert_eq!(f.call_level, 3);
    assert_eq!(f.task_eager, 1);
    assert_eq!(f.exec_state, EXEC_WAIT_IO);
    with_mock(|m| {
        assert_eq!(m.motion_ids, vec![7]);
        assert_eq!(m.issue_calls, 0);
    });

    // next cycle: the command is outstanding -> issue + postconditions
    f.exec_state = EXEC_DONE;
    assert_eq!(execute(&mut f), 0);
    assert_eq!(f.exec_state, EXEC_DONE);
    assert_eq!(f.task_eager, 1);
    assert!(f.task_command.is_null());
    with_mock(|m| assert_eq!(m.issue_calls, 1));

}
#[test]
fn issue_failure_sets_error() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    mock(|m| {
        m.interp_cmds.push_back(0x2000);
        m.command_types.insert(0x2000, EMC_TRAJ_LINEAR_MOVE_TYPE);
        m.issue_rc = 1;
    });
    let mut f = Fixture::new();
    assert_eq!(execute(&mut f), 0);
    // the command is now outstanding; simulate a retry at EXEC_DONE
    f.exec_state = EXEC_DONE;
    assert_eq!(execute(&mut f), -1);
    assert_eq!(f.exec_state, EXEC_ERROR);
    assert!(f.task_command.is_null());
}
#[test]
fn queue_full_defers_to_motion_queue_wait() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    mock(|m| {
        m.interp_cmds.push_back(0x3000);
        m.command_types.insert(0x3000, EMC_TRAJ_LINEAR_MOVE_TYPE);
    });
    // queueFull at entry blocks fetching the next command (original check)
    let mut f = Fixture::new();
    f.queue_full = true;
    assert_eq!(execute(&mut f), 0);
    assert!(f.task_command.is_null());
    assert_eq!(f.exec_state, EXEC_DONE);

    // an outstanding command in WAITING_FOR_MOTION_QUEUE resumes when the
    // queue drains
    let mut f2 = Fixture::new();
    f2.exec_state = EXEC_WAIT_MOTION_QUEUE;
    f2.task_command = 0x3000 as *mut std::ffi::c_void;
    f2.queue_full = false;
    assert_eq!(execute(&mut f2), 0);
    assert_eq!(f2.exec_state, EXEC_WAIT_IO);
    assert_eq!(f2.task_eager, 1);
}
#[test]
fn motion_io_waits_and_errors() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    let mut f = Fixture::new();
    f.exec_state = EXEC_WAIT_MOTION;
    f.motion_status = RCS_DONE;
    assert_eq!(execute(&mut f), 0);
    assert_eq!(f.exec_state, EXEC_DONE);
    assert_eq!(f.task_eager, 1);

    f = Fixture::new();
    f.exec_state = EXEC_WAIT_MOTION;
    f.motion_status = RCS_ERROR;
    execute(&mut f);
    assert_eq!(f.exec_state, EXEC_ERROR);

    f = Fixture::new();
    f.exec_state = EXEC_WAIT_IO;
    f.io_status = RCS_DONE;
    execute(&mut f);
    assert_eq!(f.exec_state, EXEC_DONE);

    f = Fixture::new();
    f.exec_state = EXEC_WAIT_IO;
    f.io_status = RCS_ERROR;
    execute(&mut f);
    assert_eq!(f.exec_state, EXEC_ERROR);

    f = Fixture::new();
    f.exec_state = EXEC_WAIT_MOTION_AND_IO;
    f.motion_status = RCS_DONE;
    f.io_status = RCS_DONE;
    execute(&mut f);
    assert_eq!(f.exec_state, EXEC_DONE);
    assert_eq!(f.task_eager, 1);

    f = Fixture::new();
    f.exec_state = EXEC_WAIT_MOTION_AND_IO;
    f.motion_status = RCS_ERROR;
    f.io_status = RCS_DONE;
    execute(&mut f);
    assert_eq!(f.exec_state, EXEC_ERROR);

    f = Fixture::new();
    f.exec_state = EXEC_WAIT_MOTION_AND_IO;
    f.motion_status = RCS_DONE;
    f.io_status = RCS_ERROR;
    execute(&mut f);
    assert_eq!(f.exec_state, EXEC_ERROR);
}
#[test]
fn paused_and_queue_full_block_fetch() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    mock(|m| {
        m.interp_cmds.push_back(0x4000);
        m.command_types.insert(0x4000, EMC_TRAJ_LINEAR_MOVE_TYPE);
    });
    let mut f = Fixture::new();
    f.interp_state = 3; // PAUSED
    execute(&mut f);
    assert!(f.task_command.is_null());
    assert_eq!(f.exec_state, EXEC_DONE);

    let mut f2 = Fixture::new();
    f2.queue_full = true;
    execute(&mut f2);
    assert_eq!(f2.exec_state, EXEC_DONE);
}
#[test]
fn exec_error_aborts_and_clears_everything() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    mock(|m| {
        m.spindle_count = 2;
        m.plan_level = 5;
    });
    let mut f = Fixture::new();
    f.exec_state = EXEC_ERROR;
    f.current_line = 42;
    f.interp_state = 2;
    f.stepping = 1;
    f.stepping_wait = 1;
    f.task_command = 0x5000 as *mut std::ffi::c_void;
    assert_eq!(execute(&mut f), -1);
    assert_eq!(f.exec_state, EXEC_DONE);
    assert_eq!(f.current_line, 0);
    assert_eq!(f.interp_state, 1);
    assert_eq!(f.stepping, 0);
    assert_eq!(f.stepping_wait, 0);
    assert!(f.task_command.is_null());
    with_mock(|m| {
        assert_eq!(m.abort_calls, 1);
        assert_eq!(m.io_aborts, vec![1]);
        assert_eq!(m.spindle_aborts, vec![0, 1]);
        assert_eq!(m.mdi_aborts, 1);
        assert_eq!(m.plan_close_calls, 1);
        assert_eq!(m.plan_reset_calls, 1);
        assert_eq!(m.abort_cleanup, vec![1]);
        assert_eq!(m.queue_synch_calls, 1);
        assert_eq!(m.interp_clear_calls, 1);
    });
}
#[test]
fn stepping_gate_waits_for_line_change() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    mock(|m| {
        m.interp_cmds.push_back(0x6000);
        m.command_types.insert(0x6000, EMC_TRAJ_LINEAR_MOVE_TYPE);
    });
    let mut f = Fixture::new();
    f.stepping = 1;
    f.stepping_wait = 1;
    f.stepped_line = 5;
    f.current_line = 5;
    execute(&mut f);
    assert_eq!(f.task_command as usize, 0x6000);
    assert_eq!(f.exec_state, EXEC_WAIT_IO);

    // line still differs: nothing may be fetched
    let mut f2 = Fixture::new();
    f2.stepping = 1;
    f2.stepping_wait = 1;
    f2.stepped_line = 5;
    f2.current_line = 6;
    f2.queue_full = false;
    execute(&mut f2);
    assert!(f2.task_command.is_null());
    assert_eq!(f2.exec_state, EXEC_DONE);

    // stepping was inactive and the wait flag not yet set: the first check
    // stores the line and proceeds
    mock(|m| {
        m.interp_cmds.push_back(0x6000);
        m.command_types.insert(0x6000, EMC_TRAJ_LINEAR_MOVE_TYPE);
    });
    let mut f3 = Fixture::new();
    f3.stepping = 1;
    f3.stepping_wait = 0;
    f3.current_line = 9;
    execute(&mut f3);
    assert_eq!(f3.stepping_wait, 1);
    assert_eq!(f3.stepped_line, 9);
    assert_eq!(f3.task_command as usize, 0x6000);
}
#[test]
fn delay_timeout_and_aux_wait_modes() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    let mut f = Fixture::new();
    f.exec_state = EXEC_WAIT_DELAY;
    mock(|m| m.now = 5.0);
    f.task_exec_delay_timeout = 10.0;
    execute(&mut f);
    assert_eq!(f.exec_state, EXEC_WAIT_DELAY);
    assert_eq!(f.delay_left, 5.0);

    mock(|m| m.now = 10.0);
    execute(&mut f);
    assert_eq!(f.exec_state, EXEC_DONE);
    assert_eq!(f.delay_left, 0.0);
    assert_eq!(f.task_eager, 1);

    // high-level wait satisfied
    let mut f = Fixture::new();
    f.exec_state = EXEC_WAIT_DELAY;
    f.task_exec_delay_timeout = 100.0;
    f.aux_input_wait_index = 0;
    f.aux_input_wait_type = 3; // HIGH
    mock(|m| {
        m.now = 0.0;
        m.synch_di = vec![1];
    });
    execute(&mut f);
    assert_eq!(f.aux_input_wait_index, -1);
    assert_eq!(f.exec_state, EXEC_DONE);
    assert!(!f.input_timeout);

    // rise: while low keep waiting; when high switch to HIGH
    let mut f = Fixture::new();
    f.exec_state = EXEC_WAIT_DELAY;
    f.task_exec_delay_timeout = 100.0;
    f.aux_input_wait_index = 0;
    f.aux_input_wait_type = 1; // RISE
    mock(|m| {
        m.now = 0.0;
        m.synch_di = vec![0];
    });
    execute(&mut f);
    assert_eq!(f.aux_input_wait_type, 3);

    // low mode satisfied with 0
    let mut f = Fixture::new();
    f.exec_state = EXEC_WAIT_DELAY;
    f.task_exec_delay_timeout = 100.0;
    f.aux_input_wait_index = 0;
    f.aux_input_wait_type = 4; // LOW
    mock(|m| {
        m.now = 0.0;
        m.synch_di = vec![0];
    });
    execute(&mut f);
    assert_eq!(f.exec_state, EXEC_DONE);
    assert_eq!(f.aux_input_wait_index, -1);

    // fall mode switches to LOW while input high
    let mut f = Fixture::new();
    f.exec_state = EXEC_WAIT_DELAY;
    f.task_exec_delay_timeout = 100.0;
    f.aux_input_wait_index = 0;
    f.aux_input_wait_type = 2; // FALL
    mock(|m| {
        m.now = 0.0;
        m.synch_di = vec![1];
    });
    execute(&mut f);
    assert_eq!(f.aux_input_wait_type, 4);

    // immediate mode finishes immediately
    let mut f = Fixture::new();
    f.exec_state = EXEC_WAIT_DELAY;
    f.task_exec_delay_timeout = 100.0;
    f.aux_input_wait_index = 0;
    f.aux_input_wait_type = 0;
    mock(|m| m.now = 0.0);
    execute(&mut f);
    assert_eq!(f.exec_state, EXEC_DONE);
    assert_eq!(f.aux_input_wait_index, -1);

    // unknown wait mode is reported
    let mut f = Fixture::new();
    f.exec_state = EXEC_WAIT_DELAY;
    f.task_exec_delay_timeout = 100.0;
    f.aux_input_wait_index = 0;
    f.aux_input_wait_type = 9;
    mock(|m| m.now = 0.0);
    execute(&mut f);
    with_mock(|m| assert!(m.operator_errors.last().unwrap().contains("Unknown Wait Mode")));
}
#[test]
fn spindle_orient_states() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    let mut f = Fixture::new();
    f.exec_state = EXEC_WAIT_SPINDLE_ORIENTED;
    mock(|m| m.orient_state = 0);
    execute(&mut f);
    assert_eq!(f.exec_state, EXEC_DONE);
    assert_eq!(f.delay_left, 0.0);
    with_mock(|m| assert!(m.log_lines[0].contains("nothing to do")));

    let mut f = Fixture::new();
    f.exec_state = EXEC_WAIT_SPINDLE_ORIENTED;
    f.task_exec_delay_timeout = 10.0;
    mock(|m| {
        m.orient_state = 2;
        m.now = 2.0;
    });
    execute(&mut f);
    assert_eq!(f.exec_state, EXEC_WAIT_SPINDLE_ORIENTED);
    assert_eq!(f.delay_left, 8.0);

    mock(|m| m.now = 10.0);
    execute(&mut f);
    assert_eq!(f.exec_state, EXEC_ERROR);
    assert_eq!(f.delay_left, 0.0);
    mock(|m| m.operator_errors.clear());
    with_mock(|m| assert!(m.operator_errors.is_empty()));
    // rerun to see the error message
    mock(|m| m.now = 11.0);
    let mut f2 = Fixture::new();
    f2.exec_state = EXEC_WAIT_SPINDLE_ORIENTED;
    f2.task_exec_delay_timeout = 10.0;
    mock(|m| m.orient_state = 2);
    execute(&mut f2);
    with_mock(|m| {
        assert!(m
            .operator_errors
            .iter()
            .any(|e| e.contains("TIMED OUT")));
    });

    let mut f3 = Fixture::new();
    f3.exec_state = EXEC_WAIT_SPINDLE_ORIENTED;
    mock(|m| m.orient_state = 3);
    execute(&mut f3);
    assert_eq!(f3.exec_state, EXEC_ERROR);
    with_mock(|m| assert_eq!(m.report_faults_calls, 1));
}
#[test]
fn system_cmd_without_child_is_done() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    let mut f = Fixture::new();
    f.exec_state = EXEC_WAIT_SYSTEM_CMD;
    f.system_cmd_pid = 0;
    execute(&mut f);
    assert_eq!(f.exec_state, EXEC_DONE);
}
#[test]
fn invalid_exec_state_returns_error() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    let mut f = Fixture::new();
    f.exec_state = 77;
    assert_eq!(execute(&mut f), -1);
    assert_eq!(f.exec_state, 77);
}
fn argvize_str(s: &str) -> (i32, Vec<String>) {
    let src = std::ffi::CString::new(s).unwrap();
    let mut buf = vec![0u8; 256];
    let mut argv: Vec<*mut c_char> = vec![ptr::null_mut(); 64];
    let argc = unsafe {
        rust_task_argvize(
            src.as_ptr(),
            buf.as_mut_ptr() as *mut c_char,
            buf.len() as i32,
            argv.as_mut_ptr(),
            argv.len() as i32,
        )
    };
    let mut out = Vec::new();
    for i in 0..argc as usize {
        let p = argv[i];
        if p.is_null() {
            break;
        }
        let cs = unsafe { CStr::from_ptr(p) };
        out.push(cs.to_str().unwrap().to_string());
    }
    (argc, out)
}

#[test]
fn argvize_splits_quotes_and_whitespace() {
    assert_eq!(argvize_str("cmd arg1 arg2"), (3, vec!["cmd", "arg1", "arg2"].iter().map(|s| s.to_string()).collect()));
    assert_eq!(argvize_str("  a   b \t c\n").1, vec!["a", "b", "c"]);
    let (argc, out) = argvize_str("cmd \"quoted arg\" tail");
    assert_eq!(argc, 3);
    assert_eq!(out, vec!["cmd", "quoted arg", "tail"]);
    let (argc, _) = argvize_str("\"\"");
    assert_eq!(argc, 0);
    let (argc, out) = argvize_str("a \"b c");
    assert_eq!(argc, 2);
    assert_eq!(out, vec!["a", "b c"]);
    assert_eq!(argvize_str("").0, 0);
}
#[test]
fn argvize_truncates_to_destination_length() {
    let src = std::ffi::CString::new("abcdefgh").unwrap();
    let mut buf = vec![0u8; 5];
    let mut argv: Vec<*mut c_char> = vec![ptr::null_mut(); 8];
    let argc = unsafe {
        rust_task_argvize(
            src.as_ptr(),
            buf.as_mut_ptr() as *mut c_char,
            5,
            argv.as_mut_ptr(),
            8,
        )
    };
    assert_eq!(argc, 1);
    let s = unsafe { CStr::from_ptr(argv[0]) };
    assert_eq!(s.to_str().unwrap(), "abcd");
}
// ---------------------------------------------------------------------------
// P2-04 B: task mode/state machine
// ---------------------------------------------------------------------------

unsafe extern "C" fn cb_ctl_jogging_is_active() -> i32 {
    with_mock(|m| m.jogging)
}
unsafe extern "C" fn cb_ctl_all_homed() -> i32 {
    with_mock(|m| m.all_homed)
}
unsafe extern "C" fn cb_ctl_traj_set_mode(mode: i32) -> i32 {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().traj_modes.push(mode);
    0
}
unsafe extern "C" fn cb_ctl_plan_synch() -> i32 {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().plan_synch_calls += 1;
    0
}
unsafe extern "C" fn cb_ctl_motion_abort() -> i32 {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().motion_abort_calls += 1;
    0
}
unsafe extern "C" fn cb_ctl_joint_disable(j: i32) -> i32 {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().joint_disabled.push(j);
    0
}
unsafe extern "C" fn cb_ctl_traj_disable() -> i32 {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().traj_disable_calls += 1;
    0
}
unsafe extern "C" fn cb_ctl_lube_off() -> i32 {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().lube_off_calls += 1;
    0
}
unsafe extern "C" fn cb_ctl_joint_unhome(j: i32) -> i32 {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().joint_unhomes.push(j);
    0
}
unsafe extern "C" fn cb_ctl_traj_enable() -> i32 {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().traj_enable_calls += 1;
    0
}
unsafe extern "C" fn cb_ctl_joint_enable(j: i32) -> i32 {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().joint_enabled.push(j);
    0
}
unsafe extern "C" fn cb_ctl_lube_on() -> i32 {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().lube_on_calls += 1;
    0
}
unsafe extern "C" fn cb_ctl_aux_estop_off() -> i32 {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().aux_estop_off_calls += 1;
    0
}
unsafe extern "C" fn cb_ctl_aux_estop_on() -> i32 {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().aux_estop_on_calls += 1;
    0
}
unsafe extern "C" fn cb_ctl_interp_list_clear() {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().interp_list_clear_calls += 1;
}
unsafe extern "C" fn cb_ctl_restore_from_tag(tag: *const std::ffi::c_void) -> i32 {
    let v = unsafe { *(tag as *const i32) };
    let mut g = MOCK.lock().unwrap();
    let m = g.as_mut().unwrap();
    m.restore_calls += 1;
    m.restore_tag = v;
    0
}
unsafe extern "C" fn cb_ctl_interp_file(dst: *mut c_char) {
    let text = b"diagfile\0";
    unsafe {
        ptr::copy_nonoverlapping(text.as_ptr(), dst as *mut u8, text.len());
    }
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().interp_file_calls += 1;
}
unsafe extern "C" fn cb_ctl_interp_active_modes(
    g: *mut i32,
    m: *mut i32,
    s: *mut f64,
    _tag: *const std::ffi::c_void,
) -> i32 {
    let rc = with_mock(|mm| mm.active_modes_rc);
    if rc == 0 {
        unsafe {
            *g = 101;
            *m = 102;
            *s = 103.5;
        }
    }
    let mut gg = MOCK.lock().unwrap();
    gg.as_mut().unwrap().active_modes_calls += 1;
    rc
}
unsafe extern "C" fn cb_ctl_interp_active_g_codes(g: *mut i32) {
    unsafe { *g = 11 };
    let mut gg = MOCK.lock().unwrap();
    gg.as_mut().unwrap().active_g_codes_calls += 1;
}
unsafe extern "C" fn cb_ctl_interp_active_m_codes(m: *mut i32) {
    unsafe { *m = 12 };
    let mut gg = MOCK.lock().unwrap();
    gg.as_mut().unwrap().active_m_codes_calls += 1;
}
unsafe extern "C" fn cb_ctl_interp_active_settings(s: *mut f64) {
    unsafe { *s = 13.5 };
    let mut gg = MOCK.lock().unwrap();
    gg.as_mut().unwrap().active_settings_calls += 1;
}
unsafe extern "C" fn cb_ctl_optional_stop() -> i32 {
    with_mock(|m| m.optional_stop)
}
unsafe extern "C" fn cb_ctl_block_delete() -> i32 {
    with_mock(|m| m.block_delete)
}

struct CtlFixture {
    mdi_or_auto: i32,
    task_mode: i32,
    task_state: i32,
    task_interp_state: i32,
    task_exec_state: i32,
    task_paused: i32,
    task_motion_line: i32,
    task_read_line: i32,
    task_command: [u8; 32],
    task_call_level: i32,
    task_file: [u8; 32],
    task_active_gcodes: [i32; 4],
    task_active_mcodes: [i32; 4],
    task_active_settings: [f64; 4],
    task_optional_stop: bool,
    task_block_delete: bool,
    task_heartbeat: i32,
    motion_mode: i32,
    motion_enabled: bool,
    motion_spindles: i32,
    motion_joints: i32,
    motion_id: i32,
    motion_tag: i32,
    io_estop: i32,
    emc_task_command: *mut std::ffi::c_void,
    stepping: i32,
    stepping_wait: i32,
}

impl CtlFixture {
    fn new() -> CtlFixture {
        CtlFixture {
            mdi_or_auto: 2,
            task_mode: 2,
            task_state: 4,
            task_interp_state: 1,
            task_exec_state: 2,
            task_paused: 0,
            task_motion_line: 0,
            task_read_line: 0,
            task_command: [0; 32],
            task_call_level: 0,
            task_file: [0; 32],
            task_active_gcodes: [0; 4],
            task_active_mcodes: [0; 4],
            task_active_settings: [0.0; 4],
            task_optional_stop: false,
            task_block_delete: false,
            task_heartbeat: 0,
            motion_mode: 2,
            motion_enabled: true,
            motion_spindles: 2,
            motion_joints: 2,
            motion_id: 0,
            motion_tag: 0,
            io_estop: 0,
            emc_task_command: ptr::null_mut(),
            stepping: 0,
            stepping_wait: 0,
        }
    }

    fn env(&mut self) -> TaskCtlEnv {
        TaskCtlEnv {
            mdi_or_auto: &mut self.mdi_or_auto,
            task_mode: &mut self.task_mode,
            task_state: &mut self.task_state,
            task_interp_state: &mut self.task_interp_state,
            task_exec_state: &mut self.task_exec_state,
            task_paused: &mut self.task_paused,
            task_motion_line: &mut self.task_motion_line,
            task_read_line: &mut self.task_read_line,
            task_command: self.task_command.as_mut_ptr() as *mut c_char,
            task_call_level: &mut self.task_call_level,
            task_file: self.task_file.as_mut_ptr() as *mut c_char,
            task_active_gcodes: self.task_active_gcodes.as_mut_ptr(),
            task_active_mcodes: self.task_active_mcodes.as_mut_ptr(),
            task_active_settings: self.task_active_settings.as_mut_ptr(),
            task_optional_stop: &mut self.task_optional_stop,
            task_block_delete: &mut self.task_block_delete,
            task_heartbeat: &mut self.task_heartbeat,
            motion_mode: &mut self.motion_mode,
            motion_enabled: &mut self.motion_enabled,
            motion_spindles: &mut self.motion_spindles,
            motion_joints: &mut self.motion_joints,
            motion_id: &mut self.motion_id,
            motion_tag: &mut self.motion_tag as *mut i32 as *mut std::ffi::c_void,
            io_estop: &mut self.io_estop,
            emc_task_command: &mut self.emc_task_command,
            stepping: &mut self.stepping,
            stepping_wait: &mut self.stepping_wait,
            jogging_is_active: cb_ctl_jogging_is_active,
            all_homed: cb_ctl_all_homed,
            operator_error_text: cb_operator_error_text,
            traj_set_mode: cb_ctl_traj_set_mode,
            plan_synch: cb_ctl_plan_synch,
            motion_abort: cb_ctl_motion_abort,
            spindle_abort: cb_spindle_abort,
            joint_disable: cb_ctl_joint_disable,
            traj_disable: cb_ctl_traj_disable,
            io_abort: cb_io_abort,
            lube_off: cb_ctl_lube_off,
            joint_unhome: cb_ctl_joint_unhome,
            abort_cleanup: cb_abort_cleanup,
            traj_enable: cb_ctl_traj_enable,
            joint_enable: cb_ctl_joint_enable,
            lube_on: cb_ctl_lube_on,
            aux_estop_off: cb_ctl_aux_estop_off,
            aux_estop_on: cb_ctl_aux_estop_on,
            plan_close: cb_plan_close,
            plan_reset: cb_plan_reset,
            interp_list_clear: cb_ctl_interp_list_clear,
            queue_synch: cb_queue_synch,
            restore_from_tag: cb_ctl_restore_from_tag,
            interp_file: cb_ctl_interp_file,
            interp_active_modes: cb_ctl_interp_active_modes,
            interp_active_g_codes: cb_ctl_interp_active_g_codes,
            interp_active_m_codes: cb_ctl_interp_active_m_codes,
            interp_active_settings: cb_ctl_interp_active_settings,
            optional_stop: cb_ctl_optional_stop,
            block_delete: cb_ctl_block_delete,
        }
    }
}

fn ctl_exec(f: &mut CtlFixture, which: u8, arg: i32) -> i32 {
    let mut env = f.env();
    unsafe {
        match which {
            0 => rust_task_abort(&mut env),
            1 => rust_task_set_mode(&mut env, arg),
            2 => rust_task_set_state(&mut env, arg),
            3 => rust_task_state_restore(&mut env),
            _ => rust_task_update_state(&mut env),
        }
    }
}

#[test]
fn ctl_determine_mode_and_state() {
    assert_eq!(rust_task_determine_mode(1, 2), 1);
    assert_eq!(rust_task_determine_mode(3, 2), 1);
    assert_eq!(rust_task_determine_mode(2, 2), 2);
    assert_eq!(rust_task_determine_mode(2, 3), 3);
    assert_eq!(rust_task_determine_state(1, 1), 1);
    assert_eq!(rust_task_determine_state(0, 0), 2);
    assert_eq!(rust_task_determine_state(0, 1), 4);
}
#[test]
fn ctl_task_abort_clears_state() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    let mut f = CtlFixture::new();
    f.task_interp_state = 2;
    f.task_exec_state = 4;
    f.task_paused = 1;
    f.task_motion_line = 9;
    f.task_read_line = 8;
    f.task_command[0] = b'X';
    f.task_call_level = 3;
    f.stepping = 1;
    f.stepping_wait = 1;
    f.emc_task_command = 0x9000 as *mut std::ffi::c_void;
    assert_eq!(ctl_exec(&mut f, 0, 0), 0);
    assert_eq!(f.task_interp_state, 1);
    assert_eq!(f.task_exec_state, 2);
    assert_eq!(f.task_paused, 0);
    assert_eq!(f.task_motion_line, 0);
    assert_eq!(f.task_read_line, 0);
    assert_eq!(f.task_command[0], 0);
    assert_eq!(f.task_call_level, 0);
    assert_eq!(f.stepping, 0);
    assert_eq!(f.stepping_wait, 0);
    assert!(f.emc_task_command.is_null());
    with_mock(|m| {
        assert_eq!(m.motion_abort_calls, 1);
        assert_eq!(m.interp_list_clear_calls, 1);
        assert_eq!(m.queue_synch_calls, 1);
        assert_eq!(m.plan_close_calls, 1);
        assert_eq!(m.plan_reset_calls, 1);
    });
}
#[test]
fn ctl_state_restore_only_in_auto() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    let mut f = CtlFixture::new();
    f.task_mode = 2;
    f.motion_tag = 77;
    assert_eq!(ctl_exec(&mut f, 3, 0), 0);
    with_mock(|m| {
        assert_eq!(m.restore_calls, 1);
        assert_eq!(m.restore_tag, 77);
    });
    let mut f2 = CtlFixture::new();
    f2.task_mode = 3;
    f2.motion_tag = 88;
    ctl_exec(&mut f2, 3, 0);
    with_mock(|m| assert_eq!(m.restore_calls, 1));
}
#[test]
fn ctl_set_mode_jogging_and_manual() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    mock(|m| m.jogging = 1);
    let mut f = CtlFixture::new();
    assert_eq!(ctl_exec(&mut f, 1, 1), 0);
    with_mock(|m| {
        assert!(m.traj_modes.is_empty());
        assert!(m
            .operator_errors
            .iter()
            .any(|e| e.contains("Ignoring task mode change while jogging")));
    });

    mock(|m| {
        m.jogging = 0;
        m.all_homed = 1;
    });
    let mut f = CtlFixture::new();
    assert_eq!(ctl_exec(&mut f, 1, 1), 0);
    assert_eq!(f.mdi_or_auto, 2);
    with_mock(|m| assert_eq!(m.traj_modes, vec![3]));

    mock(|m| {
        m.all_homed = 0;
        m.traj_modes.clear();
    });
    let mut f = CtlFixture::new();
    assert_eq!(ctl_exec(&mut f, 1, 1), 0);
    with_mock(|m| assert_eq!(m.traj_modes, vec![1]));
}
#[test]
fn ctl_set_mode_mdi_and_auto_abort() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    let mut f = CtlFixture::new();
    assert_eq!(ctl_exec(&mut f, 1, 3), 0);
    assert_eq!(f.mdi_or_auto, 3);
    with_mock(|m| {
        assert_eq!(m.traj_modes, vec![2]);
        assert_eq!(m.motion_abort_calls, 1);
        assert_eq!(m.plan_close_calls, 1);
        assert_eq!(m.plan_reset_calls, 1);
        assert_eq!(m.plan_synch_calls, 1);
        assert_eq!(m.queue_synch_calls, 1);
    });
    mock(|m| {
        m.traj_modes.clear();
        m.motion_abort_calls = 0;
        m.plan_close_calls = 0;
        m.plan_reset_calls = 0;
        m.plan_synch_calls = 0;
        m.queue_synch_calls = 0;
    });
    let mut f2 = CtlFixture::new();
    assert_eq!(ctl_exec(&mut f2, 1, 2), 0);
    assert_eq!(f2.mdi_or_auto, 2);
    with_mock(|m| {
        assert_eq!(m.traj_modes, vec![2]);
        assert_eq!(m.motion_abort_calls, 1);
        assert_eq!(m.plan_synch_calls, 1);
    });
    let mut f3 = CtlFixture::new();
    assert_eq!(ctl_exec(&mut f3, 1, 9), -1);
}
#[test]
fn ctl_set_state_off_and_on() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    let mut f = CtlFixture::new();
    f.motion_joints = 2;
    f.motion_spindles = 2;
    assert_eq!(ctl_exec(&mut f, 2, 3), 0); // OFF
    with_mock(|m| {
        assert_eq!(m.motion_abort_calls, 2);
        assert_eq!(m.spindle_aborts, vec![0, 1]);
        assert_eq!(m.joint_disabled, vec![0, 1]);
        assert_eq!(m.traj_disable_calls, 1);
        assert_eq!(m.io_aborts, vec![4]);
        assert_eq!(m.lube_off_calls, 1);
        assert_eq!(m.joint_unhomes, vec![-2]);
        assert_eq!(m.abort_cleanup, vec![4]);
        assert_eq!(m.plan_synch_calls, 1);
        assert!(m.queue_synch_calls >= 1);
    });

    reset_mock_data();
    let mut f = CtlFixture::new();
    f.motion_joints = 2;
    assert_eq!(ctl_exec(&mut f, 2, 4), 0); // ON
    with_mock(|m| {
        assert_eq!(m.traj_enable_calls, 1);
        assert_eq!(m.joint_enabled, vec![0, 1]);
        assert_eq!(m.lube_on_calls, 1);
    });
}
#[test]
fn ctl_set_state_estop_reset_and_estop() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    let mut f = CtlFixture::new();
    f.motion_spindles = 2;
    assert_eq!(ctl_exec(&mut f, 2, 2), 0); // ESTOP_RESET
    with_mock(|m| {
        assert_eq!(m.aux_estop_off_calls, 1);
        assert_eq!(m.lube_off_calls, 1);
        assert_eq!(m.motion_abort_calls, 1);
        assert_eq!(m.io_aborts, vec![5]);
        assert_eq!(m.spindle_aborts, vec![0, 1]);
        assert_eq!(m.abort_cleanup, vec![5]);
        assert_eq!(m.plan_synch_calls, 1);
    });

    reset_mock_data();
    let mut f = CtlFixture::new();
    f.motion_spindles = 2;
    f.motion_joints = 1;
    assert_eq!(ctl_exec(&mut f, 2, 1), 0); // ESTOP
    with_mock(|m| {
        assert_eq!(m.motion_abort_calls, 2);
        assert_eq!(m.spindle_aborts, vec![0, 1, 0, 1]);
        assert_eq!(m.aux_estop_on_calls, 1);
        assert_eq!(m.joint_disabled, vec![0]);
        assert_eq!(m.traj_disable_calls, 1);
        assert_eq!(m.lube_off_calls, 1);
        assert_eq!(m.io_aborts, vec![6]);
        assert_eq!(m.joint_unhomes, vec![-2]);
        assert_eq!(m.abort_cleanup, vec![6]);
        assert_eq!(m.plan_synch_calls, 1);
    });

    let mut f = CtlFixture::new();
    assert_eq!(ctl_exec(&mut f, 2, 99), -1);
}
#[test]
fn ctl_update_state_and_interp_status() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    mock(|m| {
        m.optional_stop = 1;
        m.block_delete = 0;
    });
    let mut f = CtlFixture::new();
    f.motion_mode = 2;
    f.mdi_or_auto = 2;
    f.io_estop = 0;
    f.motion_enabled = true;
    f.task_state = 4; // ON
    f.motion_id = 55;
    f.task_interp_state = 1; // IDLE
    assert_eq!(ctl_exec(&mut f, 4, 0), 0);
    assert_eq!(f.task_mode, 2);
    assert_eq!(f.task_state, 4);
    assert_eq!(f.task_motion_line, 55);
    assert_eq!(&f.task_file[..9], b"diagfile\0");
    assert_eq!(f.task_active_gcodes[0], 11);
    assert_eq!(f.task_active_mcodes[0], 12);
    assert_eq!(f.task_active_settings[0], 13.5);
    assert!(f.task_optional_stop);
    assert!(!f.task_block_delete);
    assert_eq!(f.task_heartbeat, 1);
    with_mock(|m| {
        assert_eq!(m.interp_file_calls, 1);
        assert_eq!(m.active_modes_calls, 0);
        assert_eq!(m.active_g_codes_calls, 1);
        assert_eq!(m.active_m_codes_calls, 1);
        assert_eq!(m.active_settings_calls, 1);
    });

    // interpState != IDLE, mode AUTO, active_modes succeeds -> do not fall
    // back to the interpreter's internal state
    reset_mock_data();
    let mut f = CtlFixture::new();
    f.task_interp_state = 2;
    f.motion_mode = 2;
    f.mdi_or_auto = 2;
    mock(|m| m.active_modes_rc = 0);
    assert_eq!(ctl_exec(&mut f, 4, 0), 0);
    assert_eq!(f.task_active_gcodes[0], 101);
    assert_eq!(f.task_active_mcodes[0], 102);
    assert_eq!(f.task_active_settings[0], 103.5);
    with_mock(|m| {
        assert_eq!(m.active_modes_calls, 1);
        assert_eq!(m.active_g_codes_calls, 0);
    });

    // active_modes error -> fallback to internal state even in AUTO
    reset_mock_data();
    let mut f = CtlFixture::new();
    f.task_interp_state = 2;
    mock(|m| m.active_modes_rc = 5);
    assert_eq!(ctl_exec(&mut f, 4, 0), 0);
    with_mock(|m| {
        assert_eq!(m.active_modes_calls, 1);
        assert_eq!(m.active_g_codes_calls, 1);
    });

    // MDI mode always uses the interpreter's internal state
    reset_mock_data();
    let mut f = CtlFixture::new();
    f.motion_mode = 2;
    f.mdi_or_auto = 3;
    f.task_interp_state = 2;
    mock(|m| m.active_modes_rc = 0);
    assert_eq!(ctl_exec(&mut f, 4, 0), 0);
    assert_eq!(f.task_mode, 3);
    with_mock(|m| {
        assert_eq!(m.active_modes_calls, 1);
        assert_eq!(m.active_g_codes_calls, 1);
    });

    // motion mode FREE -> MANUAL mode
    reset_mock_data();
    let mut f = CtlFixture::new();
    f.motion_mode = 1;
    f.mdi_or_auto = 2;
    assert_eq!(ctl_exec(&mut f, 4, 0), 0);
    assert_eq!(f.task_mode, 1);
}
#[test]
fn ctl_update_leaving_on_aborts() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    let mut f = CtlFixture::new();
    f.task_state = 4; // ON
    f.io_estop = 1; // -> ESTOP
    f.motion_spindles = 2;
    assert_eq!(ctl_exec(&mut f, 4, 0), 0);
    assert_eq!(f.task_state, 1);
    with_mock(|m| {
        assert_eq!(m.spindle_aborts, vec![0, 1]);
        assert_eq!(m.io_aborts, vec![7]);
        assert_eq!(m.abort_cleanup, vec![7]);
        assert_eq!(m.motion_abort_calls, 1);
    });
}
// ---------------------------------------------------------------------------
// P2-04 C: checkInterpList, readahead and MDI helper state machines
// ---------------------------------------------------------------------------

unsafe extern "C" fn cb_plan_is_wait() -> i32 {
    with_mock(|m| m.plan_wait)
}
unsafe extern "C" fn cb_plan_clear_wait() -> i32 {
    let mut g = MOCK.lock().unwrap();
    let m = g.as_mut().unwrap();
    m.plan_clear_wait_calls += 1;
    m.plan_wait = 0;
    0
}
unsafe extern "C" fn cb_plan_read() -> i32 {
    let mut g = MOCK.lock().unwrap();
    let m = g.as_mut().unwrap();
    m.plan_read_calls += 1;
    m.plan_read_q.pop_front().unwrap_or(0)
}
unsafe extern "C" fn cb_plan_line() -> i32 {
    let mut g = MOCK.lock().unwrap();
    let m = g.as_mut().unwrap();
    m.plan_line_q.pop_front().unwrap_or(0)
}
unsafe extern "C" fn cb_plan_command(_cmd: *mut c_char) -> i32 {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().plan_command_calls += 1;
    0
}
unsafe extern "C" fn cb_plan_execute_null() -> i32 {
    with_mock(|m| m.plan_execute_rc)
}
unsafe extern "C" fn cb_plan_set_wait() -> i32 {
    let mut g = MOCK.lock().unwrap();
    let m = g.as_mut().unwrap();
    m.plan_set_wait_calls += 1;
    m.plan_wait = 1;
    0
}
unsafe extern "C" fn cb_plan_synch() -> i32 {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().plan_synch_calls += 1;
    0
}
unsafe extern "C" fn cb_plan_interp_list_len() -> i32 {
    with_mock(|m| m.plan_interp_len)
}
unsafe extern "C" fn cb_plan_interp_list_get() -> *mut std::ffi::c_void {
    let mut g = MOCK.lock().unwrap();
    let m = g.as_mut().unwrap();
    match m.plan_interp_q.pop_front() {
        Some(v) => {
            if m.plan_interp_len > 0 {
                m.plan_interp_len -= 1;
            }
            v as *mut std::ffi::c_void
        }
        None => std::ptr::null_mut(),
    }
}
unsafe extern "C" fn cb_plan_interp_list_clear() {
    let mut g = MOCK.lock().unwrap();
    let m = g.as_mut().unwrap();
    m.plan_interp_q.clear();
    m.plan_interp_len = 0;
    m.interp_clear_calls += 1;
}
unsafe extern "C" fn cb_plan_mdi_queue_len() -> i32 {
    let mut g = MOCK.lock().unwrap();
    let m = g.as_mut().unwrap();
    m.mdi_queue_len_calls += 1;
    m.plan_mdi_q.len() as i32
}
unsafe extern "C" fn cb_plan_mdi_queue_clear() -> i32 {
    let mut g = MOCK.lock().unwrap();
    let m = g.as_mut().unwrap();
    let n = m.plan_mdi_q.len() as i32;
    m.plan_mdi_q.clear();
    n
}
unsafe extern "C" fn cb_plan_mdi_queue_pop_to_interp() -> i32 {
    let mut g = MOCK.lock().unwrap();
    let m = g.as_mut().unwrap();
    m.mdi_pop_to_interp_calls += 1;
    if let Some(v) = m.plan_mdi_q.pop_front() {
        m.plan_interp_q.push_back(v);
        m.plan_interp_len += 1;
    }
    m.plan_mdi_q.len() as i32
}
unsafe extern "C" fn cb_plan_mdi_queue_empty_execute() {
    let mut g = MOCK.lock().unwrap();
    let m = g.as_mut().unwrap();
    m.mdi_empty_execute_calls += 1;
    m.plan_interp_q.push_back(0xE000);
    m.plan_interp_len += 1;
}
unsafe extern "C" fn cb_plan_mdi_abort_log(n: i32) {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().mdi_abort_logs.push(n);
}
unsafe extern "C" fn cb_plan_mdi_done_log(_cmd: *const c_char) {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().mdi_done_logs += 1;
}
unsafe extern "C" fn cb_plan_operator_error_from_msg(cmd: *mut std::ffi::c_void) {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().operator_error_msgs.push(cmd as usize);
}
unsafe extern "C" fn cb_plan_abort_cleanup_msg(reason: i32, msg: *const c_char) {
    let text = unsafe { CStr::from_ptr(msg) }.to_str().unwrap().to_string();
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().abort_cleanup_msgs.push((reason, text));
}
unsafe extern "C" fn cb_plan_command_type(cmd: *mut std::ffi::c_void) -> i32 {
    let key = cmd as usize;
    with_mock(|m| m.command_types.get(&key).copied().unwrap_or(0))
}
unsafe extern "C" fn cb_plan_current_command_type() -> i32 {
    with_mock(|m| m.current_command_type)
}
unsafe extern "C" fn cb_plan_canon_update_end_point() {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().canon_update_calls += 1;
}

struct PlanFixture {
    interp_state: i32,
    exec_state: i32,
    read_line: i32,
    motion_line: i32,
    task_command: [u8; 32],
    task_queued_mdi: i32,
    motion_queue: i32,
    io_status: i32,
    program_start_line: i32,
    mdi_level: i32,
    mdi_next: i32,
    mdi_wait: i32,
    emc_task_command: *mut std::ffi::c_void,
    taskplanopen: i32,
    interp_max_len: i32,
}

impl PlanFixture {
    fn new() -> PlanFixture {
        PlanFixture {
            interp_state: 1,
            exec_state: 2,
            read_line: 0,
            motion_line: 0,
            task_command: [0; 32],
            task_queued_mdi: 0,
            motion_queue: 0,
            io_status: RCS_DONE,
            program_start_line: 0,
            mdi_level: -1,
            mdi_next: 0,
            mdi_wait: 0,
            emc_task_command: ptr::null_mut(),
            taskplanopen: 0,
            interp_max_len: 10,
        }
    }
    fn env(&mut self) -> TaskPlanEnv {
        TaskPlanEnv {
            interp_state: &mut self.interp_state,
            exec_state: &mut self.exec_state,
            read_line: &mut self.read_line,
            motion_line: &mut self.motion_line,
            task_command: self.task_command.as_mut_ptr() as *mut c_char,
            task_queued_mdi: &mut self.task_queued_mdi,
            motion_queue: &mut self.motion_queue,
            io_status: &mut self.io_status,
            program_start_line: &mut self.program_start_line,
            mdi_level: &mut self.mdi_level,
            mdi_next: &mut self.mdi_next,
            mdi_wait: &mut self.mdi_wait,
            emc_task_command: &mut self.emc_task_command,
            taskplanopen: &mut self.taskplanopen,
            interp_max_len: &mut self.interp_max_len,
            plan_is_wait: cb_plan_is_wait,
            plan_clear_wait: cb_plan_clear_wait,
            plan_read: cb_plan_read,
            plan_line: cb_plan_line,
            plan_command: cb_plan_command,
            plan_execute_null: cb_plan_execute_null,
            plan_set_wait: cb_plan_set_wait,
            plan_synch: cb_plan_synch,
            plan_close: cb_plan_close,
            plan_reset: cb_plan_reset,
            plan_level: cb_plan_level,
            queue_synch: cb_queue_synch,
            interp_list_len: cb_plan_interp_list_len,
            interp_list_get: cb_plan_interp_list_get,
            interp_list_clear: cb_plan_interp_list_clear,
            mdi_queue_len: cb_plan_mdi_queue_len,
            mdi_queue_pop_to_interp: cb_plan_mdi_queue_pop_to_interp,
            mdi_queue_clear: cb_plan_mdi_queue_clear,
            mdi_queue_empty_execute: cb_plan_mdi_queue_empty_execute,
            mdi_abort_log: cb_plan_mdi_abort_log,
            mdi_done_log: cb_plan_mdi_done_log,
            operator_error_from_msg: cb_plan_operator_error_from_msg,
            abort_cleanup_msg: cb_plan_abort_cleanup_msg,
            command_type: cb_plan_command_type,
            current_command_type: cb_plan_current_command_type,
            canon_update_end_point: cb_plan_canon_update_end_point,
        }
    }
}

#[test]
fn plan_check_interp_list_reports_operator_errors() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    mock(|m| {
        m.plan_interp_len = 3;
        m.plan_interp_q = VecDeque::from(vec![0x100, 0x200, 0x300]);
        m.command_types.insert(0x100, 11); // EMC_OPERATOR_ERROR
        m.command_types.insert(0x200, 220); // linear move
        m.command_types.insert(0x300, 11);
    });
    let mut f = PlanFixture::new();
    let mut env = f.env();
    assert_eq!(unsafe { rust_task_check_interp_list(&mut env) }, 0);
    with_mock(|m| {
        assert_eq!(m.operator_error_msgs, vec![0x100, 0x300]);
        assert_eq!(m.plan_interp_len, 0);
    });
}

#[test]
fn plan_readahead_wait_clears_only_when_drained() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    mock(|m| m.plan_wait = 1);
    let mut f = PlanFixture::new();
    let mut env = f.env();
    unsafe { rust_task_readahead_reading(&mut env) };
    with_mock(|m| {
        assert_eq!(m.plan_clear_wait_calls, 1);
        assert_eq!(m.plan_read_calls, 0);
    });

    reset_mock_data();
    mock(|m| {
        m.plan_wait = 1;
        m.plan_interp_len = 1;
        m.plan_interp_q.push_back(0x10);
    });
    let mut f = PlanFixture::new();
    let mut env = f.env();
    unsafe { rust_task_readahead_reading(&mut env) };
    with_mock(|m| {
        assert_eq!(m.plan_clear_wait_calls, 0);
        assert_eq!(m.plan_read_calls, 0);
    });
}

#[test]
fn plan_readahead_read_and_execute_branches() {
    // bad read (> INTERP_MIN_ERROR) sets WAITING and stops
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    mock(|m| m.plan_read_q.push_back(4));
    let mut f = PlanFixture::new();
    let mut env = f.env();
    unsafe { rust_task_readahead_reading(&mut env) };
    assert_eq!(f.interp_state, 4);
    with_mock(|m| {
        assert_eq!(m.plan_read_calls, 1);
        assert_eq!(m.plan_command_calls, 0);
    });

    // exec error
    reset_mock_data();
    mock(|m| {
        m.plan_read_q.push_back(0);
        m.plan_line_q = VecDeque::from(vec![5, 6]);
        m.plan_execute_rc = 5;
        m.plan_interp_len = 1;
        m.plan_interp_q.push_back(0x11);
    });
    let mut f = PlanFixture::new();
    let mut env = f.env();
    unsafe { rust_task_readahead_reading(&mut env) };
    assert_eq!(f.interp_state, 4);
    assert_eq!(f.read_line, 6);
    with_mock(|m| {
        assert_eq!(m.plan_command_calls, 1);
        assert_eq!(m.abort_cleanup_msgs.len(), 1);
        assert_eq!(m.abort_cleanup_msgs[0].0, 9);
        assert_eq!(m.abort_cleanup_msgs[0].1, "interpreter error");
        assert_eq!(m.plan_interp_len, 0);
    });

    // execute finish sets wait and queues synch
    reset_mock_data();
    mock(|m| {
        m.plan_read_q.push_back(0);
        m.plan_execute_rc = 2;
    });
    let mut f = PlanFixture::new();
    let mut env = f.env();
    unsafe { rust_task_readahead_reading(&mut env) };
    with_mock(|m| {
        assert_eq!(m.plan_set_wait_calls, 1);
        assert_eq!(m.queue_synch_calls, 1);
    });

    // end of file style return clears motionLine/readLine and sets WAITING
    reset_mock_data();
    mock(|m| {
        m.plan_read_q.push_back(0);
        m.plan_line_q = VecDeque::from(vec![9, 12]);
        m.plan_execute_rc = 3;
    });
    let mut f = PlanFixture::new();
    f.motion_line = 44;
    let mut env = f.env();
    unsafe { rust_task_readahead_reading(&mut env) };
    assert_eq!(f.interp_state, 4);
    assert_eq!(f.motion_line, 0);
    assert_eq!(f.read_line, 0);
}

#[test]
fn plan_readahead_program_start_stepping() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    mock(|m| {
        m.plan_read_q.push_back(0);
        m.plan_line_q = VecDeque::from(vec![0, 0, 1]);
        m.plan_execute_rc = 0;
        m.plan_level = 0;
        m.plan_interp_len = 1;
        m.plan_interp_q.push_back(0x11);
        m.command_types.insert(0x11, 220);
    });
    let mut f = PlanFixture::new();
    f.program_start_line = 1;
    f.interp_state = 1;
    let mut env = f.env();
    unsafe { rust_task_readahead_reading(&mut env) };
    assert_eq!(f.program_start_line, 0);
    with_mock(|m| {
        assert_eq!(m.plan_interp_len, 0);
        assert!(m.interp_clear_calls >= 1);
        assert_eq!(m.canon_update_calls, 1);
        assert_eq!(m.plan_synch_calls, 1);
    });
}

#[test]
fn plan_readahead_loop_count_limits() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    mock(|m| {
        for _ in 0..5 {
            m.plan_read_q.push_back(0);
            m.plan_line_q.push_back(0);
        }
        m.plan_execute_rc = 0;
        m.plan_level = 0;
    });
    let mut f = PlanFixture::new();
    f.interp_max_len = 2;
    f.interp_state = 2; // READING
    let mut env = f.env();
    unsafe { rust_task_readahead_reading(&mut env) };
    let reads = with_mock(|m| m.plan_read_calls);
    assert_eq!(reads, 3);
}

#[test]
fn plan_readahead_waiting_closes_or_idles() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    let mut f = PlanFixture::new();
    f.taskplanopen = 1;
    let mut env = f.env();
    unsafe { rust_task_readahead_waiting(&mut env) };
    with_mock(|m| {
        assert_eq!(m.plan_close_calls, 1);
        assert_eq!(m.queue_synch_calls, 1);
    });
    reset_mock_data();
    let mut f = PlanFixture::new();
    f.taskplanopen = 0;
    f.interp_state = 2;
    let mut env = f.env();
    unsafe { rust_task_readahead_waiting(&mut env) };
    assert_eq!(f.interp_state, 1);
    with_mock(|m| {
        assert_eq!(m.plan_close_calls, 0);
    });
    reset_mock_data();
    let mut f = PlanFixture::new();
    f.io_status = 3; // RCS_ERROR -> not finished
    f.interp_state = 2;
    let mut env = f.env();
    unsafe { rust_task_readahead_waiting(&mut env) };
    assert_eq!(f.interp_state, 2);
}

#[test]
fn plan_mdi_abort_resets_and_logs_queue() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    mock(|m| {
        m.plan_mdi_q = VecDeque::from(vec![0x1, 0x2]);
    });
    let mut f = PlanFixture::new();
    f.mdi_wait = 1;
    f.mdi_next = 1;
    f.mdi_level = 3;
    f.interp_state = 2;
    let mut env = f.env();
    unsafe { rust_task_mdi_execute_abort(&mut env) };
    assert_eq!(f.mdi_level, -1);
    assert_eq!(f.mdi_wait, 0);
    assert_eq!(f.mdi_next, 0);
    assert_eq!(f.task_queued_mdi, 0);
    assert_eq!(f.interp_state, 1);
    with_mock(|m| {
        assert_eq!(m.plan_reset_calls, 1);
        assert_eq!(m.mdi_abort_logs, vec![2]);
    });
    reset_mock_data();
    let mut f = PlanFixture::new();
    let mut env = f.env();
    unsafe { rust_task_mdi_execute_abort(&mut env) };
    with_mock(|m| {
        assert_eq!(m.plan_reset_calls, 0);
        assert!(m.mdi_abort_logs.is_empty());
    });
}

#[test]
fn plan_mdi_hook_queue_finish_and_next() {
    // dequeue queued MDI command
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    mock(|m| {
        m.plan_mdi_q.push_back(0x5000);
    });
    let mut f = PlanFixture::new();
    let mut env = f.env();
    unsafe { rust_task_mdi_execute_hook(&mut env) };
    with_mock(|m| {
        assert_eq!(m.mdi_pop_to_interp_calls, 1);
        assert_eq!(m.plan_interp_len, 1);
    });
    assert_eq!(f.task_queued_mdi, 0);

    // finished MDI command clears command[0] and sets IDLE
    reset_mock_data();
    let mut f = PlanFixture::new();
    f.task_command[0] = b'X';
    f.interp_state = 2;
    let mut env = f.env();
    unsafe { rust_task_mdi_execute_hook(&mut env) };
    assert_eq!(f.task_command[0], 0);
    assert_eq!(f.interp_state, 1);
    with_mock(|m| assert_eq!(m.mdi_done_logs, 1));

    // next schedules an empty execute message
    reset_mock_data();
    let mut f = PlanFixture::new();
    f.interp_state = 1;
    f.mdi_next = 1;
    let mut env = f.env();
    unsafe { rust_task_mdi_execute_hook(&mut env) };
    assert_eq!(f.mdi_next, 0);
    with_mock(|m| assert_eq!(m.mdi_empty_execute_calls, 1));

    // next stays pending while interp_list is full
    reset_mock_data();
    mock(|m| {
        m.plan_interp_len = 11;
        m.plan_interp_q = VecDeque::from((0..11).map(|i| 0x1000 + i).collect::<Vec<_>>());
    });
    let mut f = PlanFixture::new();
    f.interp_max_len = 10;
    f.mdi_next = 1;
    let mut env = f.env();
    unsafe { rust_task_mdi_execute_hook(&mut env) };
    assert_eq!(f.mdi_next, 1);
    with_mock(|m| assert_eq!(m.mdi_empty_execute_calls, 0));
}

#[test]
fn plan_mdi_hook_wait_clear_falls_through() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    mock(|m| {
        m.plan_wait = 1;
        m.plan_mdi_q.push_back(0x6000);
    });
    let mut f = PlanFixture::new();
    f.mdi_wait = 1;
    let mut env = f.env();
    unsafe { rust_task_mdi_execute_hook(&mut env) };
    with_mock(|m| {
        assert_eq!(m.plan_clear_wait_calls, 1);
        assert_eq!(m.mdi_pop_to_interp_calls, 1);
    });
    assert_eq!(f.mdi_wait, 0);

    reset_mock_data();
    mock(|m| {
        m.plan_wait = 1;
        m.plan_interp_len = 1;
        m.plan_interp_q.push_back(0x1);
    });
    let mut f = PlanFixture::new();
    f.mdi_wait = 1;
    let mut env = f.env();
    unsafe { rust_task_mdi_execute_hook(&mut env) };
    with_mock(|m| {
        assert_eq!(m.plan_clear_wait_calls, 0);
        assert_eq!(m.mdi_pop_to_interp_calls, 0);
    });
}

#[test]
fn plan_allow_while_idle_types() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    for t in [124, 125, 126, 136, 230] {
        mock(|m| m.current_command_type = t);
        let mut f = PlanFixture::new();
        let mut env = f.env();
        assert_eq!(unsafe { rust_task_allow_while_idle_type(&mut env) }, 1, "type {t}");
    }
    for t in [220, 1101, 0] {
        mock(|m| m.current_command_type = t);
        let mut f = PlanFixture::new();
        let mut env = f.env();
        assert_eq!(unsafe { rust_task_allow_while_idle_type(&mut env) }, 0, "type {t}");
    }
}

// ---------------------------------------------------------------------------
// P2-04 D: emcTaskPlan scheduling switch
// ---------------------------------------------------------------------------

unsafe extern "C" fn cb_pc_mdi_len() -> i32 {
    with_mock(|m| m.plan_mdi_q.len() as i32)
}
unsafe extern "C" fn cb_pc_mdi_append(cmd: *mut std::ffi::c_void) {
    let mut g = MOCK.lock().unwrap();
    let m = g.as_mut().unwrap();
    m.mdi_append_calls += 1;
    m.plan_mdi_q.push_back(cmd as usize);
}
unsafe extern "C" fn cb_pc_current() -> *mut std::ffi::c_void {
    with_mock(|m| m.current_command_ptr as *mut std::ffi::c_void)
}
unsafe extern "C" fn cb_pc_type(cmd: *mut std::ffi::c_void) -> i32 {
    let key = cmd as usize;
    with_mock(|m| m.command_types.get(&key).copied().unwrap_or(0))
}
unsafe extern "C" fn cb_pc_serial(cmd: *mut std::ffi::c_void) -> i32 {
    let key = cmd as usize;
    with_mock(|m| m.plan_cmd_serials.get(&key).copied().unwrap_or(0))
}
unsafe extern "C" fn cb_pc_issue(cmd: *mut std::ffi::c_void) -> i32 {
    let mut g = MOCK.lock().unwrap();
    let m = g.as_mut().unwrap();
    m.issue_cmds.push(cmd as usize);
    m.issue_rc
}
unsafe extern "C" fn cb_pc_queue(cmd: *mut std::ffi::c_void) -> i32 {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().queue_cmds.push(cmd as usize);
    0
}
unsafe extern "C" fn cb_pc_queue_synch() {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().queue_synch_calls += 1;
}
unsafe extern "C" fn cb_pc_issue_synch() -> i32 {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().issue_synch_calls += 1;
    0
}
unsafe extern "C" fn cb_pc_issue_run() -> i32 {
    let mut g = MOCK.lock().unwrap();
    let m = g.as_mut().unwrap();
    m.issue_run_calls += 1;
    m.issue_run_rc
}
unsafe extern "C" fn cb_pc_set_wait() -> i32 {
    let mut g = MOCK.lock().unwrap();
    let m = g.as_mut().unwrap();
    m.plan_set_wait_calls += 1;
    m.plan_wait = 1;
    0
}
unsafe extern "C" fn cb_pc_is_wait() -> i32 {
    with_mock(|m| m.plan_wait)
}
unsafe extern "C" fn cb_pc_reading() {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().readahead_reading_calls += 1;
}
unsafe extern "C" fn cb_pc_waiting() {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().readahead_waiting_calls += 1;
}
unsafe extern "C" fn cb_pc_mdi_hook() {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().mdi_hook_calls += 1;
}
unsafe extern "C" fn cb_pc_allow_idle() -> i32 {
    with_mock(|m| m.allow_idle)
}
unsafe extern "C" fn cb_pc_traj_pause() -> i32 {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().traj_pause_calls += 1;
    0
}
unsafe extern "C" fn cb_pc_traj_step() -> i32 {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().traj_step_calls += 1;
    0
}
unsafe extern "C" fn cb_pc_operator_error(kind: i32, t: i32) {
    let mut g = MOCK.lock().unwrap();
    g.as_mut().unwrap().operator_error_type_log.push((kind, t));
}
unsafe extern "C" fn cb_pc_offset_applied() -> i32 {
    with_mock(|m| m.external_offset_applied)
}

struct PlanCmdFixture {
    task_state: i32,
    task_mode: i32,
    task_interp_state: i32,
    task_paused: i32,
    echo_serial: i32,
    motion_paused: bool,
    motion_queue: i32,
    interp_resume_state: i32,
    stepping: i32,
    stepping_wait: i32,
    task_queued_mdi: i32,
    emc_task_command: *mut std::ffi::c_void,
}

impl PlanCmdFixture {
    fn new() -> PlanCmdFixture {
        PlanCmdFixture {
            task_state: 4,      // ON
            task_mode: 2,       // AUTO
            task_interp_state: 1, // IDLE
            task_paused: 0,
            echo_serial: 0,
            motion_paused: false,
            motion_queue: 0,
            interp_resume_state: 1,
            stepping: 0,
            stepping_wait: 0,
            task_queued_mdi: 0,
            emc_task_command: ptr::null_mut(),
        }
    }
    fn env(&mut self) -> TaskPlanCmdEnv {
        TaskPlanCmdEnv {
            task_state: &mut self.task_state,
            task_mode: &mut self.task_mode,
            task_interp_state: &mut self.task_interp_state,
            task_paused: &mut self.task_paused,
            echo_serial: &mut self.echo_serial,
            motion_paused: &mut self.motion_paused,
            motion_queue: &mut self.motion_queue,
            interp_resume_state: &mut self.interp_resume_state,
            stepping: &mut self.stepping,
            stepping_wait: &mut self.stepping_wait,
            mdi_execute_queue_len: cb_pc_mdi_len,
            mdi_execute_queue_append: cb_pc_mdi_append,
            task_queued_mdi: &mut self.task_queued_mdi,
            interp_list_len: cb_plan_interp_list_len,
            emc_task_command: &mut self.emc_task_command,
            current_command: cb_pc_current,
            command_type: cb_pc_type,
            command_serial: cb_pc_serial,
            issue_command: cb_pc_issue,
            queue_command: cb_pc_queue,
            queue_synch: cb_pc_queue_synch,
            issue_synch: cb_pc_issue_synch,
            issue_run_from_start: cb_pc_issue_run,
            plan_set_wait: cb_pc_set_wait,
            plan_is_wait: cb_pc_is_wait,
            readahead_reading: cb_pc_reading,
            readahead_waiting: cb_pc_waiting,
            mdi_execute_hook: cb_pc_mdi_hook,
            allow_while_idle_type: cb_pc_allow_idle,
            traj_pause: cb_pc_traj_pause,
            traj_step: cb_pc_traj_step,
            operator_error_type: cb_pc_operator_error,
            external_offset_applied: cb_pc_offset_applied,
        }
    }
}

fn pc_cmd(cmd: usize, t: i32, serial: i32) {
    mock(|m| {
        m.current_command_ptr = cmd;
        m.command_types.insert(cmd, t);
        m.plan_cmd_serials.insert(cmd, serial);
    });
}

fn pc_run(f: &mut PlanCmdFixture) -> i32 {
    let mut env = f.env();
    unsafe { rust_task_plan(&mut env) }
}

#[test]
fn plan_cmd_operator_error_is_always_issued() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    let mut f = PlanCmdFixture::new();
    f.task_state = 3; // OFF
    f.echo_serial = 0;
    pc_cmd(0x1000, 11, 5);
    assert_eq!(pc_run(&mut f), 0);
    with_mock(|m| assert_eq!(m.issue_cmds, vec![0x1000]));

    // same serial as echo_serial -> no new command
    reset_mock_data();
    let mut f = PlanCmdFixture::new();
    f.echo_serial = 5;
    pc_cmd(0x2000, 11, 5);
    assert_eq!(pc_run(&mut f), 0);
    with_mock(|m| assert!(m.issue_cmds.is_empty()));
}

#[test]
fn plan_cmd_off_unknown_and_immediate() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    let mut f = PlanCmdFixture::new();
    f.task_state = 3; // OFF
    f.task_mode = 2;
    pc_cmd(0x3000, 999999, 5);
    assert_eq!(pc_run(&mut f), -1);
    with_mock(|m| assert_eq!(m.operator_error_type_log, vec![(0, 999999)]));

    reset_mock_data();
    let mut f = PlanCmdFixture::new();
    f.task_state = 3;
    f.task_mode = 1;
    pc_cmd(0x4000, 122, 5); // EMC_JOINT_DISABLE_TYPE
    assert_eq!(pc_run(&mut f), 0);
    with_mock(|m| assert_eq!(m.issue_cmds, vec![0x4000]));

    // JOINT_OVERRIDE_LIMITS is only issued in manual mode
    reset_mock_data();
    let mut f = PlanCmdFixture::new();
    f.task_state = 3; // OFF
    f.task_mode = 2;
    pc_cmd(0x5000, 129, 5);
    assert_eq!(pc_run(&mut f), 0);
    with_mock(|m| assert!(m.issue_cmds.is_empty()));
    reset_mock_data();
    let mut f = PlanCmdFixture::new();
    f.task_state = 3;
    f.task_mode = 1; // MANUAL
    pc_cmd(0x5001, 129, 5);
    assert_eq!(pc_run(&mut f), 0);
    with_mock(|m| assert_eq!(m.issue_cmds, vec![0x5001]));
}

#[test]
fn plan_cmd_off_tool_load_table_and_set_number() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    let mut f = PlanCmdFixture::new();
    f.task_state = 3;
    f.task_mode = 2;
    pc_cmd(0x6000, 1107, 5); // EMC_TOOL_LOAD_TOOL_TABLE_TYPE
    assert_eq!(pc_run(&mut f), 0);
    with_mock(|m| {
        assert_eq!(m.queue_cmds, vec![0x6000]);
        assert_eq!(m.plan_set_wait_calls, 1);
        assert_eq!(m.queue_synch_calls, 1);
    });

    reset_mock_data();
    let mut f = PlanCmdFixture::new();
    f.task_state = 3;
    f.task_mode = 2;
    pc_cmd(0x6100, 1109, 5); // EMC_TOOL_SET_NUMBER_TYPE
    assert_eq!(pc_run(&mut f), 0);
    with_mock(|m| {
        assert_eq!(m.queue_cmds, vec![0x6100]);
        assert_eq!(m.plan_set_wait_calls, 0);
        assert_eq!(m.queue_synch_calls, 1);
    });
}

#[test]
fn plan_cmd_manual_actions() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    let mut f = PlanCmdFixture::new();
    f.task_state = 4;
    f.task_mode = 1;
    pc_cmd(0x7000, 509, 5); // EMC_TASK_PLAN_EXECUTE_TYPE
    assert_eq!(pc_run(&mut f), 0);
    with_mock(|m| {
        assert_eq!(m.issue_synch_calls, 1);
        assert_eq!(m.issue_cmds, vec![0x7000]);
    });

    reset_mock_data();
    let mut f = PlanCmdFixture::new();
    f.task_state = 4;
    f.task_mode = 1;
    mock(|m| m.external_offset_applied = 1);
    pc_cmd(0x7100, 507, 5); // EMC_TASK_PLAN_RUN_TYPE
    assert_eq!(pc_run(&mut f), -1);
    with_mock(|m| assert!(m.issue_cmds.is_empty()));
    mock(|m| m.external_offset_applied = 0);
    assert_eq!(pc_run(&mut f), 0);

    reset_mock_data();
    let mut f = PlanCmdFixture::new();
    f.task_state = 4;
    f.task_mode = 1;
    pc_cmd(0x7200, 999999, 5);
    assert_eq!(pc_run(&mut f), -1);
    with_mock(|m| assert_eq!(m.operator_error_type_log, vec![(1, 999999)]));

    // manual immediate type
    reset_mock_data();
    let mut f = PlanCmdFixture::new();
    f.task_state = 4;
    f.task_mode = 1;
    pc_cmd(0x7300, 122, 5); // JOINT_DISABLE is in manual list
    assert_eq!(pc_run(&mut f), 0);
    with_mock(|m| assert_eq!(m.issue_cmds, vec![0x7300]));
}

#[test]
fn plan_cmd_auto_idle_step() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    let mut f = PlanCmdFixture::new();
    f.task_state = 4;
    f.task_mode = 2;
    f.task_interp_state = 1; // IDLE
    f.interp_resume_state = 7;
    pc_cmd(0x8000, 511, 5); // STEP
    assert_eq!(pc_run(&mut f), 0);
    assert_eq!(f.task_interp_state, 3); // PAUSED
    assert_eq!(f.interp_resume_state, 1);
    assert_eq!(f.task_paused, 1);
    with_mock(|m| {
        assert_eq!(m.issue_run_calls, 1);
        assert_eq!(m.traj_pause_calls, 1);
    });

    // failure of run-from-start skips pause/state changes
    reset_mock_data();
    let mut f = PlanCmdFixture::new();
    f.task_state = 4;
    f.task_mode = 2;
    f.task_interp_state = 1;
    mock(|m| m.issue_run_rc = -1);
    pc_cmd(0x8100, 511, 5);
    assert_eq!(pc_run(&mut f), -1);
    assert_eq!(f.task_interp_state, 1);
    assert_eq!(f.task_paused, 0);
    with_mock(|m| assert_eq!(m.traj_pause_calls, 0));
}

#[test]
fn plan_cmd_auto_idle_unknown_and_tool() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    let mut f = PlanCmdFixture::new();
    f.task_state = 4;
    f.task_mode = 2;
    f.task_interp_state = 1;
    pc_cmd(0x9000, 999999, 5);
    assert_eq!(pc_run(&mut f), -1);
    with_mock(|m| assert_eq!(m.operator_error_type_log, vec![(2, 999999)]));

    // allow_while_idle_type permits jog-like commands
    reset_mock_data();
    let mut f = PlanCmdFixture::new();
    f.task_state = 4;
    f.task_mode = 2;
    f.task_interp_state = 1;
    mock(|m| m.allow_idle = 1);
    pc_cmd(0x9100, 124, 5); // JOG_CONT
    assert_eq!(pc_run(&mut f), 0);
    with_mock(|m| assert_eq!(m.issue_cmds, vec![0x9100]));

    // tool table commands queue even when auto idle
    reset_mock_data();
    let mut f = PlanCmdFixture::new();
    f.task_state = 4;
    f.task_mode = 2;
    f.task_interp_state = 1;
    pc_cmd(0x9200, 1107, 5);
    assert_eq!(pc_run(&mut f), 0);
    with_mock(|m| {
        assert_eq!(m.queue_cmds, vec![0x9200]);
        assert_eq!(m.plan_set_wait_calls, 1);
        assert_eq!(m.queue_synch_calls, 1);
    });
}

#[test]
fn plan_cmd_auto_reading_and_waiting() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    let mut f = PlanCmdFixture::new();
    f.task_state = 4;
    f.task_mode = 2;
    f.task_interp_state = 2; // READING
    pc_cmd(0xa000, 216, 5); // TRAJ_PAUSE in reading list
    assert_eq!(pc_run(&mut f), 0);
    with_mock(|m| {
        assert_eq!(m.issue_cmds, vec![0xa000]);
        assert_eq!(m.readahead_reading_calls, 0);
    });

    // reading step
    reset_mock_data();
    let mut f = PlanCmdFixture::new();
    f.task_state = 4;
    f.task_mode = 2;
    f.task_interp_state = 2;
    pc_cmd(0xa100, 511, 5);
    assert_eq!(pc_run(&mut f), 0);
    assert_eq!(f.stepping, 1);
    assert_eq!(f.stepping_wait, 0);
    with_mock(|m| assert_eq!(m.readahead_reading_calls, 1));

    // reading unknown
    reset_mock_data();
    let mut f = PlanCmdFixture::new();
    f.task_state = 4;
    f.task_mode = 2;
    f.task_interp_state = 2;
    pc_cmd(0xa200, 999999, 5);
    assert_eq!(pc_run(&mut f), -1);
    with_mock(|m| {
        assert_eq!(m.operator_error_type_log, vec![(3, 999999)]);
        assert_eq!(m.readahead_reading_calls, 1);
    });

    // waiting immediate + readahead_waiting
    reset_mock_data();
    let mut f = PlanCmdFixture::new();
    f.task_state = 4;
    f.task_mode = 2;
    f.task_interp_state = 4; // WAITING
    pc_cmd(0xa300, 209, 5); // TRAJ_SET_SCALE
    assert_eq!(pc_run(&mut f), 0);
    with_mock(|m| {
        assert_eq!(m.issue_cmds, vec![0xa300]);
        assert_eq!(m.readahead_waiting_calls, 1);
    });

    // waiting unknown
    reset_mock_data();
    let mut f = PlanCmdFixture::new();
    f.task_state = 4;
    f.task_mode = 2;
    f.task_interp_state = 4;
    pc_cmd(0xa400, 999999, 5);
    assert_eq!(pc_run(&mut f), -1);
    with_mock(|m| {
        assert_eq!(m.operator_error_type_log, vec![(5, 999999)]);
        assert_eq!(m.readahead_waiting_calls, 1);
    });
}

#[test]
fn plan_cmd_auto_paused_step() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    let mut f = PlanCmdFixture::new();
    f.task_state = 4;
    f.task_mode = 2;
    f.task_interp_state = 3; // PAUSED
    f.motion_paused = true;
    f.motion_queue = 2;
    pc_cmd(0xb000, 511, 5);
    assert_eq!(pc_run(&mut f), 0);
    assert_eq!(f.stepping, 1);
    assert_eq!(f.task_paused, 1);
    assert_eq!(f.task_interp_state, 3);
    with_mock(|m| assert_eq!(m.traj_step_calls, 1));

    reset_mock_data();
    let mut f = PlanCmdFixture::new();
    f.task_state = 4;
    f.task_mode = 2;
    f.task_interp_state = 3;
    f.motion_paused = false;
    f.interp_resume_state = 2;
    pc_cmd(0xb100, 511, 5);
    assert_eq!(pc_run(&mut f), 0);
    assert_eq!(f.task_interp_state, 2);
    assert_eq!(f.task_paused, 1);
    with_mock(|m| assert_eq!(m.traj_step_calls, 0));
}

#[test]
fn plan_cmd_mdi_execute_queue_vs_issue() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    let mut f = PlanCmdFixture::new();
    f.task_state = 4;
    f.task_mode = 3; // MDI
    pc_cmd(0xc000, 509, 5); // PLAN_EXECUTE
    assert_eq!(pc_run(&mut f), 0);
    with_mock(|m| {
        assert_eq!(m.issue_cmds, vec![0xc000]);
        assert_eq!(m.mdi_hook_calls, 1);
    });

    // non-empty MDI queue -> queue instead of issue
    reset_mock_data();
    let mut f = PlanCmdFixture::new();
    f.task_state = 4;
    f.task_mode = 3;
    mock(|m| m.plan_mdi_q.push_back(0x1));
    pc_cmd(0xc100, 509, 5);
    assert_eq!(pc_run(&mut f), 0);
    assert_eq!(f.task_queued_mdi, 2);
    with_mock(|m| {
        assert!(m.issue_cmds.is_empty());
        assert_eq!(m.mdi_append_calls, 1);
        assert_eq!(m.mdi_hook_calls, 1);
    });

    // plan wait set also forces queueing
    reset_mock_data();
    let mut f = PlanCmdFixture::new();
    f.task_state = 4;
    f.task_mode = 3;
    mock(|m| m.plan_wait = 1);
    pc_cmd(0xc200, 509, 5);
    assert_eq!(pc_run(&mut f), 0);
    with_mock(|m| {
        assert!(m.issue_cmds.is_empty());
        assert_eq!(m.mdi_append_calls, 1);
    });
}

#[test]
fn plan_cmd_mdi_unknown_allowed_and_not() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    let mut f = PlanCmdFixture::new();
    f.task_state = 4;
    f.task_mode = 3;
    pc_cmd(0xd000, 999999, 5);
    assert_eq!(pc_run(&mut f), -1);
    with_mock(|m| {
        assert_eq!(m.operator_error_type_log, vec![(6, 999999)]);
        assert_eq!(m.mdi_hook_calls, 1);
    });

    reset_mock_data();
    let mut f = PlanCmdFixture::new();
    f.task_state = 4;
    f.task_mode = 3;
    mock(|m| m.allow_idle = 1);
    pc_cmd(0xd100, 124, 5);
    assert_eq!(pc_run(&mut f), 0);
    with_mock(|m| assert_eq!(m.issue_cmds, vec![0xd100]));
}

#[test]
fn plan_cmd_invalid_interp_state_and_mode() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    let mut f = PlanCmdFixture::new();
    f.task_state = 4;
    f.task_mode = 2;
    f.task_interp_state = 77;
    pc_cmd(0xe000, 122, 5);
    assert_eq!(pc_run(&mut f), -1);
    with_mock(|m| assert!(m.operator_error_type_log.is_empty()));

    reset_mock_data();
    let mut f = PlanCmdFixture::new();
    f.task_state = 4;
    f.task_mode = 9; // invalid mode
    pc_cmd(0xe100, 122, 5);
    assert_eq!(pc_run(&mut f), 0);
    with_mock(|m| assert!(m.issue_cmds.is_empty()));
}

// ---------------------------------------------------------------------------
// P2-04 E: emcTaskIssueCommand dispatch
// ---------------------------------------------------------------------------

unsafe extern "C" fn cb_issue_mdi_abort() {
    ISSUE_MDI_ABORT_CALLS.fetch_add(1, Ordering::SeqCst);
}
unsafe extern "C" fn cb_issue_queue_synch() {
    ISSUE_QUEUE_SYNCH_CALLS.fetch_add(1, Ordering::SeqCst);
}

struct IssueFixture {
    task_mode: i32,
    task_interp_state: i32,
    task_current_line: i32,
    task_exec_state: i32,
    task_paused: i32,
    task_file: [u8; 255],
    task_command: [u8; 255],
    task_tool_offset: [f64; 9],
    task_g5x_offset: [f64; 9],
    task_g5x_index: i32,
    task_g92_offset: [f64; 9],
    task_rotation_xy: f64,
    task_input_timeout: bool,
    task_debug: i32,
    taskplanopen: i32,
    no_force_homing: i32,
    program_start_line: i32,
    interp_resume_state: i32,
    mdi_level: i32,
    mdi_next: i32,
    mdi_wait: i32,
    stepping: i32,
    stepping_wait: i32,
    aux_input_wait_index: i32,
    aux_input_wait_type: i32,
    task_exec_delay_timeout: f64,
    emc_debug: i32,
    motion_spindles: i32,
    emc_task_command: *mut std::ffi::c_void,
}

impl IssueFixture {
    fn new() -> IssueFixture {
        IssueFixture {
            task_mode: 2,
            task_interp_state: 1,
            task_current_line: 0,
            task_exec_state: 2,
            task_paused: 0,
            task_file: [0; 255],
            task_command: [0; 255],
            task_tool_offset: [0.0; 9],
            task_g5x_offset: [0.0; 9],
            task_g5x_index: 0,
            task_g92_offset: [0.0; 9],
            task_rotation_xy: 0.0,
            task_input_timeout: false,
            task_debug: 0,
            taskplanopen: 0,
            no_force_homing: 0,
            program_start_line: 0,
            interp_resume_state: 1,
            mdi_level: -1,
            mdi_next: 0,
            mdi_wait: 0,
            stepping: 0,
            stepping_wait: 0,
            aux_input_wait_index: 0,
            aux_input_wait_type: 0,
            task_exec_delay_timeout: 0.0,
            emc_debug: 0,
            motion_spindles: 2,
            emc_task_command: ptr::null_mut(),
        }
    }
    fn env(&mut self) -> TaskIssueEnv {
        TaskIssueEnv {
            task_mode: &mut self.task_mode,
            task_interp_state: &mut self.task_interp_state,
            task_current_line: &mut self.task_current_line,
            task_exec_state: &mut self.task_exec_state,
            task_paused: &mut self.task_paused,
            task_file: self.task_file.as_mut_ptr() as *mut c_char,
            task_command: self.task_command.as_mut_ptr() as *mut c_char,
            task_tool_offset: self.task_tool_offset.as_mut_ptr(),
            task_g5x_offset: self.task_g5x_offset.as_mut_ptr(),
            task_g5x_index: &mut self.task_g5x_index,
            task_g92_offset: self.task_g92_offset.as_mut_ptr(),
            task_rotation_xy: &mut self.task_rotation_xy,
            task_input_timeout: &mut self.task_input_timeout,
            task_debug: &mut self.task_debug,
            taskplanopen: &mut self.taskplanopen,
            no_force_homing: &mut self.no_force_homing,
            program_start_line: &mut self.program_start_line,
            interp_resume_state: &mut self.interp_resume_state,
            mdi_level: &mut self.mdi_level,
            mdi_next: &mut self.mdi_next,
            mdi_wait: &mut self.mdi_wait,
            stepping: &mut self.stepping,
            stepping_wait: &mut self.stepping_wait,
            aux_input_wait_index: &mut self.aux_input_wait_index,
            aux_input_wait_type: &mut self.aux_input_wait_type,
            task_exec_delay_timeout: &mut self.task_exec_delay_timeout,
            emc_debug: &mut self.emc_debug,
            motion_spindles: &mut self.motion_spindles,
            emc_task_command: &mut self.emc_task_command,
            mdi_execute_abort: cb_issue_mdi_abort,
            queue_synch: cb_issue_queue_synch,
        }
    }
}

fn issue_cmd(t: i32) -> TaskIssueCmd {
    TaskIssueCmd {
        cmd_type: t,
        cmd_ptr: ptr::null_mut(),
        id: 0,
        joint: 0,
        joint_or_axis: 0,
        jjogmode: 0,
        tool: 0,
        toolno: 0,
        pocket: 0,
        orientation: 0,
        spindle: 0,
        mode: 0,
        state: 0,
        index: 0,
        input_type: 0,
        wait_type: 0,
        probe_type: 0,
        indexer_jnum: 0,
        g5x_index: 0,
        turn: 0,
        use_index: 0,
        encoder_does_not_reset: 0,
        ignore_limits: 0,
        is_shared: 0,
        home_sequence: 0,
        volatile_home: 0,
        locking_indexer: 0,
        absolute_encoder: 0,
        debug: 0,
        line: 0,
        enable: 0,
        now: 0,
        dout_start: 0,
        dout_end: 0,
        velocity_mode: 0,
        state_bool: 0,
        adaptive_status: 0,
        comp_type: 0,
        wait_for_speed: 0,
        move_type: 0,
        cond: 0,
        scale: 0.0,
        velocity: 0.0,
        ini_maxvel: 0.0,
        acceleration: 0.0,
        vel: 0.0,
        incr: 0.0,
        pos: 0.0,
        backlash: 0.0,
        home: 0.0,
        home_offset: 0.0,
        home_final_vel: 0.0,
        search_vel: 0.0,
        latch_vel: 0.0,
        ferror: 0.0,
        limit: 0.0,
        delay: 0.0,
        tolerance: 0.0,
        feed_per_revolution: 0.0,
        rotation: 0.0,
        diameter: 0.0,
        frontangle: 0.0,
        backangle: 0.0,
        speed: 0.0,
        factor: 0.0,
        xoffset: 0.0,
        orient_angle: 0.0,
        start: 0.0,
        end: 0.0,
        timeout: 0.0,
        pose1: [0.0; 9],
        cart1: [0.0; 3],
        cart2: [0.0; 3],
        str1: ptr::null(),
    }
}

fn issue_reset() {
    let _ = issue_log_take();
    ISSUE_PLAN_EXECUTE_RC.store(0, Ordering::SeqCst);
    ISSUE_PLAN_LEVEL.store(0, Ordering::SeqCst);
    ISSUE_PLAN_OPEN_RC.store(0, Ordering::SeqCst);
    ISSUE_PLAN_CLOSE_RC.store(0, Ordering::SeqCst);
    ISSUE_PLAN_INIT_RC.store(0, Ordering::SeqCst);
    ISSUE_PLAN_SYNCH_RC.store(0, Ordering::SeqCst);
    ISSUE_ALL_HOMED.store(0, Ordering::SeqCst);
    ISSUE_OPTIONAL_STOP.store(0, Ordering::SeqCst);
    *ISSUE_NOW.lock().unwrap() = 0.0;
    ISSUE_MDI_ABORT_CALLS.store(0, Ordering::SeqCst);
    ISSUE_QUEUE_SYNCH_CALLS.store(0, Ordering::SeqCst);
    ISSUE_INTERP_OPEN_RC.store(0, Ordering::SeqCst);
    ISSUE_INTERP_READ_RC.store(0, Ordering::SeqCst);
    ISSUE_INTERP_EXECUTE_RC.store(0, Ordering::SeqCst);
    ISSUE_INTERP_EXECUTE_LINE_RC.store(0, Ordering::SeqCst);
    ISSUE_INTERP_SYNCH_RC.store(0, Ordering::SeqCst);
    ISSUE_INTERP_CLOSE_RC.store(0, Ordering::SeqCst);
    ISSUE_INTERP_RESET_RC.store(0, Ordering::SeqCst);
    ISSUE_INTERP_LINE.store(0, Ordering::SeqCst);
    ISSUE_INTERP_CALL_LEVEL.store(0, Ordering::SeqCst);
    ISSUE_INTERP_ON_ABORT_RC.store(0, Ordering::SeqCst);
    ISSUE_PRINT_ERRORS.lock().unwrap().clear();
}

fn issue_run(f: &mut IssueFixture, c: &TaskIssueCmd) -> i32 {
    let mut env = f.env();
    unsafe { rust_task_issue_command(&mut env, c) }
}

#[test]
fn issue_operator_and_simple_dispatch() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    issue_reset();
    let mut f = IssueFixture::new();
    let mut c = issue_cmd(11); // EMC_OPERATOR_ERROR_TYPE
    c.id = 7;
    let msg = b"boom\0";
    c.str1 = msg.as_ptr() as *const c_char;
    assert_eq!(issue_run(&mut f, &c), 0);
    let log = issue_log_take();
    assert_eq!(log.len(), 1);
    assert!(log[0].starts_with("task_rust_emc_operator_error nums=[7.000000] strs=[\"boom\"]"), "{log:?}");

    issue_reset();
    let mut f = IssueFixture::new();
    let mut c = issue_cmd(122); // EMC_JOINT_DISABLE_TYPE
    c.joint = 3;
    assert_eq!(issue_run(&mut f, &c), 0);
    let log = issue_log_take();
    assert!(log[0].starts_with("task_rust_emc_joint_disable nums=[3.000000]"), "{log:?}");

    issue_reset();
    let mut f = IssueFixture::new();
    let c = issue_cmd(999999);
    assert_eq!(issue_run(&mut f, &c), 0);
    assert!(issue_log_take().is_empty());
}

#[test]
fn issue_homing_pose_and_tool_field_mapping() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    issue_reset();
    let mut f = IssueFixture::new();
    let mut c = issue_cmd(112); // EMC_JOINT_SET_HOMING_PARAMS_TYPE
    c.joint = 1;
    c.home = 1.5;
    c.home_offset = 2.5;
    c.home_final_vel = 3.5;
    c.search_vel = 4.5;
    c.latch_vel = 5.5;
    c.use_index = 1;
    c.encoder_does_not_reset = 2;
    c.ignore_limits = 3;
    c.is_shared = 4;
    c.home_sequence = 5;
    c.volatile_home = 6;
    c.locking_indexer = 7;
    c.absolute_encoder = 8;
    issue_run(&mut f, &c);
    let log = issue_log_take();
    assert!(log[0].contains("task_rust_emc_joint_set_homing_params nums=[1.000000,1.500000,2.500000,3.500000,4.500000,5.500000,1.000000,2.000000,3.000000,4.000000,5.000000,6.000000,7.000000,8.000000]"), "{log:?}");

    issue_reset();
    let mut f = IssueFixture::new();
    let mut c = issue_cmd(220); // LINEAR_MOVE
    c.pose1 = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0];
    c.move_type = 11;
    c.vel = 12.0;
    c.ini_maxvel = 13.0;
    c.acceleration = 14.0;
    c.indexer_jnum = 5;
    issue_run(&mut f, &c);
    let log = issue_log_take();
    assert_eq!(log.len(), 2);
    assert!(log[0].starts_with("task_rust_emc_traj_update_tag"), "{log:?}");
    assert!(log[1].contains("nums=[1.000000,2.000000,3.000000,4.000000,5.000000,6.000000,7.000000,8.000000,9.000000,11.000000,12.000000,13.000000,14.000000,5.000000]"), "{log:?}");

    issue_reset();
    let mut f = IssueFixture::new();
    let mut c = issue_cmd(1108); // TOOL_SET_OFFSET
    c.pocket = 2;
    c.toolno = 5;
    c.pose1 = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0];
    c.diameter = 10.0;
    c.frontangle = 11.0;
    c.backangle = 12.0;
    c.orientation = 9;
    issue_run(&mut f, &c);
    let log = issue_log_take();
    assert!(log[0].contains("task_rust_emc_tool_set_offset nums=[2.000000,5.000000,1.000000,2.000000,3.000000,4.000000,5.000000,6.000000,7.000000,8.000000,9.000000,10.000000,11.000000,12.000000,9.000000]"), "{log:?}");
}

#[test]
fn issue_state_side_effects() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    issue_reset();
    let mut f = IssueFixture::new();
    let mut c = issue_cmd(226); // TRAJ_SET_ROTATION
    c.rotation = 33.0;
    issue_run(&mut f, &c);
    assert_eq!(f.task_rotation_xy, 33.0);

    issue_reset();
    let mut f = IssueFixture::new();
    let mut c = issue_cmd(223); // TRAJ_SET_OFFSET
    c.pose1 = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0];
    issue_run(&mut f, &c);
    assert_eq!(f.task_tool_offset, [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0]);
    assert!(issue_log_take()[0].contains("task_rust_emc_traj_set_offset nums=[1.000000,2.000000,3.000000,4.000000,5.000000,6.000000,7.000000,8.000000,9.000000]"), "set_offset");

    issue_reset();
    let mut f = IssueFixture::new();
    let mut c = issue_cmd(22); // SET_DEBUG
    c.debug = 5;
    issue_run(&mut f, &c);
    assert_eq!(f.emc_debug, 5);
    assert_eq!(f.task_debug, 5);
    let log = issue_log_take();
    assert_eq!(log.len(), 2);
    assert!(log[0].contains("task_rust_emc_io_set_debug nums=[5.000000]"));
    assert!(log[1].contains("task_rust_emc_motion_set_debug nums=[5.000000]"));

    issue_reset();
    let mut f = IssueFixture::new();
    let mut c = issue_cmd(1209); // AUX_INPUT_WAIT
    c.timeout = 0.0;
    c.index = 4;
    issue_run(&mut f, &c);
    assert_eq!(f.task_input_timeout, false);
    assert_eq!(f.aux_input_wait_index, -1);
    assert_eq!(f.task_exec_delay_timeout, 0.0);
    c.timeout = 2.5;
    c.wait_type = 3;
    c.index = 6;
    issue_run(&mut f, &c);
    assert_eq!(f.task_input_timeout, true);
    assert_eq!(f.aux_input_wait_type, 3);
    assert_eq!(f.aux_input_wait_index, 6);
    assert_eq!(f.task_exec_delay_timeout, 2.5);
}

#[test]
fn issue_task_abort_sequence() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    issue_reset();
    let mut f = IssueFixture::new();
    f.motion_spindles = 3;
    let c = issue_cmd(503); // TASK_ABORT
    assert_eq!(issue_run(&mut f, &c), 0);
    let log = issue_log_take();
    let names: Vec<&str> = log.iter().map(|s| s.split(' ').next().unwrap()).collect();
    assert_eq!(
        names,
        vec![
            "task_rust_emc_task_abort",
            "task_rust_emc_motion_abort",
            "task_rust_emc_task_state_restore",
            "task_rust_emc_io_abort",
            "task_rust_emc_spindle_abort",
            "task_rust_emc_spindle_abort",
            "task_rust_emc_spindle_abort",
            "task_rust_emc_abort_cleanup",
        ],
        "{log:?}"
    );
    assert!(log[3].contains("nums=[8.000000]"));
    assert!(log[4].contains("nums=[0.000000]"));
    assert!(log[5].contains("nums=[1.000000]"));
    assert!(log[6].contains("nums=[2.000000]"));
    assert!(log[7].contains("nums=[8.000000]"));
    assert_eq!(ISSUE_MDI_ABORT_CALLS.load(Ordering::SeqCst), 1);
}

#[test]
fn issue_set_mode_manual_reset_and_auto_busy() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    issue_reset();
    let mut f = IssueFixture::new();
    f.task_mode = 2; // AUTO
    f.task_interp_state = 2; // READING
    let mut c = issue_cmd(504); // TASK_SET_MODE
    c.mode = 1; // MANUAL
    assert_eq!(issue_run(&mut f, &c), 0);
    let log = issue_log_take();
    assert!(log[0].contains("task_rust_emc_operator_error_kind nums=[0.000000]"), "{log:?}");
    assert_eq!(f.task_mode, 2);

    issue_reset();
    let mut f = IssueFixture::new();
    f.task_mode = 2;
    f.task_interp_state = 1; // IDLE
    f.task_current_line = 9;
    f.stepping = 1;
    f.stepping_wait = 1;
    f.emc_task_command = 0x1234 as *mut std::ffi::c_void;
    c.mode = 1;
    assert_eq!(issue_run(&mut f, &c), 0);
    let log = issue_log_take();
    let names: Vec<&str> = log.iter().map(|s| s.split(' ').next().unwrap()).collect();
    assert_eq!(
        names,
        vec![
            "task_rust_emc_task_abort",
            "task_rust_emc_plan_close",
            "task_rust_emc_interp_list_clear",
            "task_rust_emc_task_set_mode",
        ],
        "{log:?}"
    );
    assert_eq!(ISSUE_MDI_ABORT_CALLS.load(Ordering::SeqCst), 1);
    assert_eq!(ISSUE_QUEUE_SYNCH_CALLS.load(Ordering::SeqCst), 1);
    assert_eq!(f.task_current_line, 0);
    assert_eq!(f.task_interp_state, 1);
    assert_eq!(f.task_exec_state, 2);
    assert_eq!(f.stepping, 0);
    assert_eq!(f.stepping_wait, 0);
    assert!(f.emc_task_command.is_null());
    assert!(log[3].contains("nums=[1.000000]"));
}

#[test]
fn issue_plan_execute_run_pause_resume() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    issue_reset();
    let mut f = IssueFixture::new();
    ISSUE_ALL_HOMED.store(0, Ordering::SeqCst);
    let c = issue_cmd(509); // PLAN_EXECUTE
    assert_eq!(issue_run(&mut f, &c), -1);
    assert!(issue_log_take().iter().any(|s| s.contains("task_rust_emc_operator_error_kind nums=[3.000000]")));

    issue_reset();
    let mut f = IssueFixture::new();
    f.task_mode = 3; // MDI
    ISSUE_ALL_HOMED.store(1, Ordering::SeqCst);
    ISSUE_PLAN_EXECUTE_RC.store(2, Ordering::SeqCst);
    let mut c = issue_cmd(509);
    let cmd = b"G0 X1\0";
    c.str1 = cmd.as_ptr() as *const c_char;
    assert_eq!(issue_run(&mut f, &c), 0);
    assert_eq!(f.mdi_wait, 1);
    assert_eq!(ISSUE_QUEUE_SYNCH_CALLS.load(Ordering::SeqCst), 1);
    assert_eq!(&f.task_command[..6], b"G0 X1\0");
    let log = issue_log_take();
    assert!(log.iter().any(|s| s.starts_with("task_rust_emc_plan_execute")), "{log:?}");
    assert!(log.iter().any(|s| s.starts_with("task_rust_emc_plan_set_wait")), "{log:?}");

    issue_reset();
    let mut f = IssueFixture::new();
    f.task_mode = 3;
    ISSUE_ALL_HOMED.store(1, Ordering::SeqCst);
    ISSUE_PLAN_EXECUTE_RC.store(5, Ordering::SeqCst);
    let mut c = issue_cmd(509);
    c.str1 = cmd.as_ptr() as *const c_char;
    assert_eq!(issue_run(&mut f, &c), -1);
    let log = issue_log_take();
    let names: Vec<&str> = log.iter().map(|s| s.split(' ').next().unwrap()).collect();
    assert!(names.contains(&"task_rust_emc_task_abort"), "{log:?}");
    assert!(names.contains(&"task_rust_emc_io_abort"), "{log:?}");
    assert!(names.contains(&"task_rust_emc_abort_cleanup"), "{log:?}");
    assert_eq!(ISSUE_MDI_ABORT_CALLS.load(Ordering::SeqCst), 1);

    // PLAN_RUN
    issue_reset();
    let mut f = IssueFixture::new();
    f.task_mode = 2;
    f.task_file[0] = b'/';
    ISSUE_ALL_HOMED.store(1, Ordering::SeqCst);
    let mut c = issue_cmd(507);
    c.line = 42;
    assert_eq!(issue_run(&mut f, &c), 0);
    assert_eq!(f.program_start_line, 42);
    assert_eq!(f.task_interp_state, 2);
    assert_eq!(f.task_paused, 0);
    assert!(issue_log_take().iter().any(|s| s.starts_with("task_rust_emc_plan_open")), "plan open");

    // PLAN_PAUSE / RESUME
    issue_reset();
    let mut f = IssueFixture::new();
    f.task_interp_state = 1;
    let c = issue_cmd(510); // PAUSE
    assert_eq!(issue_run(&mut f, &c), 0);
    assert_eq!(f.interp_resume_state, 1);
    assert_eq!(f.task_interp_state, 3);
    assert_eq!(f.task_paused, 1);
    let log = issue_log_take();
    assert!(log[0].starts_with("task_rust_emc_traj_pause"), "pause");
    f.interp_resume_state = 2;
    let c = issue_cmd(512); // RESUME
    assert_eq!(issue_run(&mut f, &c), 0);
    assert_eq!(f.task_interp_state, 2);
    assert_eq!(f.task_paused, 0);
    assert!(issue_log_take()[0].starts_with("task_rust_emc_traj_resume"), "resume");
}

#[test]
fn issue_plan_close_open_and_plugin() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    issue_reset();
    let mut f = IssueFixture::new();
    ISSUE_PLAN_CLOSE_RC.store(5, Ordering::SeqCst);
    let c = issue_cmd(514);
    assert_eq!(issue_run(&mut f, &c), -1);
    assert!(issue_log_take().iter().any(|s| s.contains("operator_error_kind nums=[1.000000]")));

    issue_reset();
    let mut f = IssueFixture::new();
    ISSUE_PLAN_OPEN_RC.store(5, Ordering::SeqCst);
    let mut c = issue_cmd(506);
    let file = b"/tmp/x.ngc\0";
    c.str1 = file.as_ptr() as *const c_char;
    assert_eq!(issue_run(&mut f, &c), -1);
    let log = issue_log_take();
    assert!(log.iter().any(|s| s.contains("operator_error_kind nums=[2.000000] strs=[\"/tmp/x.ngc\"]")), "{log:?}");

    issue_reset();
    let mut f = IssueFixture::new();
    ISSUE_PLAN_OPEN_RC.store(0, Ordering::SeqCst);
    let mut c = issue_cmd(506);
    c.str1 = file.as_ptr() as *const c_char;
    assert_eq!(issue_run(&mut f, &c), 0);
    assert_eq!(&f.task_file[..10], b"/tmp/x.ngc");
    let log = issue_log_take();
    assert!(log.iter().any(|s| s.starts_with("task_rust_emc_plan_open")), "{log:?}");

    issue_reset();
    let mut f = IssueFixture::new();
    let mut c = issue_cmd(1112); // EXEC_PLUGIN_CALL
    c.cmd_ptr = 0x55 as *mut std::ffi::c_void;
    assert_eq!(issue_run(&mut f, &c), 0);
    let log = issue_log_take();
    assert!(log[0].starts_with("task_rust_emc_plugin_call"), "{log:?}");
}


// ---------------------------------------------------------------------------
// P2-04 F: interpreter/plan adapter functions (emctask.cc)
// ---------------------------------------------------------------------------

struct InterpFixture {
    plan_wait: i32,
    taskplanopen: i32,
    task_motion_line: i32,
    task_current_line: i32,
    task_read_line: i32,
    task_file: [u8; 255],
    motion_inpos: bool,
}

impl InterpFixture {
    fn new() -> InterpFixture {
        InterpFixture {
            plan_wait: 0,
            taskplanopen: 0,
            task_motion_line: 5,
            task_current_line: 6,
            task_read_line: 7,
            task_file: [0; 255],
            motion_inpos: true,
        }
    }
    fn env(&mut self) -> InterpEnv {
        InterpEnv {
            plan_wait: &mut self.plan_wait,
            taskplanopen: &mut self.taskplanopen,
            task_motion_line: &mut self.task_motion_line,
            task_current_line: &mut self.task_current_line,
            task_read_line: &mut self.task_read_line,
            task_file: self.task_file.as_mut_ptr() as *mut c_char,
            motion_inpos: &mut self.motion_inpos,
            print_interp_error: cb_interp_print_error,
        }
    }
}

fn take_print_errors() -> Vec<i32> {
    let mut g = ISSUE_PRINT_ERRORS.lock().unwrap();
    let v = g.clone();
    g.clear();
    v
}

#[test]
fn interp_wait_flags_and_canon_switches() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    issue_reset();
    let mut f = InterpFixture::new();
    let mut env = f.env();
    assert_eq!(unsafe { rust_task_plan_set_wait(&mut env) }, 0);
    assert_eq!(f.plan_wait, 1);
    assert_eq!(unsafe { rust_task_plan_is_wait(&mut env) }, 1);
    assert_eq!(unsafe { rust_task_plan_clear_wait(&mut env) }, 0);
    assert_eq!(f.plan_wait, 0);
    assert_eq!(unsafe { rust_task_plan_set_optional_stop(&mut env, 1) }, 0);
    assert_eq!(unsafe { rust_task_plan_set_block_delete(&mut env, 0) }, 0);
    let log = issue_log_take();
    assert!(log[0].contains("task_rust_canon_set_optional_stop nums=[1.000000]"), "{log:?}");
    assert!(log[1].contains("task_rust_canon_set_block_delete nums=[0.000000]"), "{log:?}");
}

#[test]
fn interp_plan_open_close_and_reset() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    issue_reset();
    let mut f = InterpFixture::new();
    let file = b"/tmp/x.ngc\0";
    let mut env = f.env();
    assert_eq!(unsafe { rust_task_plan_open(&mut env, file.as_ptr() as *const c_char) }, 0);
    assert_eq!(f.task_motion_line, 0);
    assert_eq!(f.task_current_line, 0);
    assert_eq!(f.task_read_line, 0);
    assert_eq!(f.taskplanopen, 1);
    assert!(take_print_errors().is_empty());
    let log = issue_log_take();
    assert!(log[0].contains("task_rust_interp_open nums=[] strs=[\"/tmp/x.ngc\"]"), "{log:?}");

    issue_reset();
    ISSUE_INTERP_OPEN_RC.store(5, Ordering::SeqCst);
    let mut f = InterpFixture::new();
    let mut env = f.env();
    assert_eq!(unsafe { rust_task_plan_open(&mut env, file.as_ptr() as *const c_char) }, 5);
    assert_eq!(f.taskplanopen, 0);
    assert_eq!(take_print_errors(), vec![5]);

    issue_reset();
    ISSUE_INTERP_CLOSE_RC.store(5, Ordering::SeqCst);
    let mut f = InterpFixture::new();
    f.taskplanopen = 1;
    let mut env = f.env();
    assert_eq!(unsafe { rust_task_plan_close(&mut env) }, 5);
    assert_eq!(f.taskplanopen, 0);
    assert_eq!(take_print_errors(), vec![5]);

    issue_reset();
    ISSUE_INTERP_RESET_RC.store(5, Ordering::SeqCst);
    let mut f = InterpFixture::new();
    let mut env = f.env();
    assert_eq!(unsafe { rust_task_plan_reset(&mut env) }, 5);
    assert_eq!(take_print_errors(), vec![5]);
}

#[test]
fn interp_plan_read_reloads_file() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    issue_reset();
    ISSUE_INTERP_READ_RC.store(4, Ordering::SeqCst); // INTERP_FILE_NOT_OPEN
    let mut f = InterpFixture::new();
    let file = b"/tmp/a.ngc\0";
    f.task_file[..file.len()].copy_from_slice(file);
    let mut env = f.env();
    assert_eq!(unsafe { rust_task_plan_read(&mut env) }, 4);
    let log = issue_log_take();
    let names: Vec<&str> = log.iter().map(|s| s.split(' ').next().unwrap()).collect();
    assert_eq!(
        names,
        vec![
            "task_rust_interp_read",
            "task_rust_interp_open",
            "task_rust_interp_read",
        ],
        "{log:?}"
    );
    assert!(log[1].contains("strs=[\"/tmp/a.ngc\"]"), "{log:?}");
    assert_eq!(take_print_errors(), vec![4]);

    issue_reset();
    ISSUE_INTERP_READ_RC.store(4, Ordering::SeqCst);
    let mut f = InterpFixture::new();
    let mut env = f.env();
    assert_eq!(unsafe { rust_task_plan_read(&mut env) }, 4);
    let log = issue_log_take();
    assert_eq!(log.len(), 1, "{log:?}");
    assert_eq!(take_print_errors(), vec![4]);

    issue_reset();
    let mut f = InterpFixture::new();
    let mut env = f.env();
    assert_eq!(unsafe { rust_task_plan_read(&mut env) }, 0);
    assert!(take_print_errors().is_empty());
}

#[test]
fn interp_plan_execute_synch_and_finish() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    issue_reset();
    let mut f = InterpFixture::new();
    let cmd = b"G0 X1\0";
    let mut env = f.env();
    assert_eq!(
        unsafe { rust_task_plan_execute(&mut env, cmd.as_ptr() as *const c_char) },
        0
    );
    let log = issue_log_take();
    let names: Vec<&str> = log.iter().map(|s| s.split(' ').next().unwrap()).collect();
    assert_eq!(
        names,
        vec![
            "task_rust_interp_synch",
            "task_rust_interp_execute",
            "task_rust_canon_finish",
        ],
        "{log:?}"
    );

    // not in position -> no synch, still execute + finish
    issue_reset();
    let mut f = InterpFixture::new();
    f.motion_inpos = false;
    let mut env = f.env();
    assert_eq!(
        unsafe { rust_task_plan_execute(&mut env, cmd.as_ptr() as *const c_char) },
        0
    );
    let log = issue_log_take();
    let names: Vec<&str> = log.iter().map(|s| s.split(' ').next().unwrap()).collect();
    assert_eq!(
        names,
        vec!["task_rust_interp_execute", "task_rust_canon_finish"],
        "{log:?}"
    );

    // null command (AUTO): execute only, no synch/finish
    issue_reset();
    let mut f = InterpFixture::new();
    let mut env = f.env();
    assert_eq!(unsafe { rust_task_plan_execute(&mut env, ptr::null()) }, 0);
    let log = issue_log_take();
    assert_eq!(log.len(), 1, "{log:?}");
    assert!(log[0].starts_with("task_rust_interp_execute"));

    // error prints
    issue_reset();
    ISSUE_INTERP_EXECUTE_RC.store(5, Ordering::SeqCst);
    let mut f = InterpFixture::new();
    let mut env = f.env();
    assert_eq!(
        unsafe { rust_task_plan_execute(&mut env, cmd.as_ptr() as *const c_char) },
        5
    );
    assert_eq!(take_print_errors(), vec![5]);

    // line variant
    issue_reset();
    let mut f = InterpFixture::new();
    let mut env = f.env();
    assert_eq!(
        unsafe { rust_task_plan_execute_line(&mut env, cmd.as_ptr() as *const c_char, 42) },
        0
    );
    let log = issue_log_take();
    let names: Vec<&str> = log.iter().map(|s| s.split(' ').next().unwrap()).collect();
    assert_eq!(
        names,
        vec!["task_rust_interp_execute_line", "task_rust_canon_finish"],
        "{log:?}"
    );
    assert!(log[0].contains("nums=[42.000000] strs=[\"G0 X1\"]"), "{log:?}");
}

#[test]
fn interp_plan_synch_abort_and_cleanup() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    issue_reset();
    ISSUE_INTERP_SYNCH_RC.store(5, Ordering::SeqCst);
    let mut f = InterpFixture::new();
    let mut env = f.env();
    assert_eq!(unsafe { rust_task_plan_synch(&mut env) }, 5);
    let log = issue_log_take();
    let names: Vec<&str> = log.iter().map(|s| s.split(' ').next().unwrap()).collect();
    assert_eq!(
        names,
        vec!["task_rust_interp_synch", "task_rust_emc_task_abort"],
        "{log:?}"
    );

    issue_reset();
    let mut f = InterpFixture::new();
    let mut env = f.env();
    assert_eq!(unsafe { rust_task_plan_synch(&mut env) }, 0);
    assert_eq!(issue_log_take().len(), 1);

    issue_reset();
    ISSUE_INTERP_ON_ABORT_RC.store(5, Ordering::SeqCst);
    let mut f = InterpFixture::new();
    let mut env = f.env();
    let msg = b"boom\0";
    assert_eq!(
        unsafe { rust_task_abort_cleanup(&mut env, 9, msg.as_ptr() as *const c_char) },
        5
    );
    let log = issue_log_take();
    assert!(log[0].contains("task_rust_interp_on_abort nums=[9.000000] strs=[\"boom\"]"), "{log:?}");
    assert_eq!(take_print_errors(), vec![5]);
}

#[test]
fn interp_plan_line_level_command_exit() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    issue_reset();
    ISSUE_INTERP_LINE.store(12, Ordering::SeqCst);
    ISSUE_INTERP_CALL_LEVEL.store(3, Ordering::SeqCst);
    let mut f = InterpFixture::new();
    let mut env = f.env();
    assert_eq!(unsafe { rust_task_plan_line(&mut env) }, 12);
    assert_eq!(unsafe { rust_task_plan_level(&mut env) }, 3);
    let mut buf = [0u8; 255];
    assert_eq!(
        unsafe { rust_task_plan_command(&mut env, buf.as_mut_ptr() as *mut c_char) },
        0
    );
    assert_eq!(&buf[..8], b"mock-cmd");
    unsafe { rust_task_plan_exit(&mut env) };
    let log = issue_log_take();
    let names: Vec<&str> = log.iter().map(|s| s.split(' ').next().unwrap()).collect();
    assert_eq!(
        names,
        vec![
            "task_rust_interp_line",
            "task_rust_interp_call_level",
            "task_rust_interp_command",
            "task_rust_interp_exit",
        ],
        "{log:?}"
    );
}
