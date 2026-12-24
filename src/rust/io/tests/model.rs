// SPDX-License-Identifier: GPL-2.0-only
//! Tests for the io state machine ported from ioControl.cc / ioControl_v2.cc.
//! The tooldata bridge is mocked; HAL pins are local variables.
use linuxcnc_io::*;
use std::ffi::CString;
use std::os::raw::c_char;
use std::ptr;
use std::sync::Mutex;

const IDX_OK: i32 = 0;
const IDX_NEW: i32 = 1;
const IDX_FAIL: i32 = 2;

const TI_PREPARING: i32 = 1;
const TI_PREPARE_COMPLETE: i32 = 2;
const TI_CHANGING: i32 = 4;
const TI_CHANGE_COMPLETE: i32 = 8;
const TI_TC_FAULT: i32 = 16;
const TI_TC_ABORT: i32 = 32;
const TI_EMC_ABORT_SIGNALED: i32 = 64;
const TI_EMC_ABORT_ACKED: i32 = 128;
const TI_ESTOP_CHANGED: i32 = 256;
const TI_LUBELEVEL_CHANGED: i32 = 512;
const TI_START_CHANGE: i32 = 1024;
const TI_START_CHANGE_ACKED: i32 = 2048;

const ST_IDLE: i32 = 0;
const ST_PREPARING: i32 = 1;
const ST_CHANGING: i32 = 3;
const ST_WAIT_FOR_ABORT_ACK: i32 = 4;

const RCS_DONE: i32 = 1;
const RCS_EXEC: i32 = 2;
const RCS_ERROR: i32 = 3;

const EMC_TOOL_INIT_TYPE: i32 = 1101;
const EMC_TOOL_ABORT_TYPE: i32 = 1103;
const EMC_TOOL_PREPARE_TYPE: i32 = 1104;
const EMC_TOOL_LOAD_TYPE: i32 = 1105;
const EMC_TOOL_LOAD_TOOL_TABLE_TYPE: i32 = 1107;
const EMC_TOOL_SET_OFFSET_TYPE: i32 = 1108;
const EMC_TOOL_SET_NUMBER_TYPE: i32 = 1109;
const EMC_COOLANT_MIST_ON_TYPE: i32 = 1404;
const EMC_COOLANT_MIST_OFF_TYPE: i32 = 1405;
const EMC_AUX_ESTOP_ON_TYPE: i32 = 1206;
const EMC_AUX_ESTOP_OFF_TYPE: i32 = 1207;
const EMC_LUBE_ON_TYPE: i32 = 1504;
const EMC_LUBE_OFF_TYPE: i32 = 1505;

struct Mock {
    entries: Vec<ToolEntry>,
    last_index: i32,
    db_notify: Vec<(i32, i32, i32)>,
    save_rc: i32,
    load_rc: i32,
    save_calls: i32,
    load_calls: i32,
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
        entries: vec![ToolEntry::empty(); 1001],
        last_index: 0,
        db_notify: Vec::new(),
        save_rc: 0,
        load_rc: 0,
        save_calls: 0,
        load_calls: 0,
    });
    MockGuard
}

#[no_mangle]
pub extern "C" fn io_bridge_tooldata_get(out: *mut ToolEntry, idx: i32) -> i32 {
    let g = MOCK.lock().unwrap();
    let m = g.as_ref().unwrap();
    if idx < 0 || idx as usize >= m.entries.len() {
        return IDX_FAIL;
    }
    unsafe {
        *out = m.entries[idx as usize];
    }
    IDX_OK
}

#[no_mangle]
pub extern "C" fn io_bridge_tooldata_put(inp: *const ToolEntry, idx: i32) -> i32 {
    let mut g = MOCK.lock().unwrap();
    let m = g.as_mut().unwrap();
    if idx < 0 || idx as usize >= m.entries.len() {
        return IDX_FAIL;
    }
    m.entries[idx as usize] = unsafe { *inp };
    if idx > m.last_index {
        m.last_index = idx;
        return IDX_NEW;
    }
    IDX_OK
}

#[no_mangle]
pub extern "C" fn io_bridge_tooldata_entry_init(out: *mut ToolEntry) {
    unsafe {
        *out = ToolEntry::empty();
    }
}

#[no_mangle]
pub extern "C" fn io_bridge_tooldata_load(_f: *const c_char, _c: *mut *mut c_char) -> i32 {
    let mut g = MOCK.lock().unwrap();
    let m = g.as_mut().unwrap();
    m.load_calls += 1;
    m.load_rc
}

#[no_mangle]
pub extern "C" fn io_bridge_tooldata_save(_f: *const c_char, _c: *mut *mut c_char) -> i32 {
    let mut g = MOCK.lock().unwrap();
    let m = g.as_mut().unwrap();
    m.save_calls += 1;
    m.save_rc
}

#[no_mangle]
pub extern "C" fn io_bridge_tooldata_db_notify(
    notify: i32,
    toolno: i32,
    pocket: i32,
    _t: *const ToolEntry,
) -> i32 {
    let mut g = MOCK.lock().unwrap();
    let m = g.as_mut().unwrap();
    m.db_notify.push((notify, toolno, pocket));
    0
}

#[no_mangle]
pub extern "C" fn io_bridge_tooldata_last_index_get() -> i32 {
    let g = MOCK.lock().unwrap();
    g.as_ref().unwrap().last_index
}

#[no_mangle]
pub extern "C" fn io_bridge_tooldata_find_index_for_tool(toolno: i32) -> i32 {
    let g = MOCK.lock().unwrap();
    let m = g.as_ref().unwrap();
    if toolno == -1 {
        return -1;
    }
    let mut found = -1;
    for idx in 0..=m.last_index {
        if idx as usize >= m.entries.len() {
            break;
        }
        if m.entries[idx as usize].toolno == toolno {
            found = idx;
            if found == 0 {
                continue;
            }
            break;
        }
    }
    found
}

#[derive(Clone)]
struct PinVals {
    user_enable_out: bool,
    emc_enable_in: bool,
    user_request_enable: bool,
    coolant_mist: bool,
    coolant_flood: bool,
    lube: bool,
    lube_level: bool,
    tool_prepare: bool,
    tool_prepared: bool,
    tool_change: bool,
    tool_changed: bool,
    emc_abort: bool,
    emc_abort_ack: bool,
    toolchanger_fault: bool,
    toolchanger_fault_ack: bool,
    start_change: bool,
    start_change_ack: bool,
    toolchanger_faulted: bool,
    toolchanger_clear_fault: bool,
    tool_prep_pocket: i32,
    tool_from_pocket: i32,
    tool_prep_index: i32,
    tool_prep_number: i32,
    tool_number: i32,
    emc_reason: i32,
    toolchanger_reason: i32,
    state: i32,
}

impl PinVals {
    fn new() -> PinVals {
        PinVals {
            user_enable_out: false,
            emc_enable_in: false,
            user_request_enable: false,
            coolant_mist: false,
            coolant_flood: false,
            lube: false,
            lube_level: false,
            tool_prepare: false,
            tool_prepared: false,
            tool_change: false,
            tool_changed: false,
            emc_abort: false,
            emc_abort_ack: false,
            toolchanger_fault: false,
            toolchanger_fault_ack: false,
            start_change: false,
            start_change_ack: false,
            toolchanger_faulted: false,
            toolchanger_clear_fault: false,
            tool_prep_pocket: 0,
            tool_from_pocket: 0,
            tool_prep_index: 0,
            tool_prep_number: 0,
            tool_number: 0,
            emc_reason: 0,
            toolchanger_reason: 0,
            state: 0,
        }
    }

    fn pins(&mut self) -> IoPins {
        IoPins {
            user_enable_out: &mut self.user_enable_out,
            emc_enable_in: &mut self.emc_enable_in,
            user_request_enable: &mut self.user_request_enable,
            coolant_mist: &mut self.coolant_mist,
            coolant_flood: &mut self.coolant_flood,
            lube: &mut self.lube,
            lube_level: &mut self.lube_level,
            tool_prepare: &mut self.tool_prepare,
            tool_prep_pocket: &mut self.tool_prep_pocket,
            tool_from_pocket: &mut self.tool_from_pocket,
            tool_prep_index: &mut self.tool_prep_index,
            tool_prep_number: &mut self.tool_prep_number,
            tool_number: &mut self.tool_number,
            tool_prepared: &mut self.tool_prepared,
            tool_change: &mut self.tool_change,
            tool_changed: &mut self.tool_changed,
            emc_abort: &mut self.emc_abort,
            emc_abort_ack: &mut self.emc_abort_ack,
            emc_reason: &mut self.emc_reason,
            toolchanger_fault: &mut self.toolchanger_fault,
            toolchanger_fault_ack: &mut self.toolchanger_fault_ack,
            toolchanger_reason: &mut self.toolchanger_reason,
            start_change: &mut self.start_change,
            start_change_ack: &mut self.start_change_ack,
            toolchanger_faulted: &mut self.toolchanger_faulted,
            toolchanger_clear_fault: &mut self.toolchanger_clear_fault,
            state: &mut self.state,
        }
    }
}

fn status_new() -> IoStatus {
    IoStatus {
        status: RCS_DONE,
        command_type: 0,
        echo_serial_number: 0,
        heartbeat: 0,
        reason: 0,
        fault: 0,
        estop: 0,
        lube_on: 0,
        lube_level: 0,
        coolant_mist: 0,
        coolant_flood: 0,
        tool_in_spindle: 0,
        pocket_prepped: -1,
        tool_from_pocket: 0,
    }
}

struct Runtime {
    rt: IoRuntime,
    file: CString,
    debug: i32,
}

impl Runtime {
    fn new(proto: i32) -> Runtime {
        Runtime {
            rt: IoRuntime {
                proto,
                random: 0,
                support_start_change: 0,
                tool_nml: 0,
                toolchanger_reason: 0,
                db_mode: 0,
                ttcomments: ptr::null_mut(),
                tool_table_file: ptr::null_mut(),
                emc_debug: ptr::null_mut(),
            },
            file: CString::new("tool.tbl").unwrap(),
            debug: 0,
        }
    }
    fn rt(&mut self) -> *mut IoRuntime {
        self.rt.tool_table_file = self.file.as_ptr() as *mut c_char;
        self.rt.emc_debug = &mut self.debug;
        &mut self.rt
    }
}

fn command(cmd_type: i32) -> IoCommand {
    IoCommand {
        cmd_type,
        reason: 0,
        tool: 0,
        pocket: 0,
        toolno: 0,
        offset: [0.0; 9],
        diameter: 0.0,
        frontangle: 0.0,
        backangle: 0.0,
        orientation: 0,
        file: ptr::null(),
        debug: 0,
    }
}

fn set_entry(idx: i32, toolno: i32, pocketno: i32) {
    let mut g = MOCK.lock().unwrap();
    let m = g.as_mut().unwrap();
    m.entries[idx as usize].toolno = toolno;
    m.entries[idx as usize].pocketno = pocketno;
    if idx > m.last_index {
        m.last_index = idx;
    }
}

fn entry(idx: i32) -> ToolEntry {
    let g = MOCK.lock().unwrap();
    g.as_ref().unwrap().entries[idx as usize]
}

fn mock<F: FnOnce(&mut Mock)>(f: F) {
    let mut g = MOCK.lock().unwrap();
    f(g.as_mut().unwrap());
}

#[test]
fn v2_read_hal_estop_lube_and_fault_handshake() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    let mut pv = PinVals::new();
    let mut st = status_new();
    st.lube_level = 1;
    let mut rt = Runtime::new(2);

    pv.emc_enable_in = false;
    pv.lube_level = false;
    let p = pv.pins();
    let m = unsafe {
        rust_io_read_hal_inputs(&p, &mut st, rt.rt())
    };
    assert_eq!(m & TI_ESTOP_CHANGED, TI_ESTOP_CHANGED);
    assert_eq!(m & TI_LUBELEVEL_CHANGED, TI_LUBELEVEL_CHANGED);
    assert_eq!(st.estop, 1);
    assert_eq!(st.lube_level, 0);

    pv.emc_enable_in = true;
    pv.lube_level = true;
    let p = pv.pins();
    let m = unsafe { rust_io_read_hal_inputs(&p, &mut st, rt.rt()) };
    assert_eq!(m & TI_ESTOP_CHANGED, TI_ESTOP_CHANGED);
    assert_eq!(m & TI_LUBELEVEL_CHANGED, TI_LUBELEVEL_CHANGED);
    assert_eq!(st.estop, 0);
    assert_eq!(st.lube_level, 1);

    // fault handshake
    pv.toolchanger_fault = true;
    pv.toolchanger_reason = 7;
    let p = pv.pins();
    let m = unsafe { rust_io_read_hal_inputs(&p, &mut st, rt.rt()) };
    assert_eq!(m, TI_TC_FAULT);
    assert!(pv.toolchanger_fault_ack);
    assert!(pv.toolchanger_faulted);
    assert_eq!(rt.rt.toolchanger_reason, 7);
    assert_eq!(st.fault, 1);
    assert_eq!(st.reason, 7);

    // clear fault
    pv.toolchanger_fault = false;
    pv.toolchanger_clear_fault = true;
    let p = pv.pins();
    let m = unsafe { rust_io_read_hal_inputs(&p, &mut st, rt.rt()) };
    assert_eq!(m, 0);
    assert!(!pv.toolchanger_faulted);
    assert_eq!(rt.rt.toolchanger_reason, 0);
    assert_eq!(st.fault, 0);
    assert_eq!(st.reason, 0);

    // emc abort handshake
    pv.toolchanger_clear_fault = false;
    pv.emc_abort = true;
    pv.emc_abort_ack = false;
    let p = pv.pins();
    let m = unsafe { rust_io_read_hal_inputs(&p, &mut st, rt.rt()) };
    assert_eq!(m, TI_EMC_ABORT_SIGNALED);
    pv.emc_abort_ack = true;
    let p = pv.pins();
    let m = unsafe { rust_io_read_hal_inputs(&p, &mut st, rt.rt()) };
    assert_eq!(m, TI_EMC_ABORT_ACKED);
    assert!(!pv.emc_abort);
    assert_eq!(pv.state, ST_IDLE);

    // start-change handshake
    pv.start_change = true;
    pv.start_change_ack = false;
    let p = pv.pins();
    let m = unsafe { rust_io_read_hal_inputs(&p, &mut st, rt.rt()) };
    assert_eq!(m, TI_START_CHANGE);
    pv.start_change_ack = true;
    let p = pv.pins();
    let m = unsafe { rust_io_read_hal_inputs(&p, &mut st, rt.rt()) };
    assert_eq!(m, TI_START_CHANGE_ACKED);
    assert!(!pv.start_change);
}

#[test]
fn v2_read_tool_prepare_and_change() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    set_entry(1, 5, 1);
    let mut pv = PinVals::new();
    let mut st = status_new();
    let mut rt = Runtime::new(2);

    pv.tool_prep_index = 1;
    pv.tool_prepare = true;
    pv.tool_prepared = false;
    let p = pv.pins();
    let m = unsafe { rust_io_read_tool_inputs(&p, &mut st, rt.rt()) };
    assert_eq!(m, TI_PREPARING);
    assert_eq!(pv.state, ST_PREPARING);

    pv.tool_prepared = true;
    let p = pv.pins();
    let m = unsafe { rust_io_read_tool_inputs(&p, &mut st, rt.rt()) };
    assert_eq!(m, TI_PREPARE_COMPLETE);
    assert_eq!(st.pocket_prepped, 1);
    assert!(!pv.tool_prepare);
    assert_eq!(pv.state, ST_IDLE);

    // change in progress
    pv.tool_change = true;
    pv.tool_changed = false;
    let p = pv.pins();
    let m = unsafe { rust_io_read_tool_inputs(&p, &mut st, rt.rt()) };
    assert_eq!(m, TI_CHANGING);

    pv.tool_changed = true;
    let p = pv.pins();
    let m = unsafe { rust_io_read_tool_inputs(&p, &mut st, rt.rt()) };
    assert_eq!(m, TI_CHANGE_COMPLETE);
    assert_eq!(st.tool_in_spindle, 5);
    assert_eq!(pv.tool_number, 5);
    assert_eq!(st.pocket_prepped, -1);
    assert!(!pv.tool_change);
    assert_eq!(pv.state, ST_IDLE);
    // nonrandom load_tool: tool moved to spindle pocket, then load notify
    assert_eq!(entry(0).toolno, 5);
    let g = MOCK.lock().unwrap();
    assert_eq!(g.as_ref().unwrap().db_notify.last().unwrap().0, 0); // SPINDLE_LOAD
}

#[test]
fn v2_read_tool_change_fault_forces_abort() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    let mut pv = PinVals::new();
    let mut st = status_new();
    st.pocket_prepped = 1;
    let mut rt = Runtime::new(2);
    pv.tool_change = true;
    pv.toolchanger_faulted = true;
    pv.toolchanger_reason = 9;
    pv.tool_changed = false;
    let p = pv.pins();
    let m = unsafe { rust_io_read_tool_inputs(&p, &mut st, rt.rt()) };
    assert_eq!(m & TI_TC_ABORT, TI_TC_ABORT);
    assert_eq!(m & TI_CHANGING, TI_CHANGING);
    assert!(pv.emc_abort);
    assert_eq!(pv.emc_reason, 101);
    assert!(!pv.tool_change);
    assert_eq!(pv.state, ST_WAIT_FOR_ABORT_ACK);
    assert_eq!(rt.rt.toolchanger_reason, 9);
}

#[test]
fn v1_read_tool_inputs_returns_10_and_11() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    set_entry(1, 5, 1);
    let mut pv = PinVals::new();
    let mut st = status_new();
    let mut rt = Runtime::new(1);
    pv.tool_prep_index = 1;
    pv.tool_prepare = true;
    pv.tool_prepared = true;
    let p = pv.pins();
    let r = unsafe { rust_io_read_tool_inputs(&p, &mut st, rt.rt()) };
    assert_eq!(r, 10);
    assert_eq!(st.pocket_prepped, 1);
    assert!(!pv.tool_prepare);
    assert_eq!(st.status, RCS_DONE);

    pv.tool_change = true;
    pv.tool_changed = true;
    let p = pv.pins();
    let r = unsafe { rust_io_read_tool_inputs(&p, &mut st, rt.rt()) };
    assert_eq!(r, 11);
    assert_eq!(st.tool_in_spindle, 5);
    assert_eq!(st.tool_from_pocket, 1);
    assert_eq!(pv.tool_from_pocket, 1);
    assert_eq!(pv.tool_number, 5);
    assert_eq!(st.pocket_prepped, -1);
    assert!(!pv.tool_change);
}

#[test]
fn v2_prepare_command_flow() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    set_entry(1, 5, 1);
    let mut pv = PinVals::new();
    let mut st = status_new();
    let mut rt = Runtime::new(2);
    let mut cmd = command(EMC_TOOL_PREPARE_TYPE);
    cmd.tool = 5;
    let p = pv.pins();
    let unknown = unsafe {
        rust_io_handle_command(&p, &mut st, rt.rt(), &cmd, 0)
    };
    assert_eq!(unknown, 0);
    assert_eq!(pv.tool_prep_index, 1);
    assert_eq!(pv.tool_prep_number, 5);
    assert_eq!(pv.tool_prep_pocket, 1);
    assert!(pv.tool_prepare);
    assert_eq!(pv.state, ST_PREPARING);
    assert_eq!(st.status, RCS_EXEC);

    // if PREPARE_COMPLETE is in the input mask, the message is not delayed
    let mut st2 = status_new();
    let mut cmd2 = command(EMC_TOOL_PREPARE_TYPE);
    cmd2.tool = 5;
    let p = pv.pins();
    unsafe {
        rust_io_handle_command(&p, &mut st2, rt.rt(), &cmd2, TI_PREPARE_COMPLETE);
    }
    assert_eq!(st2.status, RCS_DONE);

    // tool not found: pocketPrepped=0, no prepare pin, no EXEC status
    let mut pv3 = PinVals::new();
    let mut st3 = status_new();
    st3.pocket_prepped = 99;
    let p3 = pv3.pins();
    let mut cmd3 = command(EMC_TOOL_PREPARE_TYPE);
    cmd3.tool = 77;
    unsafe {
        rust_io_handle_command(&p3, &mut st3, rt.rt(), &cmd3, 0);
    }
    assert_eq!(st3.pocket_prepped, 0);
    assert!(!pv3.tool_prepare);
    assert_eq!(st3.status, RCS_DONE);
}

#[test]
fn v2_load_command_sets_change_pin_or_skips() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    set_entry(1, 5, 1);
    let mut pv = PinVals::new();
    let mut st = status_new();
    st.pocket_prepped = 1;
    let mut rt = Runtime::new(2);
    let cmd = command(EMC_TOOL_LOAD_TYPE);
    let p = pv.pins();
    unsafe {
        rust_io_handle_command(&p, &mut st, rt.rt(), &cmd, 0);
    }
    assert!(pv.tool_change);
    assert_eq!(pv.state, ST_CHANGING);
    assert_eq!(st.status, RCS_EXEC);

    let mut pv2 = PinVals::new();
    let mut st2 = status_new();
    st2.pocket_prepped = 1;
    let p2 = pv2.pins();
    unsafe {
        rust_io_handle_command(&p2, &mut st2, rt.rt(), &cmd, TI_CHANGE_COMPLETE);
    }
    assert!(pv2.tool_change);
    assert_eq!(st2.status, RCS_DONE);

    // random toolchanger: spindle pocket cannot be loaded
    rt.rt.random = 1;
    let mut pv3 = PinVals::new();
    let mut st3 = status_new();
    st3.pocket_prepped = 0;
    let p3 = pv3.pins();
    unsafe {
        rust_io_handle_command(&p3, &mut st3, rt.rt(), &cmd, 0);
    }
    assert!(!pv3.tool_change);
}

#[test]
fn v2_abort_coolant_and_estop_commands() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    let mut pv = PinVals::new();
    let mut st = status_new();
    let mut rt = Runtime::new(2);
    pv.coolant_mist = true;
    pv.coolant_flood = true;
    pv.tool_change = true;
    pv.tool_prepare = true;
    pv.start_change = true;
    st.coolant_mist = 1;
    st.coolant_flood = 1;
    let mut cmd = command(EMC_TOOL_ABORT_TYPE);
    cmd.reason = 8;
    let p = pv.pins();
    unsafe {
        rust_io_handle_command(&p, &mut st, rt.rt(), &cmd, 0);
    }
    assert_eq!(st.coolant_mist, 0);
    assert_eq!(st.coolant_flood, 0);
    assert!(!pv.coolant_mist);
    assert!(!pv.coolant_flood);
    assert!(!pv.tool_change);
    assert!(!pv.tool_prepare);
    assert!(!pv.start_change);
    assert!(pv.emc_abort);
    assert_eq!(pv.emc_reason, 8);
    assert_eq!(pv.state, ST_WAIT_FOR_ABORT_ACK);

    let cmd_c = command(EMC_COOLANT_MIST_ON_TYPE);
    let p = pv.pins();
    unsafe {
        rust_io_handle_command(&p, &mut st, rt.rt(), &cmd_c, 0);
    }
    assert_eq!(st.coolant_mist, 1);
    assert!(pv.coolant_mist);
    let cmd_c = command(EMC_COOLANT_MIST_OFF_TYPE);
    let p = pv.pins();
    unsafe {
        rust_io_handle_command(&p, &mut st, rt.rt(), &cmd_c, 0);
    }
    assert!(!pv.coolant_mist);

    // estop on resets all pins and clears user-enable-out
    pv.user_enable_out = true;
    pv.tool_prepare = true;
    let cmd_e = command(EMC_AUX_ESTOP_ON_TYPE);
    let p = pv.pins();
    unsafe {
        rust_io_handle_command(&p, &mut st, rt.rt(), &cmd_e, 0);
    }
    assert!(!pv.user_enable_out);
    assert!(!pv.tool_prepare);
    assert_eq!(pv.state, ST_IDLE);
    // estop off enables and pulses user-request-enable
    let cmd_e = command(EMC_AUX_ESTOP_OFF_TYPE);
    let p = pv.pins();
    unsafe {
        rust_io_handle_command(&p, &mut st, rt.rt(), &cmd_e, 0);
    }
    assert!(pv.user_enable_out);
    assert!(pv.user_request_enable);

    let cmd_l = command(EMC_LUBE_ON_TYPE);
    let p = pv.pins();
    unsafe {
        rust_io_handle_command(&p, &mut st, rt.rt(), &cmd_l, 0);
    }
    assert_eq!(st.lube_on, 1);
    assert!(pv.lube);
    let cmd_l = command(EMC_LUBE_OFF_TYPE);
    let p = pv.pins();
    unsafe {
        rust_io_handle_command(&p, &mut st, rt.rt(), &cmd_l, 0);
    }
    assert!(!pv.lube);
}

#[test]
fn set_offset_updates_table_saves_and_notifies() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    set_entry(3, 7, 3);
    let mut pv = PinVals::new();
    let mut st = status_new();
    let mut rt = Runtime::new(2);
    rt.rt.db_mode = 1; // DB_ACTIVE
    let mut cmd = command(EMC_TOOL_SET_OFFSET_TYPE);
    cmd.pocket = 3;
    cmd.toolno = 9;
    cmd.offset = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0];
    cmd.diameter = 1.5;
    cmd.frontangle = 10.0;
    cmd.backangle = 11.0;
    cmd.orientation = 2;
    let p = pv.pins();
    unsafe {
        rust_io_handle_command(&p, &mut st, rt.rt(), &cmd, 0);
    }
    let e = entry(3);
    assert_eq!(e.toolno, 9);
    assert_eq!(e.diameter, 1.5);
    assert_eq!(e.frontangle, 10.0);
    assert_eq!(e.backangle, 11.0);
    assert_eq!(e.orientation, 2);
    assert_eq!(e.offset, [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0]);
    assert_eq!(st.status, RCS_DONE);
    {
        let g = MOCK.lock().unwrap();
        let m = g.as_ref().unwrap();
        assert_eq!(m.save_calls, 1);
        assert_eq!(m.db_notify, vec![(2, 9, 3)]);
    }
    // save failure reported as RCS_ERROR
    mock(|m| m.save_rc = 1);
    let p = pv.pins();
    unsafe {
        rust_io_handle_command(&p, &mut st, rt.rt(), &cmd, 0);
    }
    assert_eq!(st.status, RCS_ERROR);
}

#[test]
fn set_number_moves_tool_and_updates_spindle_pin() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    set_entry(1, 5, 1);
    let mut pv = PinVals::new();
    let mut st = status_new();
    let mut rt = Runtime::new(2);
    let mut cmd = command(EMC_TOOL_SET_NUMBER_TYPE);
    cmd.tool = 1;
    let p = pv.pins();
    unsafe {
        rust_io_handle_command(&p, &mut st, rt.rt(), &cmd, 0);
    }
    assert_eq!(st.tool_in_spindle, 5);
    assert_eq!(pv.tool_number, 5);
    assert_eq!(entry(0).toolno, 5);
    // unknown command is reported
    let bad = command(999999);
    let p = pv.pins();
    let unknown = unsafe { rust_io_handle_command(&p, &mut st, rt.rt(), &bad, 0) };
    assert_eq!(unknown, 1);
}

#[test]
fn v1_prepare_command_and_random_zero() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    set_entry(1, 5, 1);
    set_entry(0, 0, 0);
    let mut pv = PinVals::new();
    let mut st = status_new();
    let mut rt = Runtime::new(1);
    let mut cmd = command(EMC_TOOL_PREPARE_TYPE);
    cmd.tool = 5;
    let p = pv.pins();
    unsafe {
        rust_io_handle_command(&p, &mut st, rt.rt(), &cmd, 0);
    }
    assert_eq!(pv.tool_prep_index, 1);
    assert_eq!(pv.tool_prep_number, 5);
    assert_eq!(pv.tool_prep_pocket, 1);
    assert!(pv.tool_prepare);
    assert_eq!(st.status, RCS_EXEC);

    let mut st2 = status_new();
    let mut pv2 = PinVals::new();
    let p2 = pv2.pins();
    unsafe {
        rust_io_handle_command(&p2, &mut st2, rt.rt(), &cmd, 10);
    }
    assert_eq!(st2.status, RCS_DONE);

    // random toolchanger: preparing pocket 0 does nothing and skips the pin
    rt.rt.random = 1;
    let mut pv3 = PinVals::new();
    let mut st3 = status_new();
    st3.pocket_prepped = 5;
    let p3 = pv3.pins();
    let mut cmd3 = command(EMC_TOOL_PREPARE_TYPE);
    cmd3.tool = 0;
    unsafe {
        rust_io_handle_command(&p3, &mut st3, rt.rt(), &cmd3, 0);
    }
    assert_eq!(st3.pocket_prepped, 0);
    assert_eq!(pv3.tool_prep_pocket, 0);
    assert!(!pv3.tool_prepare);
}

#[test]
fn v1_load_skips_loaded_tool_and_sets_change() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    set_entry(1, 5, 1);
    let mut pv = PinVals::new();
    let mut st = status_new();
    st.pocket_prepped = 1;
    st.tool_in_spindle = 5;
    let mut rt = Runtime::new(1);
    let cmd = command(EMC_TOOL_LOAD_TYPE);
    let p = pv.pins();
    unsafe {
        rust_io_handle_command(&p, &mut st, rt.rt(), &cmd, 0);
    }
    assert!(!pv.tool_change);

    st.tool_in_spindle = 0;
    let p = pv.pins();
    unsafe {
        rust_io_handle_command(&p, &mut st, rt.rt(), &cmd, 0);
    }
    assert!(pv.tool_change);
    assert_eq!(st.status, RCS_EXEC);

    let mut pv2 = PinVals::new();
    let mut st2 = status_new();
    st2.pocket_prepped = 1;
    st2.tool_in_spindle = 0;
    let p2 = pv2.pins();
    unsafe {
        rust_io_handle_command(&p2, &mut st2, rt.rt(), &cmd, 11);
    }
    assert_eq!(st2.status, RCS_DONE);
}

#[test]
fn v2_actions_order_and_status_codes() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    let mut pv = PinVals::new();
    let mut rt = Runtime::new(2);
    let p = pv.pins();
    let mut acts = IoActions { count: 9, actions: [IoAction { status: 0, serial_delta: 0 }; 4] };
    unsafe {
        rust_io_v2_actions(&p, rt.rt(), 0, 100, &mut acts);
    }
    assert_eq!(acts.count, 0);

    let bits = TI_ESTOP_CHANGED | TI_PREPARING | TI_CHANGING | TI_CHANGE_COMPLETE;
    let p = pv.pins();
    unsafe {
        rust_io_v2_actions(&p, rt.rt(), bits, 100, &mut acts);
    }
    assert_eq!(acts.count, 4);
    assert_eq!(acts.actions[0].status, RCS_DONE);
    assert_eq!(acts.actions[0].serial_delta, 1);
    assert_eq!(acts.actions[1].status, RCS_EXEC);
    assert_eq!(acts.actions[1].serial_delta, 0);
    assert_eq!(acts.actions[2].status, RCS_EXEC);
    assert_eq!(acts.actions[3].status, RCS_DONE);

    // faulted toolchanger turns the change notification into RCS_ERROR
    pv.toolchanger_faulted = true;
    let bits = TI_CHANGING | TI_START_CHANGE_ACKED;
    let p = pv.pins();
    unsafe {
        rust_io_v2_actions(&p, rt.rt(), bits, 100, &mut acts);
    }
    assert_eq!(acts.count, 2);
    assert_eq!(acts.actions[0].status, RCS_ERROR);
    assert_eq!(acts.actions[1].status, RCS_ERROR);
}

#[test]
fn init_state_and_nonrandom_initial_tooldata() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    set_entry(0, 42, 0);
    let mut pv = PinVals::new();
    pv.tool_number = 99;
    let mut st = status_new();
    st.estop = 0;
    st.lube_on = 1;
    st.lube_level = 0;
    st.coolant_mist = 1;
    st.coolant_flood = 1;
    st.pocket_prepped = 5;
    let mut rt = Runtime::new(1);
    rt.rt.random = 1;
    let p = pv.pins();
    let r = unsafe { rust_io_init_state(&p, &mut st, rt.rt()) };
    assert_eq!(r, 0);
    assert_eq!(st.estop, 1);
    assert_eq!(st.pocket_prepped, -1);
    assert_eq!(st.tool_in_spindle, 42);
    assert_eq!(st.coolant_mist, 0);
    assert_eq!(st.coolant_flood, 0);
    assert_eq!(st.lube_on, 0);
    assert_eq!(st.lube_level, 1);
    assert_eq!(pv.tool_number, 42);

    // v2 does not write tool-number at init
    let mut pv2 = PinVals::new();
    pv2.tool_number = 77;
    let mut st2 = status_new();
    let p2 = pv2.pins();
    let mut rt2 = Runtime::new(2);
    rt2.rt.random = 1;
    unsafe {
        rust_io_init_state(&p2, &mut st2, rt2.rt());
    }
    assert_eq!(pv2.tool_number, 77);

    // nonrandom initial_tooldata resets pocket 0
    set_entry(0, 42, 0);
    let mut rt3 = Runtime::new(2);
    rt3.rt.random = 0;
    unsafe {
        rust_io_initial_tooldata(rt3.rt());
    }
    let e = entry(0);
    assert_eq!(e.toolno, -1);
    assert_eq!(e.pocketno, 0);
    // random leaves it alone
    set_entry(0, 42, 0);
    let mut rt4 = Runtime::new(2);
    rt4.rt.random = 1;
    unsafe {
        rust_io_initial_tooldata(rt4.rt());
    }
    assert_eq!(entry(0).toolno, 42);
}

#[test]
fn tool_init_and_load_tool_table_commands() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    set_entry(1, 5, 1);
    let mut pv = PinVals::new();
    let mut st = status_new();
    st.tool_in_spindle = 5;
    let mut rt = Runtime::new(1);
    let mut rt2 = Runtime::new(1);
    let cmd = command(EMC_TOOL_INIT_TYPE);
    let p = pv.pins();
    unsafe {
        rust_io_handle_command(&p, &mut st, rt.rt(), &cmd, 0);
    }
    {
        let g = MOCK.lock().unwrap();
        let m = g.as_ref().unwrap();
        assert_eq!(m.load_calls, 1);
        // reload_tool_number found tool 5 at idx 1 and loaded it to pocket 0
    }
    assert_eq!(entry(0).toolno, 5);

    // LOAD_TOOL_TABLE with an empty filename falls back to tool_table_file
    let mut st2 = status_new();
    let mut pv2 = PinVals::new();
    let cmd2 = command(EMC_TOOL_LOAD_TOOL_TABLE_TYPE); // file = NULL -> empty
    let p2 = pv2.pins();
    mock(|m| m.load_rc = 1);
    unsafe {
        rust_io_handle_command(&p2, &mut st2, rt2.rt(), &cmd2, 0);
    }
    assert_eq!(st2.status, RCS_ERROR);
}

#[test]
fn simultaneous_fault_and_ack_does_not_swap_tools() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let _m = reset_mock();
    set_entry(1, 42, 1);
    let mut pv = PinVals::new();
    pv.tool_change = true;
    pv.toolchanger_faulted = true;
    pv.tool_changed = true;
    let mut st = status_new();
    st.pocket_prepped = 1;
    let mut rt = Runtime::new(2);
    let p = pv.pins();
    let events = unsafe { rust_io_read_tool_inputs(&p, &mut st, rt.rt()) };
    assert_eq!(events & TI_CHANGE_COMPLETE, 0);
    assert_ne!(events & TI_TC_ABORT, 0);
    assert_eq!(pv.state, ST_WAIT_FOR_ABORT_ACK);
    assert!(pv.emc_abort);
    assert_ne!(st.tool_in_spindle, 42);
}

#[test]
fn storage_errors_reach_both_protocols() {
    let _lock = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    for proto in [1, 2] {
        let _m = reset_mock();
        set_entry(1, 42, 1);
        let mut pv = PinVals::new();
        let mut rt = Runtime::new(proto);
        rt.rt.random = 1;
        let mut st = status_new();
        mock(|m| { m.save_rc = -1; m.load_rc = -1; });
        let p = pv.pins();
        unsafe { rust_io_handle_command(&p, &mut st, rt.rt(), &command(EMC_TOOL_INIT_TYPE), 0); }
        assert_eq!(st.status, RCS_ERROR);
        st.status = RCS_EXEC;
        st.pocket_prepped = 1;
        pv.tool_change = true;
        pv.tool_changed = true;
        let p = pv.pins();
        let events = unsafe { rust_io_read_tool_inputs(&p, &mut st, rt.rt()) };
        assert_eq!(st.status, RCS_ERROR);
        assert!(!pv.tool_change);
        if proto == 2 {
            let mut acts = IoActions { count: 0, actions: [IoAction { status: 0, serial_delta: 0 }; 4] };
            unsafe { rust_io_v2_actions(&p, rt.rt(), events, 1, &mut acts); }
            assert_eq!(acts.count, 1);
            assert_eq!(acts.actions[0].status, RCS_ERROR);
        }
    }
}
