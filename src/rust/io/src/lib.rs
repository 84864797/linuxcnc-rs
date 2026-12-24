// SPDX-License-Identifier: GPL-2.0-only
//! IO controller state machines ported from
//! src/emc/iotask/ioControl.cc (v1) and ioControl_v2.cc (v2).
//!
//! NML channels, HAL component/pin registration, INI loading, signals and the
//! main loop skeleton stay in C++. This crate owns the pin/status state
//! machine: input sampling, tool prepare/change handshake, abort/estop
//! handshake, tool table mutations and the command dispatch switch.
//! No allocation and no Rust global state; C owns status/runtime/pin memory.
#![no_std]

use core::ffi::c_char;
use core::ptr;

const CANON_POCKETS_MAX: i32 = 1001;
const IDX_OK: i32 = 0;
const IDX_FAIL: i32 = 2;
const DB_ACTIVE: i32 = 1;
const RCS_DONE: i32 = 1;
const RCS_EXEC: i32 = 2;
const RCS_ERROR: i32 = 3;
const PROTO_V1: i32 = 1;

const SPINDLE_LOAD: i32 = 0;
const SPINDLE_UNLOAD: i32 = 1;
const TOOL_OFFSET: i32 = 2;
const ABORT_BY_TOOLCHANGER_FAULT: i32 = 101;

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
// Private event, never exported as a HAL pin or NML status code.
const TI_STORAGE_ERROR: i32 = 4096;

const ST_IDLE: i32 = 0;
const ST_PREPARING: i32 = 1;
const ST_START_CHANGE: i32 = 2;
const ST_CHANGING: i32 = 3;
const ST_WAIT_FOR_ABORT_ACK: i32 = 4;

// NML command types (src/emc/nml_intf/emc.hh)
const EMC_SET_DEBUG_TYPE: i32 = 22;
const EMC_TOOL_INIT_TYPE: i32 = 1101;
const EMC_TOOL_HALT_TYPE: i32 = 1102;
const EMC_TOOL_ABORT_TYPE: i32 = 1103;
const EMC_TOOL_PREPARE_TYPE: i32 = 1104;
const EMC_TOOL_LOAD_TYPE: i32 = 1105;
const EMC_TOOL_UNLOAD_TYPE: i32 = 1106;
const EMC_TOOL_LOAD_TOOL_TABLE_TYPE: i32 = 1107;
const EMC_TOOL_SET_OFFSET_TYPE: i32 = 1108;
const EMC_TOOL_SET_NUMBER_TYPE: i32 = 1109;
const EMC_TOOL_START_CHANGE_TYPE: i32 = 1110;
const EMC_AUX_ESTOP_ON_TYPE: i32 = 1206;
const EMC_AUX_ESTOP_OFF_TYPE: i32 = 1207;
const EMC_AUX_ESTOP_RESET_TYPE: i32 = 1208;
const EMC_COOLANT_MIST_ON_TYPE: i32 = 1404;
const EMC_COOLANT_MIST_OFF_TYPE: i32 = 1405;
const EMC_COOLANT_FLOOD_ON_TYPE: i32 = 1406;
const EMC_COOLANT_FLOOD_OFF_TYPE: i32 = 1407;
const EMC_LUBE_ON_TYPE: i32 = 1504;
const EMC_LUBE_OFF_TYPE: i32 = 1505;
const EMC_IO_INIT_TYPE: i32 = 1601;

/// Mirrors `struct CANON_TOOL_TABLE` (emctool.h).
#[repr(C)]
#[derive(Clone, Copy)]
pub struct ToolEntry {
    pub toolno: i32,
    pub pocketno: i32,
    pub offset: [f64; 9],
    pub diameter: f64,
    pub frontangle: f64,
    pub backangle: f64,
    pub orientation: i32,
}

impl ToolEntry {
    pub const fn empty() -> ToolEntry {
        ToolEntry {
            toolno: -1,
            pocketno: -1,
            offset: [0.0; 9],
            diameter: 0.0,
            frontangle: 0.0,
            backangle: 0.0,
            orientation: 0,
        }
    }
}

#[repr(C)]
pub struct IoPins {
    pub user_enable_out: *mut bool,
    pub emc_enable_in: *mut bool,
    pub user_request_enable: *mut bool,
    pub coolant_mist: *mut bool,
    pub coolant_flood: *mut bool,
    pub lube: *mut bool,
    pub lube_level: *mut bool,
    pub tool_prepare: *mut bool,
    pub tool_prep_pocket: *mut i32,
    pub tool_from_pocket: *mut i32,
    pub tool_prep_index: *mut i32,
    pub tool_prep_number: *mut i32,
    pub tool_number: *mut i32,
    pub tool_prepared: *mut bool,
    pub tool_change: *mut bool,
    pub tool_changed: *mut bool,
    pub emc_abort: *mut bool,
    pub emc_abort_ack: *mut bool,
    pub emc_reason: *mut i32,
    pub toolchanger_fault: *mut bool,
    pub toolchanger_fault_ack: *mut bool,
    pub toolchanger_reason: *mut i32,
    pub start_change: *mut bool,
    pub start_change_ack: *mut bool,
    pub toolchanger_faulted: *mut bool,
    pub toolchanger_clear_fault: *mut bool,
    pub state: *mut i32,
}

#[repr(C)]
pub struct IoStatus {
    pub status: i32,
    pub command_type: i32,
    pub echo_serial_number: i32,
    pub heartbeat: i32,
    pub reason: i32,
    pub fault: i32,
    pub estop: i32,
    pub lube_on: i32,
    pub lube_level: i32,
    pub coolant_mist: i32,
    pub coolant_flood: i32,
    pub tool_in_spindle: i32,
    pub pocket_prepped: i32,
    pub tool_from_pocket: i32,
}

#[repr(C)]
pub struct IoRuntime {
    pub proto: i32,
    pub random: i32,
    pub support_start_change: i32,
    pub tool_nml: i32,
    pub toolchanger_reason: i32,
    pub db_mode: i32,
    pub ttcomments: *mut *mut c_char,
    pub tool_table_file: *mut c_char,
    pub emc_debug: *mut i32,
}

#[repr(C)]
pub struct IoCommand {
    pub cmd_type: i32,
    pub reason: i32,
    pub tool: i32,
    pub pocket: i32,
    pub toolno: i32,
    pub offset: [f64; 9],
    pub diameter: f64,
    pub frontangle: f64,
    pub backangle: f64,
    pub orientation: i32,
    pub file: *const c_char,
    pub debug: i32,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct IoAction {
    pub status: i32,
    pub serial_delta: i32,
}

#[repr(C)]
pub struct IoActions {
    pub count: i32,
    pub actions: [IoAction; 4],
}

extern "C" {
    fn io_bridge_tooldata_get(out: *mut ToolEntry, idx: i32) -> i32;
    fn io_bridge_tooldata_put(inp: *const ToolEntry, idx: i32) -> i32;
    fn io_bridge_tooldata_entry_init(out: *mut ToolEntry);
    fn io_bridge_tooldata_load(f: *const c_char, c: *mut *mut c_char) -> i32;
    fn io_bridge_tooldata_save(f: *const c_char, c: *mut *mut c_char) -> i32;
    fn io_bridge_tooldata_db_notify(
        notify: i32,
        toolno: i32,
        pocket: i32,
        t: *const ToolEntry,
    ) -> i32;
    fn io_bridge_tooldata_last_index_get() -> i32;
    fn io_bridge_tooldata_find_index_for_tool(toolno: i32) -> i32;
}

unsafe fn rd_bit(p: *mut bool) -> bool {
    if p.is_null() {
        false
    } else {
        ptr::read_volatile(p)
    }
}

unsafe fn wr_bit(p: *mut bool, v: bool) {
    if !p.is_null() {
        ptr::write_volatile(p, v);
    }
}

unsafe fn rd_i32(p: *mut i32) -> i32 {
    if p.is_null() {
        0
    } else {
        ptr::read_volatile(p)
    }
}

unsafe fn wr_i32(p: *mut i32, v: i32) {
    if !p.is_null() {
        ptr::write_volatile(p, v);
    }
}

unsafe fn hal_init_pins(pins: *mut IoPins, rt: *const IoRuntime) {
    if pins.is_null() {
        return;
    }
    let p = &mut *pins;
    wr_bit(p.user_enable_out, false);
    wr_bit(p.user_request_enable, false);
    wr_bit(p.coolant_mist, false);
    wr_bit(p.coolant_flood, false);
    wr_bit(p.lube, false);
    wr_bit(p.tool_prepare, false);
    wr_i32(p.tool_prep_number, 0);
    wr_i32(p.tool_prep_pocket, 0);
    wr_i32(p.tool_from_pocket, 0);
    wr_i32(p.tool_prep_index, 0);
    wr_bit(p.tool_change, false);
    if !rt.is_null() && (*rt).proto > PROTO_V1 {
        wr_i32(p.state, ST_IDLE);
        wr_bit(p.emc_abort, false);
        wr_i32(p.emc_reason, 0);
        wr_bit(p.toolchanger_fault_ack, false);
        wr_bit(p.toolchanger_faulted, false);
        wr_bit(p.start_change, false);
    }
}

unsafe fn load_tool(idx: i32, status: *mut IoStatus, rt: *mut IoRuntime) {
    if status.is_null() || rt.is_null() {
        return;
    }
    if idx < 0 || idx >= CANON_POCKETS_MAX {
        (*status).status = RCS_ERROR;
        return;
    }
    if (*rt).random != 0 {
        let mut tzero = ToolEntry::empty();
        let mut tpocket = ToolEntry::empty();
        if io_bridge_tooldata_get(&mut tzero, 0) != IDX_OK
            || io_bridge_tooldata_get(&mut tpocket, idx) != IDX_OK
        {
            (*status).status = RCS_ERROR;
            return;
        }
        if io_bridge_tooldata_db_notify(SPINDLE_UNLOAD, tzero.toolno, idx, &tzero) != 0 {
            (*status).status = RCS_ERROR;
        }
        tzero.pocketno = tpocket.pocketno;
        if io_bridge_tooldata_put(&tzero, idx) == IDX_FAIL {
            (*status).status = RCS_ERROR;
            return;
        }
        if io_bridge_tooldata_db_notify(SPINDLE_LOAD, tpocket.toolno, 0, &tpocket) != 0 {
            (*status).status = RCS_ERROR;
        }
        tpocket.pocketno = 0;
        if io_bridge_tooldata_put(&tpocket, 0) == IDX_FAIL {
            (*status).status = RCS_ERROR;
            return;
        }
        let tt = (*rt).ttcomments;
        if !tt.is_null() {
            let a = tt.add(0);
            let b = tt.add(idx as usize);
            let tmp = *a;
            *a = *b;
            *b = tmp;
        }
        if io_bridge_tooldata_save((*rt).tool_table_file, (*rt).ttcomments) != 0 {
            (*status).status = RCS_ERROR;
        }
    } else if idx == 0 {
        let mut tdata = ToolEntry::empty();
        io_bridge_tooldata_entry_init(&mut tdata);
        tdata.toolno = 0;
        tdata.pocketno = 0;
        if io_bridge_tooldata_put(&tdata, 0) == IDX_FAIL {
            (*status).status = RCS_ERROR;
            return;
        }
        if io_bridge_tooldata_db_notify(SPINDLE_UNLOAD, 0, 0, &tdata) != 0 {
            (*status).status = RCS_ERROR;
        }
    } else {
        let mut tdata = ToolEntry::empty();
        if io_bridge_tooldata_get(&mut tdata, idx) != IDX_OK {
            (*status).status = RCS_ERROR;
            return;
        }
        if io_bridge_tooldata_put(&tdata, 0) == IDX_FAIL {
            (*status).status = RCS_ERROR;
            return;
        }
        let mut temp = ToolEntry::empty();
        if io_bridge_tooldata_get(&mut temp, 0) != IDX_OK {
            (*status).status = RCS_ERROR;
            return;
        }
        if io_bridge_tooldata_db_notify(SPINDLE_LOAD, temp.toolno, 0, &temp) != 0 {
            (*status).status = RCS_ERROR;
        }
    }
}

unsafe fn reload_tool_number(toolno: i32, status: *mut IoStatus, rt: *mut IoRuntime) {
    if rt.is_null() || (*rt).random != 0 {
        return;
    }
    let last = io_bridge_tooldata_last_index_get().min(CANON_POCKETS_MAX - 1);
    let mut idx = 1;
    while idx <= last {
        let mut tdata = ToolEntry::empty();
        if io_bridge_tooldata_get(&mut tdata, idx) != IDX_OK {
            return;
        }
        if tdata.toolno == toolno {
            load_tool(idx, status, rt);
            break;
        }
        idx += 1;
    }
}

unsafe fn v1_prepare(p: &IoPins, status: *mut IoStatus, rt: *mut IoRuntime, cmd: &IoCommand, tool_status: i32) {
    let toolno = cmd.tool;
    let mut idx = io_bridge_tooldata_find_index_for_tool(toolno);
    if (*rt).tool_nml != 0 && (*rt).random == 0 && toolno == 0 {
        idx = 0;
    }
    if idx == -1 {
        (*status).pocket_prepped = -1;
    } else {
        let mut tdata = ToolEntry::empty();
        if io_bridge_tooldata_get(&mut tdata, idx) != IDX_OK {
            (*status).status = RCS_ERROR;
            return;
        }
        wr_i32(p.tool_prep_index, idx);
        if (*rt).random != 0 {
            wr_i32(p.tool_prep_number, tdata.toolno);
            if idx == 0 {
                (*status).pocket_prepped = 0;
                wr_i32(p.tool_prep_pocket, 0);
                return;
            }
            wr_i32(p.tool_prep_pocket, tdata.pocketno);
        } else if idx == 0 {
            (*status).pocket_prepped = 0;
            wr_i32(p.tool_prep_number, 0);
            wr_i32(p.tool_prep_pocket, 0);
        } else {
            wr_i32(p.tool_prep_number, tdata.toolno);
            wr_i32(p.tool_prep_pocket, tdata.pocketno);
        }
    }
    wr_bit(p.tool_prepare, true);
    if tool_status != 10 {
        (*status).status = RCS_EXEC;
    }
}

unsafe fn v2_prepare(p: &IoPins, status: *mut IoStatus, rt: *mut IoRuntime, cmd: &IoCommand, input_status: i32) {
    let toolno = cmd.tool;
    let mut idx = io_bridge_tooldata_find_index_for_tool(toolno);
    if (*rt).tool_nml != 0 && (*rt).random == 0 && toolno == 0 {
        idx = 0;
    }
    if (*rt).random != 0 && idx == 0 {
        return;
    }
    wr_i32(p.tool_prep_index, idx);
    if idx == -1 {
        (*status).pocket_prepped = 0;
    } else {
        let mut tdata = ToolEntry::empty();
        if io_bridge_tooldata_get(&mut tdata, idx) != IDX_OK {
            (*status).status = RCS_ERROR;
            return;
        }
        let pocket = if (*rt).random != 0 { idx } else { tdata.pocketno };
        wr_i32(p.tool_prep_pocket, pocket);
        if (*rt).random == 0 && idx == 0 {
            wr_i32(p.tool_prep_number, 0);
            wr_i32(p.tool_prep_pocket, 0);
        } else {
            wr_i32(p.tool_prep_number, tdata.toolno);
        }
        wr_bit(p.tool_prepare, true);
        wr_i32(p.state, ST_PREPARING);
        if input_status & TI_PREPARE_COMPLETE == 0 {
            (*status).status = RCS_EXEC;
        }
    }
}

unsafe fn do_prepare(p: &IoPins, status: *mut IoStatus, rt: *mut IoRuntime, cmd: &IoCommand, input_status: i32) {
    if (*rt).proto == PROTO_V1 {
        v1_prepare(p, status, rt, cmd, input_status);
    } else {
        v2_prepare(p, status, rt, cmd, input_status);
    }
}

unsafe fn v1_load(p: &IoPins, status: *mut IoStatus, rt: *mut IoRuntime, tool_status: i32) {
    if (*rt).random != 0 && (*status).pocket_prepped == 0 {
        return;
    }
    let mut tdata = ToolEntry::empty();
    if (*status).pocket_prepped < 0 { return; }
    if io_bridge_tooldata_get(&mut tdata, (*status).pocket_prepped) != IDX_OK {
        (*status).status = RCS_ERROR;
        return;
    }
    if (*rt).random == 0
        && (*status).pocket_prepped > 0
        && (*status).tool_in_spindle == tdata.toolno
    {
        return;
    }
    if (*status).pocket_prepped != -1 {
        wr_bit(p.tool_change, true);
        if tool_status != 11 {
            (*status).status = RCS_EXEC;
        }
    }
}

unsafe fn v2_load(p: &IoPins, status: *mut IoStatus, rt: *mut IoRuntime, input_status: i32) {
    if (*rt).random != 0 && (*status).pocket_prepped == 0 {
        return;
    }
    let mut tdata = ToolEntry::empty();
    if (*status).pocket_prepped < 0 { return; }
    if io_bridge_tooldata_get(&mut tdata, (*status).pocket_prepped) != IDX_OK {
        (*status).status = RCS_ERROR;
        return;
    }
    if (*rt).random == 0
        && (*status).pocket_prepped > 0
        && (*status).tool_in_spindle == tdata.toolno
    {
        return;
    }
    if (*status).pocket_prepped != -1 {
        wr_bit(p.tool_change, true);
        wr_i32(p.state, ST_CHANGING);
        if input_status & TI_CHANGE_COMPLETE == 0 {
            (*status).status = RCS_EXEC;
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn rust_io_initial_tooldata(rt: *mut IoRuntime) -> i32 {
    if rt.is_null() {
        return -1;
    }
    if (*rt).random != 0 {
        return 0;
    }
    if !(*rt).ttcomments.is_null() {
        let p = *(*rt).ttcomments.add(0);
        if !p.is_null() {
            *p = 0;
        }
    }
    let mut tdata = ToolEntry::empty();
    io_bridge_tooldata_entry_init(&mut tdata);
    tdata.pocketno = 0;
    tdata.toolno = -1;
    if io_bridge_tooldata_put(&tdata, 0) != IDX_OK {
        /* UNEXPECTED_MSG in the original */
    }
    0
}

#[no_mangle]
pub unsafe extern "C" fn rust_io_init_state(
    pins: *const IoPins,
    status: *mut IoStatus,
    rt: *const IoRuntime,
) -> i32 {
    if status.is_null() || rt.is_null() {
        return -1;
    }
    (*status).estop = 1;
    (*status).pocket_prepped = -1;
    if (*rt).random != 0 {
        let mut tdata = ToolEntry::empty();
        if io_bridge_tooldata_get(&mut tdata, 0) != IDX_OK {
            return -1;
        }
        (*status).tool_in_spindle = tdata.toolno;
    } else {
        (*status).tool_in_spindle = 0;
    }
    (*status).coolant_mist = 0;
    (*status).coolant_flood = 0;
    (*status).lube_on = 0;
    (*status).lube_level = 1;
    if (*rt).proto == PROTO_V1 && !pins.is_null() {
        wr_i32((*pins).tool_number, (*status).tool_in_spindle);
    }
    0
}

#[no_mangle]
pub unsafe extern "C" fn rust_io_hal_init_pins(
    pins: *const IoPins,
    rt: *const IoRuntime,
) {
    hal_init_pins(pins as *mut IoPins, rt);
}

#[no_mangle]
pub unsafe extern "C" fn rust_io_read_hal_inputs(
    pins: *const IoPins,
    status: *mut IoStatus,
    rt: *mut IoRuntime,
) -> i32 {
    if pins.is_null() || status.is_null() || rt.is_null() {
        return 0;
    }
    let p = &*pins;
    let mut ret = 0i32;

    let old = (*status).estop;
    (*status).estop = if rd_bit(p.emc_enable_in) { 0 } else { 1 };
    if old != (*status).estop {
        ret |= TI_ESTOP_CHANGED;
    }

    let old = (*status).lube_level;
    (*status).lube_level = if rd_bit(p.lube_level) { 1 } else { 0 };
    if old != (*status).lube_level {
        ret |= TI_LUBELEVEL_CHANGED;
    }

    if (*rt).proto > PROTO_V1 {
        if rd_bit(p.toolchanger_fault) {
            (*rt).toolchanger_reason = rd_i32(p.toolchanger_reason);
            wr_bit(p.toolchanger_fault_ack, true);
            wr_bit(p.toolchanger_faulted, true);
            ret |= TI_TC_FAULT;
        } else {
            wr_bit(p.toolchanger_fault_ack, false);
        }
        if rd_bit(p.toolchanger_clear_fault) {
            wr_bit(p.toolchanger_faulted, false);
            (*rt).toolchanger_reason = 0;
            ret &= !TI_TC_FAULT;
        }
        if rd_bit(p.emc_abort) {
            if rd_bit(p.emc_abort_ack) {
                wr_bit(p.emc_abort, false);
                wr_i32(p.state, ST_IDLE);
                ret |= TI_EMC_ABORT_ACKED;
            } else {
                ret |= TI_EMC_ABORT_SIGNALED;
            }
        }
        if rd_bit(p.start_change) {
            if rd_bit(p.start_change_ack) {
                wr_bit(p.start_change, false);
                ret |= TI_START_CHANGE_ACKED;
            } else {
                ret |= TI_START_CHANGE;
            }
        }
        (*status).fault = if rd_bit(p.toolchanger_faulted) { 1 } else { 0 };
        (*status).reason = (*rt).toolchanger_reason;
    }
    ret
}

#[no_mangle]
pub unsafe extern "C" fn rust_io_read_tool_inputs(
    pins: *const IoPins,
    status: *mut IoStatus,
    rt: *mut IoRuntime,
) -> i32 {
    if pins.is_null() || status.is_null() || rt.is_null() {
        return 0;
    }
    let p = &*pins;
    if (*rt).proto == PROTO_V1 {
        // v1 read_tool_inputs(): returns 10 / 11 / 0 / -1.
        if rd_bit(p.tool_prepare) && rd_bit(p.tool_prepared) {
            (*status).pocket_prepped = rd_i32(p.tool_prep_index);
            wr_bit(p.tool_prepare, false);
            (*status).status = RCS_DONE;
            return 10;
        }
        if rd_bit(p.tool_change) && rd_bit(p.tool_changed) {
            if (*rt).random == 0 && (*status).pocket_prepped == 0 {
                (*status).tool_in_spindle = 0;
                (*status).tool_from_pocket = 0;
                wr_i32(p.tool_from_pocket, 0);
            } else {
                let mut tdata = ToolEntry::empty();
                if io_bridge_tooldata_get(&mut tdata, (*status).pocket_prepped) != IDX_OK {
                    (*status).status = RCS_ERROR;
                    wr_bit(p.tool_change, false);
                    return -1;
                }
                (*status).tool_in_spindle = tdata.toolno;
                (*status).tool_from_pocket = tdata.pocketno;
                wr_i32(p.tool_from_pocket, tdata.pocketno);
            }
            if (*status).tool_in_spindle == 0 {
                (*status).tool_from_pocket = 0;
                wr_i32(p.tool_from_pocket, 0);
            }
            wr_i32(p.tool_number, (*status).tool_in_spindle);
            (*status).status = RCS_DONE;
            load_tool((*status).pocket_prepped, status, rt);
            (*status).pocket_prepped = -1;
            wr_i32(p.tool_prep_number, 0);
            wr_i32(p.tool_prep_pocket, 0);
            wr_i32(p.tool_prep_index, 0);
            wr_bit(p.tool_change, false);
            return 11;
        }
        return 0;
    }

    // v2 read_inputs() tool part.
    let mut ret = 0i32;
    if rd_bit(p.tool_prepare) {
        if rd_bit(p.tool_prepared) {
            (*status).pocket_prepped = rd_i32(p.tool_prep_index);
            wr_bit(p.tool_prepare, false);
            wr_i32(p.state, ST_IDLE);
            ret |= TI_PREPARE_COMPLETE;
        } else {
            wr_i32(p.state, ST_PREPARING);
            ret |= TI_PREPARING;
        }
    }
    if rd_bit(p.tool_change) {
        if rd_bit(p.toolchanger_faulted) {
            (*rt).toolchanger_reason = rd_i32(p.toolchanger_reason);
            wr_i32(p.emc_reason, ABORT_BY_TOOLCHANGER_FAULT);
            wr_bit(p.emc_abort, true);
            ret |= TI_TC_ABORT | TI_CHANGING;
            wr_bit(p.tool_change, false);
            wr_i32(p.state, ST_WAIT_FOR_ABORT_ACK);
            return ret; // Fault takes precedence over a simultaneous ACK.
        }
        if rd_bit(p.tool_changed) {
            if (*rt).random == 0 && (*status).pocket_prepped == 0 {
                (*status).tool_in_spindle = 0;
            } else {
                let mut tdata = ToolEntry::empty();
                if io_bridge_tooldata_get(&mut tdata, (*status).pocket_prepped) != IDX_OK {
                    (*status).status = RCS_ERROR;
                    wr_bit(p.tool_change, false);
                    return -1;
                }
                (*status).tool_in_spindle = tdata.toolno;
            }
            wr_i32(p.tool_number, (*status).tool_in_spindle);
            load_tool((*status).pocket_prepped, status, rt);
            (*status).pocket_prepped = -1;
            wr_i32(p.tool_prep_number, 0);
            wr_i32(p.tool_prep_pocket, 0);
            wr_i32(p.tool_prep_index, 0);
            wr_bit(p.tool_change, false);
            wr_i32(p.state, ST_IDLE);
            ret |= if (*status).status == RCS_ERROR { TI_STORAGE_ERROR } else { TI_CHANGE_COMPLETE };
        } else {
            ret |= TI_CHANGING;
        }
    }
    ret
}

#[no_mangle]
pub unsafe extern "C" fn rust_io_handle_command(
    pins: *const IoPins,
    status: *mut IoStatus,
    rt: *mut IoRuntime,
    cmd: *const IoCommand,
    input_status: i32,
) -> i32 {
    if pins.is_null() || status.is_null() || rt.is_null() || cmd.is_null() {
        return 1;
    }
    let p = &*pins;
    let c = &*cmd;
    (*status).status = RCS_DONE;
    match c.cmd_type {
        EMC_IO_INIT_TYPE => {
            hal_init_pins(pins as *mut IoPins, rt);
        }
        EMC_TOOL_INIT_TYPE => {
            if io_bridge_tooldata_load((*rt).tool_table_file, (*rt).ttcomments) != 0 {
                (*status).status = RCS_ERROR;
            } else {
                reload_tool_number((*status).tool_in_spindle, status, rt);
            }
        }
        EMC_TOOL_HALT_TYPE => {}
        EMC_TOOL_ABORT_TYPE => {
            (*status).coolant_mist = 0;
            (*status).coolant_flood = 0;
            wr_bit(p.coolant_mist, false);
            wr_bit(p.coolant_flood, false);
            if (*rt).proto > PROTO_V1 {
                wr_i32(p.emc_reason, c.reason);
                wr_bit(p.emc_abort, true);
            }
            wr_bit(p.tool_change, false);
            wr_bit(p.tool_prepare, false);
            wr_bit(p.start_change, false);
            if (*rt).proto > PROTO_V1 {
                wr_i32(p.state, ST_WAIT_FOR_ABORT_ACK);
            }
        }
        EMC_TOOL_PREPARE_TYPE => {
            do_prepare(p, status, rt, c, input_status);
        }
        EMC_TOOL_LOAD_TYPE => {
            if (*rt).proto == PROTO_V1 {
                v1_load(p, status, rt, input_status);
            } else {
                v2_load(p, status, rt, input_status);
            }
        }
        EMC_TOOL_UNLOAD_TYPE => {
            (*status).tool_in_spindle = 0;
        }
        EMC_TOOL_LOAD_TOOL_TABLE_TYPE => {
            let mut f = c.file;
            if f.is_null() || *f == 0 {
                f = (*rt).tool_table_file;
            }
            if io_bridge_tooldata_load(f, (*rt).ttcomments) != 0 {
                (*status).status = RCS_ERROR;
            } else {
                reload_tool_number((*status).tool_in_spindle, status, rt);
            }
        }
        EMC_TOOL_SET_OFFSET_TYPE => {
            let mut tdata = ToolEntry::empty();
            if !c.offset.iter().all(|v| v.is_finite())
                || !c.diameter.is_finite() || !c.frontangle.is_finite() || !c.backangle.is_finite()
                || io_bridge_tooldata_get(&mut tdata, c.pocket) != IDX_OK
            {
                (*status).status = RCS_ERROR;
                return 0;
            }
            tdata.toolno = c.toolno;
            tdata.offset = c.offset;
            tdata.diameter = c.diameter;
            tdata.frontangle = c.frontangle;
            tdata.backangle = c.backangle;
            tdata.orientation = c.orientation;
            if io_bridge_tooldata_put(&tdata, c.pocket) == IDX_FAIL {
                (*status).status = RCS_ERROR;
                return 0;
            }
            if io_bridge_tooldata_save((*rt).tool_table_file, (*rt).ttcomments) != 0 {
                (*status).status = RCS_ERROR;
            }
            if (*rt).db_mode == DB_ACTIVE {
                let pno = if (*rt).random != 0 { c.pocket } else { tdata.pocketno };
                if io_bridge_tooldata_db_notify(TOOL_OFFSET, c.toolno, pno, &tdata) != 0 {
                    (*status).status = RCS_ERROR;
                }
            }
        }
        EMC_TOOL_SET_NUMBER_TYPE => {
            let idx = c.tool;
            let mut tdata = ToolEntry::empty();
            if io_bridge_tooldata_get(&mut tdata, idx) != IDX_OK {
                (*status).status = RCS_ERROR;
                return 0;
            }
            load_tool(idx, status, rt);
            let mut tdata = ToolEntry::empty();
            if io_bridge_tooldata_get(&mut tdata, 0) != IDX_OK {
                (*status).status = RCS_ERROR;
                return 0;
            }
            (*status).tool_in_spindle = tdata.toolno;
            wr_i32(p.tool_number, (*status).tool_in_spindle);
            if (*rt).proto == PROTO_V1 && (*status).tool_in_spindle == 0 {
                (*status).tool_from_pocket = 0;
                wr_i32(p.tool_from_pocket, 0);
            }
        }
        EMC_TOOL_START_CHANGE_TYPE => {
            if (*rt).proto > PROTO_V1 && (*rt).support_start_change != 0 {
                wr_bit(p.start_change, true);
                wr_i32(p.state, ST_START_CHANGE);
                if input_status & TI_START_CHANGE_ACKED == 0 {
                    (*status).status = RCS_EXEC;
                }
            }
        }
        EMC_COOLANT_MIST_ON_TYPE => {
            (*status).coolant_mist = 1;
            wr_bit(p.coolant_mist, true);
        }
        EMC_COOLANT_MIST_OFF_TYPE => {
            (*status).coolant_mist = 0;
            wr_bit(p.coolant_mist, false);
        }
        EMC_COOLANT_FLOOD_ON_TYPE => {
            (*status).coolant_flood = 1;
            wr_bit(p.coolant_flood, true);
        }
        EMC_COOLANT_FLOOD_OFF_TYPE => {
            (*status).coolant_flood = 0;
            wr_bit(p.coolant_flood, false);
        }
        EMC_AUX_ESTOP_ON_TYPE => {
            wr_bit(p.user_enable_out, false);
            hal_init_pins(pins as *mut IoPins, rt);
        }
        EMC_AUX_ESTOP_OFF_TYPE => {
            wr_bit(p.user_enable_out, true);
            wr_bit(p.user_request_enable, true);
        }
        EMC_AUX_ESTOP_RESET_TYPE => {}
        EMC_LUBE_ON_TYPE => {
            (*status).lube_on = 1;
            wr_bit(p.lube, true);
        }
        EMC_LUBE_OFF_TYPE => {
            (*status).lube_on = 0;
            wr_bit(p.lube, false);
        }
        EMC_SET_DEBUG_TYPE => {
            if !(*rt).emc_debug.is_null() {
                *(*rt).emc_debug = c.debug;
            }
        }
        _ => return 1,
    }
    0
}

#[no_mangle]
pub unsafe extern "C" fn rust_io_v2_actions(
    pins: *const IoPins,
    _rt: *const IoRuntime,
    input_status: i32,
    serial: i32,
    out: *mut IoActions,
) {
    if out.is_null() {
        return;
    }
    let mut n = 0usize;
    let mut push = |status: i32, delta: i32| {
        if n < 4 {
            (*out).actions[n].status = status;
            (*out).actions[n].serial_delta = delta;
            n += 1;
        }
    };
    let _ = serial;
    let faulted = if !pins.is_null() {
        rd_bit((*pins).toolchanger_faulted)
    } else {
        false
    };
    if input_status >= 0 && input_status & (TI_ESTOP_CHANGED | TI_LUBELEVEL_CHANGED) != 0 {
        push(RCS_DONE, 1);
    }
    if input_status < 0 || input_status & (TI_STORAGE_ERROR | TI_TC_ABORT) != 0 {
        push(RCS_ERROR, 0);
        (*out).count = n as i32;
        return;
    }
    if input_status & TI_PREPARING != 0 {
        push(RCS_EXEC, 0);
    }
    if input_status & (TI_START_CHANGE | TI_CHANGING) != 0 {
        push(if faulted { RCS_ERROR } else { RCS_EXEC }, 0);
    }
    if input_status
        & (TI_PREPARE_COMPLETE | TI_CHANGE_COMPLETE | TI_START_CHANGE_ACKED)
        != 0
    {
        push(if faulted { RCS_ERROR } else { RCS_DONE }, 0);
    }
    (*out).count = n as i32;
}

#[no_mangle]
pub unsafe extern "C" fn rust_io_load_tool(
    idx: i32,
    status: *mut IoStatus,
    rt: *mut IoRuntime,
) {
    load_tool(idx, status, rt);
}

#[no_mangle]
pub unsafe extern "C" fn rust_io_reload_tool_number(
    toolno: i32,
    status: *mut IoStatus,
    rt: *mut IoRuntime,
) {
    reload_tool_number(toolno, status, rt);
}
