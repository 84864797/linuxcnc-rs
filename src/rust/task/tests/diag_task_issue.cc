// SPDX-License-Identifier: GPL-2.0-only
// Differential harness for P2-04 E: baseline emcTaskIssueCommand (extracted
// verbatim) vs task_rust_fill_issue_cmd + rust_task_issue_command, sharing
// generated logging stubs for every emc* function used by the dispatcher.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdarg>
#include <string>
#include "emc.hh"
#include "emc_nml.hh"
#include "interpl.hh"
#include "task.hh"
#include "emcglb.h"
#include "rcs.hh"
#include "rcs_print.hh"
#include "canon.hh"
#include "timer.hh"
#include "interp_return.hh"
#include "rtapi_string.h"
#include "task_rust.h"

#ifndef _
#define _(s) (s)
#endif

#if !defined(BASELINE)
// P2-04 F interpreter bridge symbols are not exercised by this harness; the
// issue harness links the production issue bridge object, so provide no-op
// definitions for the interpreter bridge functions referenced by task_rust.o.
extern "C" {
int task_rust_interp_open(...) { return 0; }
int task_rust_interp_read(...) { return 0; }
int task_rust_interp_execute(...) { return 0; }
int task_rust_interp_execute_line(...) { return 0; }
int task_rust_interp_synch(...) { return 0; }
int task_rust_interp_close(...) { return 0; }
int task_rust_interp_reset(...) { return 0; }
int task_rust_interp_line(...) { return 0; }
int task_rust_interp_call_level(...) { return 0; }
void task_rust_interp_command(...) {}
int task_rust_interp_on_abort(...) { return 0; }
void task_rust_interp_exit(...) {}
void task_rust_canon_finish(...) {}
void task_rust_canon_set_optional_stop(...) {}
void task_rust_canon_set_block_delete(...) {}
}
#endif

EMC_STAT *emcStatus = 0;
NMLmsg *emcTaskCommand = 0;
static RCS_CMD_CHANNEL *emcCommandBuffer = 0;
EMC_TASK_PLAN_RUN taskPlanRunCmd;
EMC_TASK_PLAN_SYNCH taskPlanSynchCmd;
static int interpResumeState = EMC_TASK_INTERP_IDLE;
static int programStartLine = 0;
static int mdi_execute_level = -1;
static int mdi_execute_next = 0;
static int mdi_execute_wait = 0;
int stepping = 0;
int steppingWait = 0;
static int no_force_homing = 0;
static double taskExecDelayTimeout = 0.0;
static int emcAuxInputWaitType = 0;
static int emcAuxInputWaitIndex = -1;

static std::string g_log;
static int g_arg_count = 0;
static int g_all_homed = 1;
static int g_optional_stop = 0;
static double g_now = 100.0;
static int g_plan_open_rc = 0;
static int g_plan_close_rc = 0;
static int g_plan_execute_rc = 0;
static int g_plan_init_rc = 0;
static int g_plan_synch_rc = 0;

static void log_begin(const char *n);
static void log_sep(void);
static void log_end(void);
static void log_i(int v);
static void log_d(double v);
static void log_b(bool v);
static void log_s(const char *v);
static void log_pose(const EmcPose &p);
static void log_cart(const PM_CARTESIAN &p);

#include "diag_task_issue_stubs.inc"

static void mdi_execute_abort(void)
{
    log_begin("mdi_execute_abort");
    log_end();
}

#if defined(BASELINE)
#include "baseline_task_issue.inc"
#endif

static struct task_rust_issue_env g_env;

static void env_fill(void)
{
    memset(&g_env, 0, sizeof g_env);
    g_env.task_mode = (int *)&emcStatus->task.mode;
    g_env.task_interp_state = (int *)&emcStatus->task.interpState;
    g_env.task_current_line = &emcStatus->task.currentLine;
    g_env.task_exec_state = (int *)&emcStatus->task.execState;
    g_env.task_paused = &emcStatus->task.task_paused;
    g_env.task_file = emcStatus->task.file;
    g_env.task_command = emcStatus->task.command;
    g_env.task_tool_offset = &emcStatus->task.toolOffset.tran.x;
    g_env.task_g5x_offset = &emcStatus->task.g5x_offset.tran.x;
    g_env.task_g5x_index = &emcStatus->task.g5x_index;
    g_env.task_g92_offset = &emcStatus->task.g92_offset.tran.x;
    g_env.task_rotation_xy = &emcStatus->task.rotation_xy;
    g_env.task_input_timeout = &emcStatus->task.input_timeout;
    g_env.task_debug = &emcStatus->debug;
    g_env.taskplanopen = &taskplanopen;
    g_env.no_force_homing = &no_force_homing;
    g_env.program_start_line = &programStartLine;
    g_env.interp_resume_state = &interpResumeState;
    g_env.mdi_level = &mdi_execute_level;
    g_env.mdi_next = &mdi_execute_next;
    g_env.mdi_wait = &mdi_execute_wait;
    g_env.stepping = &stepping;
    g_env.stepping_wait = &steppingWait;
    g_env.aux_input_wait_index = &emcAuxInputWaitIndex;
    g_env.aux_input_wait_type = &emcAuxInputWaitType;
    g_env.task_exec_delay_timeout = &taskExecDelayTimeout;
    g_env.emc_debug = &emc_debug;
    g_env.motion_spindles = &emcStatus->motion.traj.spindles;
    g_env.emc_task_command = (void **)&emcTaskCommand;
    g_env.mdi_execute_abort = mdi_execute_abort;
    g_env.queue_synch = []() { emcTaskQueueCommand(&taskPlanSynchCmd); };
}

static void reset_state(void)
{
    memset(emcStatus, 0, sizeof(EMC_STAT));
    emcStatus->task.mode = EMC_TASK_MODE_AUTO;
    emcStatus->task.state = EMC_TASK_STATE_ON;
    emcStatus->task.interpState = EMC_TASK_INTERP_IDLE;
    emcStatus->io.status = RCS_DONE;
    emcStatus->motion.traj.spindles = 2;
    emcStatus->motion.traj.joints = 2;
    emcTaskCommand = 0;
    taskplanopen = 0;
    emc_debug = 0;
    interpResumeState = EMC_TASK_INTERP_IDLE;
    programStartLine = 0;
    mdi_execute_level = -1;
    mdi_execute_next = 0;
    mdi_execute_wait = 0;
    stepping = 0;
    steppingWait = 0;
    no_force_homing = 0;
    taskExecDelayTimeout = 0.0;
    emcAuxInputWaitType = 0;
    emcAuxInputWaitIndex = -1;
    taskPlanRunCmd.line = 0;
    interp_list.clear();
    g_log.clear();
    g_arg_count = 0;
    g_all_homed = 1;
    g_optional_stop = 0;
    g_now = 100.0;
    g_plan_open_rc = 0;
    g_plan_close_rc = 0;
    g_plan_execute_rc = 0;
    g_plan_init_rc = 0;
    g_plan_synch_rc = 0;
}

template <typename M>
static int run_issue_msg(const char *tag, M &msg)
{
    g_log.clear();
    g_arg_count = 0;
    int ret;
#if defined(BASELINE)
    ret = emcTaskIssueCommand((NMLmsg *)&msg);
#else
    struct task_rust_issue_cmd c;
    task_rust_fill_issue_cmd((const void *)&msg, &c);
    env_fill();
    ret = rust_task_issue_command(&g_env, &c);
#endif
    printf("%s ret=%d log=[%s] mode=%d interp=%d paused=%d line=%d exec=%d step=%d,%d psl=%d resume=%d mdi=%d,%d,%d aux=%d,%d delay=%g planopen=%d cmdnull=%d file=[%s] cmd=[%s] tool=%g g5x=%g,%d g92=%g rot=%g ito=%d dbg=%d,%d\n",
           tag, ret, g_log.c_str(), (int)emcStatus->task.mode,
           (int)emcStatus->task.interpState, emcStatus->task.task_paused,
           emcStatus->task.currentLine, (int)emcStatus->task.execState,
           stepping, steppingWait, programStartLine, interpResumeState,
           mdi_execute_level, mdi_execute_next, mdi_execute_wait,
           emcAuxInputWaitIndex, emcAuxInputWaitType, taskExecDelayTimeout,
           taskplanopen, emcTaskCommand == 0, emcStatus->task.file,
           emcStatus->task.command, emcStatus->task.toolOffset.tran.x,
           emcStatus->task.g5x_offset.tran.x, emcStatus->task.g5x_index,
           emcStatus->task.g92_offset.tran.x, emcStatus->task.rotation_xy,
           (int)emcStatus->task.input_timeout, emcStatus->debug, emc_debug);
    return ret;
}

int main()
{
    emcStatus = new EMC_STAT;

    reset_state();
    {
        EMC_OPERATOR_ERROR m;
        m.id = 7;
        strcpy(m.error, "boom");
        run_issue_msg("operator_error", m);
    }
    reset_state();
    {
        EMC_OPERATOR_TEXT m;
        m.id = 8;
        strcpy(m.text, "hello");
        run_issue_msg("operator_text", m);
    }
    reset_state();
    {
        EMC_OPERATOR_DISPLAY m;
        m.id = 9;
        strcpy(m.display, "shown");
        run_issue_msg("operator_display", m);
    }
    reset_state();
    {
        EMC_SYSTEM_CMD m;
        strcpy(m.string, "echo hi");
        run_issue_msg("system_cmd", m);
    }
    reset_state();
    {
        EMC_JOINT_DISABLE m; m.joint = 1; run_issue_msg("joint_disable", m);
    }
    reset_state();
    {
        EMC_JOINT_ENABLE m; m.joint = 2; run_issue_msg("joint_enable", m);
    }
    reset_state();
    {
        EMC_JOINT_HOME m; m.joint = 0; run_issue_msg("joint_home", m);
    }
    reset_state();
    {
        EMC_JOINT_UNHOME m; m.joint = 1; run_issue_msg("joint_unhome", m);
    }
    reset_state();
    {
        EMC_JOG_CONT m; m.joint_or_axis = 2; m.vel = 2.5; m.jjogmode = 1; run_issue_msg("jog_cont", m);
    }
    reset_state();
    {
        EMC_JOG_STOP m; m.joint_or_axis = 2; m.jjogmode = 0; run_issue_msg("jog_stop", m);
    }
    reset_state();
    {
        EMC_JOG_INCR m; m.joint_or_axis = 1; m.incr = 0.5; m.vel = 3.5; m.jjogmode = 1; run_issue_msg("jog_incr", m);
    }
    reset_state();
    {
        EMC_JOG_ABS m; m.joint_or_axis = 1; m.pos = 9.5; m.vel = 4.5; m.jjogmode = 0; run_issue_msg("jog_abs", m);
    }
    reset_state();
    {
        EMC_JOINT_SET_BACKLASH m; m.joint = 1; m.backlash = 0.25; run_issue_msg("joint_set_backlash", m);
    }
    reset_state();
    {
        EMC_JOINT_SET_HOMING_PARAMS m;
        m.joint = 1; m.home = 1.5; m.offset = 2.5; m.home_final_vel = 3.5;
        m.search_vel = 4.5; m.latch_vel = 5.5; m.use_index = 1;
        m.encoder_does_not_reset = 2; m.ignore_limits = 3; m.is_shared = 4;
        m.home_sequence = 5; m.volatile_home = 6; m.locking_indexer = 7;
        m.absolute_encoder = 8;
        run_issue_msg("joint_set_homing_params", m);
    }
    reset_state();
    {
        EMC_JOINT_SET_FERROR m; m.joint = 1; m.ferror = 6.5; run_issue_msg("joint_set_ferror", m);
    }
    reset_state();
    {
        EMC_JOINT_SET_MIN_FERROR m; m.joint = 1; m.ferror = 7.5; run_issue_msg("joint_set_min_ferror", m);
    }
    reset_state();
    {
        EMC_JOINT_SET_MAX_POSITION_LIMIT m; m.joint = 1; m.limit = 8.5; run_issue_msg("joint_set_max_limit", m);
    }
    reset_state();
    {
        EMC_JOINT_SET_MIN_POSITION_LIMIT m; m.joint = 1; m.limit = 9.5; run_issue_msg("joint_set_min_limit", m);
    }
    reset_state();
    {
        EMC_JOINT_HALT m; m.joint = 1; run_issue_msg("joint_halt", m);
    }
    reset_state();
    {
        EMC_JOINT_OVERRIDE_LIMITS m; m.joint = 1; run_issue_msg("joint_override_limits", m);
    }
    reset_state();
    {
        EMC_JOINT_LOAD_COMP m; m.joint = 1; strcpy(m.file, "comp.so"); m.type = 2; run_issue_msg("joint_load_comp", m);
    }
    reset_state();
    {
        EMC_TRAJ_SET_SCALE m; m.scale = 0.5; run_issue_msg("traj_set_scale", m);
    }
    reset_state();
    {
        EMC_TRAJ_SET_RAPID_SCALE m; m.scale = 0.25; run_issue_msg("traj_set_rapid_scale", m);
    }
    reset_state();
    {
        EMC_TRAJ_SET_MAX_VELOCITY m; m.velocity = 10.5; run_issue_msg("traj_set_max_velocity", m);
    }
    reset_state();
    {
        EMC_TRAJ_SET_SPINDLE_SCALE m; m.spindle = 0; m.scale = 0.75; run_issue_msg("traj_set_spindle_scale", m);
    }
    reset_state();
    {
        EMC_TRAJ_SET_FO_ENABLE m; m.mode = 1; run_issue_msg("traj_set_fo_enable", m);
    }
    reset_state();
    {
        EMC_TRAJ_SET_FH_ENABLE m; m.mode = 0; run_issue_msg("traj_set_fh_enable", m);
    }
    reset_state();
    {
        EMC_TRAJ_SET_SO_ENABLE m; m.mode = 1; run_issue_msg("traj_set_so_enable", m);
    }
    reset_state();
    {
        EMC_TRAJ_SET_VELOCITY m; m.velocity = 1.5; m.ini_maxvel = 2.5; run_issue_msg("traj_set_velocity", m);
    }
    reset_state();
    {
        EMC_TRAJ_SET_ACCELERATION m; m.acceleration = 3.5; run_issue_msg("traj_set_acceleration", m);
    }
    reset_state();
    {
        EMC_TRAJ_LINEAR_MOVE m;
        m.end.tran.x = 1; m.end.tran.y = 2; m.end.tran.z = 3; m.end.a = 4; m.end.b = 5; m.end.c = 6; m.end.u = 7; m.end.v = 8; m.end.w = 9;
        m.type = 1; m.vel = 10; m.ini_maxvel = 11; m.acc = 12; m.indexer_jnum = 3;
        run_issue_msg("traj_linear_move", m);
    }
    reset_state();
    {
        EMC_TRAJ_CIRCULAR_MOVE m;
        m.end.tran.x = 1; m.end.tran.y = 2; m.end.tran.z = 3; m.end.a = 4; m.end.b = 5; m.end.c = 6; m.end.u = 7; m.end.v = 8; m.end.w = 9;
        m.center.x = 0.5; m.center.y = 0.25; m.center.z = 0.125;
        m.normal.x = 0; m.normal.y = 0; m.normal.z = 1;
        m.turn = 1; m.type = 2; m.vel = 10; m.ini_maxvel = 11; m.acc = 12;
        run_issue_msg("traj_circular_move", m);
    }
    reset_state();
    {
        EMC_TRAJ_PAUSE m; run_issue_msg("traj_pause", m);
    }
    reset_state();
    {
        EMC_TRAJ_RESUME m; run_issue_msg("traj_resume", m);
    }
    reset_state();
    {
        EMC_TRAJ_ABORT m; run_issue_msg("traj_abort", m);
    }
    reset_state();
    {
        EMC_TRAJ_DELAY m; m.delay = 2.5; run_issue_msg("traj_delay", m);
    }
    reset_state();
    {
        EMC_TRAJ_SET_TERM_COND m; m.cond = 2; m.tolerance = 0.05; run_issue_msg("traj_set_term_cond", m);
    }
    reset_state();
    {
        EMC_TRAJ_SET_SPINDLESYNC m; m.spindle = 0; m.feed_per_revolution = 0.1; m.velocity_mode = true; run_issue_msg("traj_set_spindlesync", m);
    }
    reset_state();
    {
        EMC_TRAJ_SET_OFFSET m;
        m.offset.tran.x = 1; m.offset.tran.y = 2; m.offset.tran.z = 3; m.offset.a = 4; m.offset.b = 5; m.offset.c = 6; m.offset.u = 7; m.offset.v = 8; m.offset.w = 9;
        run_issue_msg("traj_set_offset", m);
    }
    reset_state();
    {
        EMC_TRAJ_SET_ROTATION m; m.rotation = 45.0; run_issue_msg("traj_set_rotation", m);
    }
    reset_state();
    {
        EMC_TRAJ_SET_G5X m; m.g5x_index = 4; m.origin.tran.x = 11; m.origin.tran.y = 12; m.origin.tran.z = 13; m.origin.a = 14; m.origin.b = 15; m.origin.c = 16; m.origin.u = 17; m.origin.v = 18; m.origin.w = 19; run_issue_msg("traj_set_g5x", m);
    }
    reset_state();
    {
        EMC_TRAJ_SET_G92 m; m.origin.tran.x = 21; m.origin.tran.y = 22; m.origin.tran.z = 23; m.origin.a = 24; m.origin.b = 25; m.origin.c = 26; m.origin.u = 27; m.origin.v = 28; m.origin.w = 29; run_issue_msg("traj_set_g92", m);
    }
    reset_state();
    {
        EMC_TRAJ_CLEAR_PROBE_TRIPPED_FLAG m; run_issue_msg("traj_clear_probe", m);
    }
    reset_state();
    {
        EMC_TRAJ_PROBE m;
        m.pos.tran.x = 1; m.pos.tran.y = 2; m.pos.tran.z = 3;
        m.type = 1; m.vel = 4; m.ini_maxvel = 5; m.acc = 6; m.probe_type = 2;
        run_issue_msg("traj_probe", m);
    }
    reset_state();
    {
        EMC_TRAJ_RIGID_TAP m;
        m.pos.tran.x = 1; m.pos.tran.y = 2; m.pos.tran.z = 3;
        m.vel = 4; m.ini_maxvel = 5; m.acc = 6; m.scale = 7;
        run_issue_msg("traj_rigid_tap", m);
    }
    reset_state();
    {
        EMC_TRAJ_SET_TELEOP_ENABLE m; m.enable = 1; run_issue_msg("traj_set_teleop_on", m);
    }
    reset_state();
    {
        EMC_TRAJ_SET_TELEOP_ENABLE m; m.enable = 0; run_issue_msg("traj_set_teleop_off", m);
    }
    reset_state();
    {
        EMC_MOTION_SET_AOUT m; m.index = 1; m.start = 2.5; m.end = 3.5; m.now = 1; run_issue_msg("motion_set_aout", m);
    }
    reset_state();
    {
        EMC_MOTION_SET_DOUT m; m.index = 2; m.start = 0; m.end = 1; m.now = 1; run_issue_msg("motion_set_dout", m);
    }
    reset_state();
    {
        EMC_MOTION_ADAPTIVE m; m.status = 1; run_issue_msg("motion_adaptive", m);
    }
    reset_state();
    {
        EMC_SET_DEBUG m; m.debug = 5; run_issue_msg("set_debug", m);
    }
    reset_state();
    {
        EMC_AUX_INPUT_WAIT m; m.index = 4; m.input_type = 1; m.wait_type = 2; m.timeout = 0.0; run_issue_msg("aux_input_wait_immediate", m);
    }
    reset_state();
    {
        EMC_AUX_INPUT_WAIT m; m.index = 6; m.input_type = 1; m.wait_type = 3; m.timeout = 2.5; run_issue_msg("aux_input_wait_timeout", m);
    }
    reset_state();
    {
        EMC_SPINDLE_WAIT_ORIENT_COMPLETE m; m.spindle = 0; m.timeout = 1.5; run_issue_msg("spindle_wait_orient", m);
    }
    reset_state();
    {
        EMC_SPINDLE_SPEED m; m.spindle = 0; m.speed = 1000; m.factor = 1.1; m.xoffset = 0.5; run_issue_msg("spindle_speed", m);
    }
    reset_state();
    {
        EMC_SPINDLE_ORIENT m; m.spindle = 0; m.orientation = 90; m.mode = 1; run_issue_msg("spindle_orient", m);
    }
    reset_state();
    {
        EMC_SPINDLE_ON m; m.spindle = 0; m.speed = 1200; m.factor = 1.2; m.xoffset = 0.25; m.wait_for_spindle_at_speed = 1; run_issue_msg("spindle_on", m);
    }
    reset_state();
    {
        EMC_SPINDLE_OFF m; m.spindle = 0; run_issue_msg("spindle_off", m);
    }
    reset_state();
    {
        EMC_SPINDLE_BRAKE_RELEASE m; m.spindle = 0; run_issue_msg("spindle_brake_release", m);
    }
    reset_state();
    {
        EMC_SPINDLE_BRAKE_ENGAGE m; m.spindle = 0; run_issue_msg("spindle_brake_engage", m);
    }
    reset_state();
    {
        EMC_SPINDLE_INCREASE m; m.spindle = 0; run_issue_msg("spindle_increase", m);
    }
    reset_state();
    {
        EMC_SPINDLE_DECREASE m; m.spindle = 0; run_issue_msg("spindle_decrease", m);
    }
    reset_state();
    {
        EMC_SPINDLE_CONSTANT m; m.spindle = 0; run_issue_msg("spindle_constant", m);
    }
    reset_state();
    { EMC_COOLANT_MIST_ON m; run_issue_msg("coolant_mist_on", m); }
    reset_state();
    { EMC_COOLANT_MIST_OFF m; run_issue_msg("coolant_mist_off", m); }
    reset_state();
    { EMC_COOLANT_FLOOD_ON m; run_issue_msg("coolant_flood_on", m); }
    reset_state();
    { EMC_COOLANT_FLOOD_OFF m; run_issue_msg("coolant_flood_off", m); }
    reset_state();
    { EMC_LUBE_ON m; run_issue_msg("lube_on", m); }
    reset_state();
    { EMC_LUBE_OFF m; run_issue_msg("lube_off", m); }
    reset_state();
    {
        EMC_TOOL_PREPARE m; m.tool = 3; run_issue_msg("tool_prepare", m);
    }
    reset_state();
    { EMC_TOOL_START_CHANGE m; run_issue_msg("tool_start_change", m); }
    reset_state();
    { EMC_TOOL_LOAD m; run_issue_msg("tool_load", m); }
    reset_state();
    { EMC_TOOL_UNLOAD m; run_issue_msg("tool_unload", m); }
    reset_state();
    {
        EMC_TOOL_LOAD_TOOL_TABLE m; strcpy(m.file, "/tmp/tools.tbl"); run_issue_msg("tool_load_table", m);
    }
    reset_state();
    {
        EMC_TOOL_SET_OFFSET m; m.pocket = 2; m.toolno = 5; m.offset.tran.x = 1; m.offset.tran.y = 2; m.offset.tran.z = 3; m.offset.a = 4; m.offset.b = 5; m.offset.c = 6; m.offset.u = 7; m.offset.v = 8; m.offset.w = 9; m.diameter = 10; m.frontangle = 11; m.backangle = 12; m.orientation = 9; run_issue_msg("tool_set_offset", m);
    }
    reset_state();
    {
        EMC_TOOL_SET_NUMBER m; m.tool = 7; run_issue_msg("tool_set_number", m);
    }
    reset_state();
    { EMC_TASK_INIT m; run_issue_msg("task_init", m); }
    reset_state();
    {
        EMC_TASK_ABORT m; emcStatus->motion.traj.spindles = 2; run_issue_msg("task_abort", m);
    }
    reset_state();
    {
        EMC_TASK_SET_MODE m; m.mode = EMC_TASK_MODE_MANUAL; emcStatus->task.mode = EMC_TASK_MODE_AUTO; emcStatus->task.interpState = EMC_TASK_INTERP_READING; run_issue_msg("task_set_mode_busy", m);
    }
    reset_state();
    {
        EMC_TASK_SET_MODE m; m.mode = EMC_TASK_MODE_MANUAL; emcStatus->task.mode = EMC_TASK_MODE_AUTO; emcStatus->task.interpState = EMC_TASK_INTERP_IDLE; emcStatus->task.currentLine = 9; stepping = 1; steppingWait = 1; emcTaskCommand = (NMLmsg *)0x1234; run_issue_msg("task_set_mode_manual", m);
    }
    reset_state();
    {
        EMC_TASK_SET_STATE m; m.state = EMC_TASK_STATE_OFF; run_issue_msg("task_set_state", m);
    }
    reset_state();
    {
        EMC_TASK_PLAN_CLOSE m; g_plan_close_rc = 0; run_issue_msg("plan_close_ok", m);
    }
    reset_state();
    {
        EMC_TASK_PLAN_CLOSE m; g_plan_close_rc = 5; run_issue_msg("plan_close_err", m);
    }
    reset_state();
    {
        EMC_TASK_PLAN_OPEN m; strcpy(m.file, "/tmp/x.ngc"); g_plan_open_rc = 0; run_issue_msg("plan_open_ok", m);
    }
    reset_state();
    {
        EMC_TASK_PLAN_OPEN m; strcpy(m.file, "/tmp/y.ngc"); g_plan_open_rc = 5; run_issue_msg("plan_open_err", m);
    }
    reset_state();
    {
        EMC_TASK_PLAN_EXECUTE m; strcpy(m.command, "G0 X1"); emcStatus->task.mode = EMC_TASK_MODE_MDI; g_all_homed = 0; no_force_homing = 0; run_issue_msg("plan_execute_not_homed", m);
    }
    reset_state();
    {
        EMC_TASK_PLAN_EXECUTE m; strcpy(m.command, "G0 X1"); emcStatus->task.mode = EMC_TASK_MODE_AUTO; g_all_homed = 1; run_issue_msg("plan_execute_not_mdi", m);
    }
    reset_state();
    {
        EMC_TASK_PLAN_EXECUTE m; strcpy(m.command, "G0 X1"); emcStatus->task.mode = EMC_TASK_MODE_MDI; g_all_homed = 1; g_plan_execute_rc = 2; run_issue_msg("plan_execute_finish", m);
    }
    reset_state();
    {
        EMC_TASK_PLAN_EXECUTE m; strcpy(m.command, "G0 X1"); emcStatus->task.mode = EMC_TASK_MODE_MDI; g_all_homed = 1; g_plan_execute_rc = 5; emcStatus->motion.traj.spindles = 2; run_issue_msg("plan_execute_error", m);
    }
    reset_state();
    {
        EMC_TASK_PLAN_EXECUTE m; strcpy(m.command, "G0 X1"); emcStatus->task.mode = EMC_TASK_MODE_MDI; g_all_homed = 1; g_plan_execute_rc = 1; run_issue_msg("plan_execute_exit", m);
    }
    reset_state();
    {
        EMC_TASK_PLAN_EXECUTE m; m.command[0] = 0; emcStatus->task.mode = EMC_TASK_MODE_MDI; g_all_homed = 1; run_issue_msg("plan_execute_empty", m);
    }
    reset_state();
    {
        EMC_TASK_PLAN_RUN m; m.line = 42; g_all_homed = 0; run_issue_msg("plan_run_not_homed", m);
    }
    reset_state();
    {
        EMC_TASK_PLAN_RUN m; m.line = 42; g_all_homed = 1; taskplanopen = 0; strcpy(emcStatus->task.file, "/tmp/p.ngc"); run_issue_msg("plan_run_ok", m);
    }
    reset_state();
    {
        EMC_TASK_PLAN_RUN m; m.line = 0; g_all_homed = 1; taskplanopen = 1; run_issue_msg("plan_run_open", m);
    }
    reset_state();
    {
        EMC_TASK_PLAN_PAUSE m; run_issue_msg("plan_pause", m);
    }
    reset_state();
    {
        EMC_TASK_PLAN_OPTIONAL_STOP m; g_optional_stop = 0; run_issue_msg("plan_optional_stop_off", m);
    }
    reset_state();
    {
        EMC_TASK_PLAN_OPTIONAL_STOP m; g_optional_stop = 1; run_issue_msg("plan_optional_stop_on", m);
    }
    reset_state();
    { EMC_TASK_PLAN_REVERSE m; run_issue_msg("plan_reverse", m); }
    reset_state();
    { EMC_TASK_PLAN_FORWARD m; run_issue_msg("plan_forward", m); }
    reset_state();
    {
        EMC_TASK_PLAN_RESUME m; interpResumeState = EMC_TASK_INTERP_READING; run_issue_msg("plan_resume", m);
    }
    reset_state();
    { EMC_TASK_PLAN_END m; run_issue_msg("plan_end", m); }
    reset_state();
    {
        EMC_TASK_PLAN_INIT m; g_plan_init_rc = 0; run_issue_msg("plan_init_ok", m);
    }
    reset_state();
    {
        EMC_TASK_PLAN_INIT m; g_plan_init_rc = 5; run_issue_msg("plan_init_err", m);
    }
    reset_state();
    {
        EMC_TASK_PLAN_SYNCH m; g_plan_synch_rc = 0; run_issue_msg("plan_synch_ok", m);
    }
    reset_state();
    {
        EMC_TASK_PLAN_SYNCH m; g_plan_synch_rc = 5; run_issue_msg("plan_synch_err", m);
    }
    reset_state();
    {
        EMC_TASK_PLAN_SET_OPTIONAL_STOP m; m.state = true; run_issue_msg("plan_set_optional_stop", m);
    }
    reset_state();
    {
        EMC_TASK_PLAN_SET_BLOCK_DELETE m; m.state = false; run_issue_msg("plan_set_block_delete", m);
    }
    reset_state();
    {
        EMC_EXEC_PLUGIN_CALL m; m.len = 3; strcpy(m.call, "abc"); run_issue_msg("exec_plugin", m);
    }
    reset_state();
    {
        EMC_IO_PLUGIN_CALL m; m.len = 3; strcpy(m.call, "xyz"); run_issue_msg("io_plugin", m);
    }
    reset_state();
    {
        EMC_TASK_SET_MODE m; m.type = (NMLTYPE)999999; run_issue_msg("unknown", m);
    }
    return 0;
}
