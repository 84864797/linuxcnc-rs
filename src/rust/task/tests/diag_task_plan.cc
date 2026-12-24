// SPDX-License-Identifier: GPL-2.0-only
// Differential harness for P2-04 C/D: baseline emcTaskPlan/readahead/MDI
// functions (extracted verbatim into baseline_task_funcs.inc) vs the Rust
// implementations, using identical stubs/state.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdarg>
#include "emc.hh"
#include "emc_nml.hh"
#include "interpl.hh"
#include "task.hh"
#include "emcglb.h"
#include "rcs.hh"
#include "rcs_print.hh"
#include "interp_return.hh"
#include "task_rust.h"

#if !defined(BASELINE)
#include "diag_task_bridge_stubs.inc"
#endif

#ifndef _
#define _(s) (s)
#endif

#define MAX_MDI_QUEUE 10

EMC_STAT *emcStatus = 0;
RCS_CMD_MSG *emcCommand = 0;
NMLmsg *emcTaskCommand = 0;
EMC_TASK_PLAN_RUN taskPlanRunCmd;
EMC_TASK_PLAN_SYNCH taskPlanSynchCmd;
static int interpResumeState = EMC_TASK_INTERP_IDLE;
static int programStartLine = 0;
static int mdi_execute_level = -1;
static int mdi_execute_next = 0;
static int mdi_execute_wait = 0;
static NML_INTERP_LIST mdi_execute_queue;
static NML_INTERP_LIST mdi_input_queue;
static int max_mdi_queued_commands = MAX_MDI_QUEUE;
int stepping = 0;
int steppingWait = 0;
static int emcTaskEager = 0;
static RCS_CMD_CHANNEL *emcCommandBuffer = 0;

// shared scenario state/stubs
static int g_plan_wait = 0, g_plan_read_rc = 0, g_plan_read_calls = 0;
static int g_plan_line_val = 0, g_plan_command_calls = 0, g_plan_execute_rc = 0;
static int g_plan_execute_calls = 0, g_plan_set_wait_calls = 0;
static int g_plan_clear_wait_calls = 0, g_plan_synch_calls = 0;
static int g_plan_close_calls = 0, g_plan_reset_calls = 0, g_plan_open_calls = 0;
static int g_plan_init_calls = 0, g_plan_level_val = 0;
static int g_issue_calls = 0, g_issue_last_type = 0, g_issue_rc = 0;
static int g_queue_calls = 0, g_queue_last_type = 0, g_queue_synch_calls = 0;
static int g_issue_synch_calls = 0, g_issue_run_calls = 0;
static int g_operator_error_calls = 0, g_operator_error_id = 0;
static char g_operator_error_text[512] = "";
static int g_abort_cleanup_calls = 0, g_abort_cleanup_reason = 0;
static char g_abort_cleanup_text[256] = "";
static int g_task_abort_calls = 0, g_io_abort_calls = 0, g_spindle_aborts = 0;
static int g_motion_abort_calls = 0, g_state_restore_calls = 0;
static int g_task_set_mode_calls = 0, g_task_set_state_calls = 0, g_task_init_calls = 0;
static int g_traj_pause_calls = 0, g_traj_step_calls = 0, g_traj_resume_calls = 0;
static int g_traj_reverse_calls = 0, g_traj_forward_calls = 0;
static int g_optional_stop = 0, g_offset_applied = 0, g_canon_update_calls = 0;
static int g_mdi_abort_log = 0;
static int g_plan_canon_err = 0;

static char g_issue_text[256] = "";

int emcOperatorError(int id, const char *fmt, ...)
{
    g_operator_error_calls++;
    g_operator_error_id = id;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(g_operator_error_text, sizeof g_operator_error_text, fmt, ap);
    va_end(ap);
    return 0;
}

static int emcTaskIssueCommand(NMLmsg *cmd)
{
    g_issue_calls++;
    if (cmd) g_issue_last_type = (int)cmd->type;
    return g_issue_rc;
}

int emcTaskQueueCommand(NMLmsg *cmd)
{
    g_queue_calls++;
    if (cmd) g_queue_last_type = (int)cmd->type;
    return 0;
}

int emcTaskPlanIsWait() { return g_plan_wait; }
int emcTaskPlanClearWait() { g_plan_wait = 0; g_plan_clear_wait_calls++; return 0; }
int emcTaskPlanRead() { g_plan_read_calls++; return g_plan_read_rc; }
int emcTaskPlanLine() { return g_plan_line_val; }
int emcTaskPlanCommand(char *cmd) {
    g_plan_command_calls++;
    if (cmd) snprintf(cmd, LINELEN, "%s", "mdi-cmd");
    return 0;
}
int emcTaskPlanExecute(const char *command) { g_plan_execute_calls++; return g_plan_execute_rc; }
int emcTaskPlanExecute(const char *command, int line_number) {
    g_plan_execute_calls++;
    return g_plan_execute_rc;
}
int emcTaskPlanSetWait() { g_plan_set_wait_calls++; g_plan_wait = 1; return 0; }
int emcTaskPlanSynch() { g_plan_synch_calls++; return 0; }
int emcTaskPlanClose() { g_plan_close_calls++; return 0; }
int emcTaskPlanReset() { g_plan_reset_calls++; return 0; }
int emcTaskPlanLevel() { return g_plan_level_val; }
int emcTaskPlanOpen(const char *file) { g_plan_open_calls++; return 0; }
int emcTaskPlanSetOptionalStop(bool state) { return 0; }
int emcTaskPlanSetBlockDelete(bool state) { return 0; }
int emcTaskPlanInit() { g_plan_init_calls++; return 0; }

int emcTaskAbort() { g_task_abort_calls++; return 0; }
int emcIoAbort(int reason) { g_io_abort_calls++; return 0; }
int emcSpindleAbort(int spindle) { g_spindle_aborts++; return 0; }
int emcMotionAbort() { g_motion_abort_calls++; return 0; }
int emcTaskStateRestore() { g_state_restore_calls++; return 0; }
int emcTaskSetMode(int mode) { g_task_set_mode_calls++; return 0; }
int emcTaskSetState(int state) { g_task_set_state_calls++; return 0; }
int emcTaskInit() { g_task_init_calls++; return 0; }
int emcTrajPause() { g_traj_pause_calls++; return 0; }
int emcTrajStep() { g_traj_step_calls++; return 0; }
int emcTrajResume() { g_traj_resume_calls++; return 0; }
int emcTrajReverse() { g_traj_reverse_calls++; return 0; }
int emcTrajForward() { g_traj_forward_calls++; return 0; }
int emcAbortCleanup(int reason, const char *message) {
    g_abort_cleanup_calls++;
    g_abort_cleanup_reason = reason;
    snprintf(g_abort_cleanup_text, sizeof g_abort_cleanup_text, "%s",
             message ? message : "");
    return 0;
}
bool GET_OPTIONAL_PROGRAM_STOP() { return g_optional_stop != 0; }
int GET_EXTERNAL_OFFSET_APPLIED() { return g_offset_applied != 0; }
void CANON_UPDATE_END_POINT(double, double, double, double, double, double,
                            double, double, double) {
    g_canon_update_calls++;
}
int emcOperatorText(int id, const char *fmt, ...) { return 0; }
int emcOperatorDisplay(int id, const char *fmt, ...) { return 0; }

#if defined(BASELINE)
void readahead_reading(void);
void readahead_waiting(void);
static int checkInterpList(NML_INTERP_LIST * il, EMC_STAT * stat);
static void mdi_execute_abort(void);
static void mdi_execute_hook(void);
static bool allow_while_idle_type();
#include "baseline_task_funcs.inc"
#else
static struct task_rust_plan_env g_plan_env;
static struct task_rust_plan_cmd_env g_plan_cmd_env;

static int cb_plan_is_wait(void) { return emcTaskPlanIsWait(); }
static int cb_plan_clear_wait(void) { return emcTaskPlanClearWait(); }
static int cb_plan_read(void) { return emcTaskPlanRead(); }
static int cb_plan_line(void) { return emcTaskPlanLine(); }
static int cb_plan_command(char *cmd) { return emcTaskPlanCommand(cmd); }
static int cb_plan_execute_null(void) { return emcTaskPlanExecute((const char *)0); }
static int cb_plan_set_wait(void) { return emcTaskPlanSetWait(); }
static int cb_plan_synch(void) { return emcTaskPlanSynch(); }
static int cb_plan_close(void) { return emcTaskPlanClose(); }
static int cb_plan_reset(void) { return emcTaskPlanReset(); }
static int cb_plan_level(void) { return emcTaskPlanLevel(); }
static void cb_plan_queue_synch(void) { emcTaskQueueCommand(&taskPlanSynchCmd); }
static int cb_plan_interp_len(void) { return interp_list.len(); }
static void *cb_plan_interp_get(void) { return interp_list.get(); }
static void cb_plan_interp_clear(void) { interp_list.clear(); }
static int cb_plan_mdi_len(void) { return mdi_execute_queue.len(); }
static int cb_plan_mdi_clear(void) {
    int n = mdi_execute_queue.len();
    mdi_execute_queue.clear();
    return n;
}
static int cb_plan_mdi_pop(void) {
    NMLmsg *m = mdi_execute_queue.get();
    if (m) interp_list.append(m);
    return mdi_execute_queue.len();
}
static void cb_plan_mdi_empty(void) {
    EMC_TASK_PLAN_EXECUTE msg;
    msg.command[0] = (char)0xff;
    interp_list.append(msg);
}
static void cb_plan_mdi_abort_log(int n) { g_mdi_abort_log = n; rcs_print("mdi_execute_abort: dropping %d queued MDI commands\n", n); }
static void cb_plan_mdi_done_log(const char *command) {}
static void cb_plan_operator_from_msg(void *cmd) {
    EMC_OPERATOR_ERROR *m = (EMC_OPERATOR_ERROR *)cmd;
    (void)emcOperatorError(m->id, "%s", m->error);
}
static void cb_plan_abort_cleanup_msg(int reason, const char *msg) {
    (void)emcAbortCleanup(reason, msg);
}
static int cb_plan_cmd_type(void *cmd) { return (int)((NMLmsg *)cmd)->type; }
static int cb_plan_cur_type(void) { return emcCommand ? (int)emcCommand->type : 0; }
static void cb_plan_canon_update(void) {
    CANON_UPDATE_END_POINT(emcStatus->motion.traj.actualPosition.tran.x,
                           emcStatus->motion.traj.actualPosition.tran.y,
                           emcStatus->motion.traj.actualPosition.tran.z,
                           emcStatus->motion.traj.actualPosition.a,
                           emcStatus->motion.traj.actualPosition.b,
                           emcStatus->motion.traj.actualPosition.c,
                           emcStatus->motion.traj.actualPosition.u,
                           emcStatus->motion.traj.actualPosition.v,
                           emcStatus->motion.traj.actualPosition.w);
}
static void plan_env_fill(void)
{
    memset(&g_plan_env, 0, sizeof g_plan_env);
    g_plan_env.interp_state = (int *)&emcStatus->task.interpState;
    g_plan_env.exec_state = (int *)&emcStatus->task.execState;
    g_plan_env.read_line = &emcStatus->task.readLine;
    g_plan_env.motion_line = &emcStatus->task.motionLine;
    g_plan_env.task_command = emcStatus->task.command;
    g_plan_env.task_queued_mdi = &emcStatus->task.queuedMDIcommands;
    g_plan_env.motion_queue = &emcStatus->motion.traj.queue;
    g_plan_env.io_status = (int *)&emcStatus->io.status;
    g_plan_env.program_start_line = &programStartLine;
    g_plan_env.mdi_level = &mdi_execute_level;
    g_plan_env.mdi_next = &mdi_execute_next;
    g_plan_env.mdi_wait = &mdi_execute_wait;
    g_plan_env.emc_task_command = (void **)&emcTaskCommand;
    g_plan_env.taskplanopen = &taskplanopen;
    g_plan_env.interp_max_len = &emc_task_interp_max_len;
    g_plan_env.plan_is_wait = cb_plan_is_wait;
    g_plan_env.plan_clear_wait = cb_plan_clear_wait;
    g_plan_env.plan_read = cb_plan_read;
    g_plan_env.plan_line = cb_plan_line;
    g_plan_env.plan_command = cb_plan_command;
    g_plan_env.plan_execute_null = cb_plan_execute_null;
    g_plan_env.plan_set_wait = cb_plan_set_wait;
    g_plan_env.plan_synch = cb_plan_synch;
    g_plan_env.plan_close = cb_plan_close;
    g_plan_env.plan_reset = cb_plan_reset;
    g_plan_env.plan_level = cb_plan_level;
    g_plan_env.queue_synch = cb_plan_queue_synch;
    g_plan_env.interp_list_len = cb_plan_interp_len;
    g_plan_env.interp_list_get = cb_plan_interp_get;
    g_plan_env.interp_list_clear = cb_plan_interp_clear;
    g_plan_env.mdi_queue_len = cb_plan_mdi_len;
    g_plan_env.mdi_queue_pop_to_interp = cb_plan_mdi_pop;
    g_plan_env.mdi_queue_clear = cb_plan_mdi_clear;
    g_plan_env.mdi_queue_empty_execute = cb_plan_mdi_empty;
    g_plan_env.mdi_abort_log = cb_plan_mdi_abort_log;
    g_plan_env.mdi_done_log = cb_plan_mdi_done_log;
    g_plan_env.operator_error_from_msg = cb_plan_operator_from_msg;
    g_plan_env.abort_cleanup_msg = cb_plan_abort_cleanup_msg;
    g_plan_env.command_type = cb_plan_cmd_type;
    g_plan_env.current_command_type = cb_plan_cur_type;
    g_plan_env.canon_update_end_point = cb_plan_canon_update;
}

static void *pc_current(void) { return emcCommand; }
static int pc_type(void *cmd) { return (int)((NMLmsg *)cmd)->type; }
static int pc_serial(void *cmd) { return cmd ? (int)((RCS_CMD_MSG *)cmd)->serial_number : 0; }
static int pc_issue(void *cmd) { return emcTaskIssueCommand((NMLmsg *)cmd); }
static int pc_queue(void *cmd) { return emcTaskQueueCommand((NMLmsg *)cmd); }
static void pc_queue_synch(void) { emcTaskQueueCommand(&taskPlanSynchCmd); }
static int pc_issue_synch(void) { return emcTaskIssueCommand(&taskPlanSynchCmd); }
static int pc_issue_run(void) {
    taskPlanRunCmd.line = 0;
    return emcTaskIssueCommand(&taskPlanRunCmd);
}
static int pc_set_wait(void) { return emcTaskPlanSetWait(); }
static int pc_is_wait(void) { return emcTaskPlanIsWait(); }
static void pc_reading(void) { plan_env_fill(); rust_task_readahead_reading(&g_plan_env); }
static void pc_waiting(void) { plan_env_fill(); rust_task_readahead_waiting(&g_plan_env); }
static void pc_mdi_hook(void) { plan_env_fill(); rust_task_mdi_execute_hook(&g_plan_env); }
static int pc_allow_idle(void) { return g_operator_error_calls >= 0 ? 0 : 0; }
static int pc_pause(void) { return emcTrajPause(); }
static int pc_step(void) { return emcTrajStep(); }
static void pc_error_kind(int kind, int type) {
    const char *sym = emc_symbol_lookup((NMLTYPE)type);
    switch (kind) {
    case 0: (void)emcOperatorError(0, _("command (%s) cannot be executed until the machine is out of E-stop and turned on"), sym); break;
    case 1: (void)emcOperatorError(0, _("can't do that (%s:%d) in manual mode"), sym, type); break;
    case 2: (void)emcOperatorError(0, _("can't do that (%s) in auto mode with the interpreter idle"), sym); break;
    case 3: (void)emcOperatorError(0, _("can't do that (%s) in auto mode with the interpreter reading"), sym); break;
    case 4: (void)emcOperatorError(0, _("can't do that (%s) in auto mode with the interpreter paused"), sym); break;
    case 5: (void)emcOperatorError(0, _("can't do that (%s) in auto mode with the interpreter waiting"), sym); break;
    default: (void)emcOperatorError(0, _("can't do that (%s:%d) in MDI mode"), sym, type); break;
    }
}
static int pc_offset_applied(void) { return GET_EXTERNAL_OFFSET_APPLIED() ? 1 : 0; }
static void pc_mdi_append(void *cmd) { mdi_execute_queue.append((NMLmsg *)cmd); }
static void plan_cmd_env_fill(void)
{
    memset(&g_plan_cmd_env, 0, sizeof g_plan_cmd_env);
    g_plan_cmd_env.task_state = (int *)&emcStatus->task.state;
    g_plan_cmd_env.task_mode = (int *)&emcStatus->task.mode;
    g_plan_cmd_env.task_interp_state = (int *)&emcStatus->task.interpState;
    g_plan_cmd_env.task_paused = &emcStatus->task.task_paused;
    g_plan_cmd_env.echo_serial = (int *)&emcStatus->echo_serial_number;
    g_plan_cmd_env.motion_paused = &emcStatus->motion.traj.paused;
    g_plan_cmd_env.motion_queue = &emcStatus->motion.traj.queue;
    g_plan_cmd_env.interp_resume_state = &interpResumeState;
    g_plan_cmd_env.stepping = &stepping;
    g_plan_cmd_env.stepping_wait = &steppingWait;
    g_plan_cmd_env.mdi_execute_queue_len = cb_plan_mdi_len;
    g_plan_cmd_env.mdi_execute_queue_append = pc_mdi_append;
    g_plan_cmd_env.task_queued_mdi = &emcStatus->task.queuedMDIcommands;
    g_plan_cmd_env.interp_list_len = cb_plan_interp_len;
    g_plan_cmd_env.emc_task_command = (void **)&emcTaskCommand;
    g_plan_cmd_env.current_command = pc_current;
    g_plan_cmd_env.command_type = pc_type;
    g_plan_cmd_env.command_serial = pc_serial;
    g_plan_cmd_env.issue_command = pc_issue;
    g_plan_cmd_env.queue_command = pc_queue;
    g_plan_cmd_env.queue_synch = pc_queue_synch;
    g_plan_cmd_env.issue_synch = pc_issue_synch;
    g_plan_cmd_env.issue_run_from_start = pc_issue_run;
    g_plan_cmd_env.plan_set_wait = pc_set_wait;
    g_plan_cmd_env.plan_is_wait = pc_is_wait;
    g_plan_cmd_env.readahead_reading = pc_reading;
    g_plan_cmd_env.readahead_waiting = pc_waiting;
    g_plan_cmd_env.mdi_execute_hook = pc_mdi_hook;
    g_plan_cmd_env.allow_while_idle_type = pc_allow_idle;
    g_plan_cmd_env.traj_pause = pc_pause;
    g_plan_cmd_env.traj_step = pc_step;
    g_plan_cmd_env.operator_error_type = pc_error_kind;
    g_plan_cmd_env.external_offset_applied = pc_offset_applied;
}
#endif

static void reset_all()
{
    interp_list.clear();
    mdi_execute_queue.clear();
    mdi_input_queue.clear();
    memset(emcStatus, 0, sizeof(EMC_STAT));
    emcCommand = 0;
    emcTaskCommand = 0;
    interpResumeState = EMC_TASK_INTERP_IDLE;
    programStartLine = 0;
    mdi_execute_level = -1;
    mdi_execute_next = 0;
    mdi_execute_wait = 0;
    stepping = 0;
    steppingWait = 0;
    emcTaskEager = 0;
    taskPlanRunCmd.line = 0;
    taskplanopen = 0;
    emc_task_interp_max_len = 10;
    g_plan_wait = 0; g_plan_read_rc = 0; g_plan_read_calls = 0;
    g_plan_line_val = 0; g_plan_command_calls = 0; g_plan_execute_rc = 0;
    g_plan_execute_calls = 0; g_plan_set_wait_calls = 0;
    g_plan_clear_wait_calls = 0; g_plan_synch_calls = 0;
    g_plan_close_calls = 0; g_plan_reset_calls = 0; g_plan_open_calls = 0;
    g_plan_init_calls = 0; g_plan_level_val = 0;
    g_issue_calls = 0; g_issue_last_type = 0; g_issue_rc = 0;
    g_queue_calls = 0; g_queue_last_type = 0; g_queue_synch_calls = 0;
    g_issue_synch_calls = 0; g_issue_run_calls = 0;
    g_operator_error_calls = 0; g_operator_error_id = 0;
    g_operator_error_text[0] = 0;
    g_abort_cleanup_calls = 0; g_abort_cleanup_reason = 0;
    g_abort_cleanup_text[0] = 0;
    g_task_abort_calls = 0; g_io_abort_calls = 0; g_spindle_aborts = 0;
    g_motion_abort_calls = 0; g_state_restore_calls = 0;
    g_task_set_mode_calls = 0; g_task_set_state_calls = 0; g_task_init_calls = 0;
    g_traj_pause_calls = 0; g_traj_step_calls = 0; g_traj_resume_calls = 0;
    g_traj_reverse_calls = 0; g_traj_forward_calls = 0;
    g_optional_stop = 0; g_offset_applied = 0; g_canon_update_calls = 0;
    g_mdi_abort_log = 0;
    emcStatus->task.mode = EMC_TASK_MODE_AUTO;
    emcStatus->task.state = EMC_TASK_STATE_ON;
    emcStatus->task.interpState = EMC_TASK_INTERP_IDLE;
    emcStatus->echo_serial_number = 0;
    emcStatus->io.status = RCS_DONE;
    emcStatus->motion.traj.spindles = 2;
    emcStatus->motion.traj.joints = 2;
}

static void call_plan() {
#if defined(BASELINE)
    emcTaskPlan();
#else
    plan_cmd_env_fill();
    rust_task_plan(&g_plan_cmd_env);
#endif
}
static void call_readahead_reading() {
#if defined(BASELINE)
    readahead_reading();
#else
    plan_env_fill();
    rust_task_readahead_reading(&g_plan_env);
#endif
}
static void call_readahead_waiting() {
#if defined(BASELINE)
    readahead_waiting();
#else
    plan_env_fill();
    rust_task_readahead_waiting(&g_plan_env);
#endif
}
static void call_mdi_hook() {
#if defined(BASELINE)
    mdi_execute_hook();
#else
    plan_env_fill();
    rust_task_mdi_execute_hook(&g_plan_env);
#endif
}
static void call_mdi_abort() {
#if defined(BASELINE)
    mdi_execute_abort();
#else
    plan_env_fill();
    rust_task_mdi_execute_abort(&g_plan_env);
#endif
}
static void call_check_interp_list() {
#if defined(BASELINE)
    checkInterpList(&interp_list, emcStatus);
#else
    plan_env_fill();
    rust_task_check_interp_list(&g_plan_env);
#endif
}

static void dump(const char *tag)
{
    printf("%s state=%d mode=%d interp=%d paused=%d echo=%d line=%d exec=%d",
           tag, (int)emcStatus->task.state, (int)emcStatus->task.mode,
           (int)emcStatus->task.interpState, emcStatus->task.task_paused,
           emcStatus->echo_serial_number, emcStatus->task.currentLine,
           (int)emcStatus->task.execState);
    printf(" pl(%d,%d,%d,%d,%d,%d,%d,%d,%d)", g_plan_wait,
           g_plan_read_calls, g_plan_command_calls, g_plan_execute_calls,
           g_plan_set_wait_calls, g_plan_clear_wait_calls, g_plan_synch_calls,
           g_plan_close_calls, g_plan_reset_calls);
    printf(" iss(%d,%d,%d) q(%d,%d) isynch=%d irun=%d", g_issue_calls,
           g_issue_last_type, g_issue_rc, g_queue_calls, g_queue_last_type,
           g_issue_synch_calls, g_issue_run_calls);
    printf(" op(%d,%d,[%s]) clean(%d,%d)", g_operator_error_calls,
           g_operator_error_id, g_operator_error_text, g_abort_cleanup_calls,
           g_abort_cleanup_reason);
    printf(" act(%d,%d,%d,%d,%d,%d,%d,%d) tp=%d ps=%d mp=%d mq=%d ipl=%d mdiq=%d qm=%d\n",
           g_task_abort_calls, g_io_abort_calls, g_spindle_aborts,
           g_motion_abort_calls, g_state_restore_calls, g_traj_pause_calls,
           g_traj_step_calls, g_task_set_mode_calls, taskplanopen,
           g_plan_set_wait_calls, emcStatus->motion.traj.paused,
           emcStatus->motion.traj.queue, interp_list.len(),
           mdi_execute_queue.len(), emcStatus->task.queuedMDIcommands);
}

int main()
{
    emcStatus = new EMC_STAT;

    // 1: OFF/AUTO immediate command
    reset_all();
    emcStatus->task.state = EMC_TASK_STATE_OFF;
    emcStatus->task.mode = EMC_TASK_MODE_AUTO;
    {
        EMC_JOINT_DISABLE msg;
        msg.serial_number = 5;
        msg.joint = 1;
        emcCommand = &msg;
        call_plan();
    }
    dump("S1");

    // 2: OFF/MANUAL unknown command -> E-stop error kind
    reset_all();
    emcStatus->task.state = EMC_TASK_STATE_OFF;
    emcStatus->task.mode = EMC_TASK_MODE_MANUAL;
    {
        EMC_TASK_SET_MODE msg;
        msg.serial_number = 5;
        msg.type = (NMLTYPE)999999;
        emcCommand = &msg;
        call_plan();
    }
    dump("S2");

    // 3: OFF tool table load queues command + synch
    reset_all();
    emcStatus->task.state = EMC_TASK_STATE_OFF;
    emcStatus->task.mode = EMC_TASK_MODE_AUTO;
    {
        EMC_TOOL_LOAD_TOOL_TABLE msg;
        msg.serial_number = 5;
        emcCommand = &msg;
        call_plan();
    }
    dump("S3");

    // 4: ON/MANUAL EXECUTE issues synch then command
    reset_all();
    emcStatus->task.state = EMC_TASK_STATE_ON;
    emcStatus->task.mode = EMC_TASK_MODE_MANUAL;
    {
        EMC_TASK_PLAN_EXECUTE msg;
        msg.serial_number = 5;
        emcCommand = &msg;
        call_plan();
    }
    dump("S4");

    // 5: ON/MANUAL immediate command
    reset_all();
    emcStatus->task.state = EMC_TASK_STATE_ON;
    emcStatus->task.mode = EMC_TASK_MODE_MANUAL;
    {
        EMC_JOINT_DISABLE msg;
        msg.serial_number = 5;
        emcCommand = &msg;
        call_plan();
    }
    dump("S5");

    // 6: AUTO IDLE STEP
    reset_all();
    emcStatus->task.state = EMC_TASK_STATE_ON;
    emcStatus->task.mode = EMC_TASK_MODE_AUTO;
    emcStatus->task.interpState = EMC_TASK_INTERP_IDLE;
    {
        EMC_TASK_PLAN_STEP msg;
        msg.serial_number = 5;
        emcCommand = &msg;
        call_plan();
    }
    dump("S6");

    // 7: AUTO IDLE RUN
    reset_all();
    emcStatus->task.state = EMC_TASK_STATE_ON;
    emcStatus->task.mode = EMC_TASK_MODE_AUTO;
    emcStatus->task.interpState = EMC_TASK_INTERP_IDLE;
    {
        EMC_TASK_PLAN_RUN msg;
        msg.serial_number = 5;
        msg.line = 10;
        emcCommand = &msg;
        call_plan();
    }
    dump("S7");

    // 8: AUTO READING immediate command (no readahead)
    reset_all();
    emcStatus->task.state = EMC_TASK_STATE_ON;
    emcStatus->task.mode = EMC_TASK_MODE_AUTO;
    emcStatus->task.interpState = EMC_TASK_INTERP_READING;
    g_plan_read_rc = 3;
    {
        EMC_TRAJ_PAUSE msg;
        msg.serial_number = 5;
        emcCommand = &msg;
        call_plan();
    }
    dump("S8");

    // 9: AUTO READING STEP with readahead returning ENDFILE
    reset_all();
    emcStatus->task.state = EMC_TASK_STATE_ON;
    emcStatus->task.mode = EMC_TASK_MODE_AUTO;
    emcStatus->task.interpState = EMC_TASK_INTERP_READING;
    g_plan_read_rc = 3;
    {
        EMC_TASK_PLAN_STEP msg;
        msg.serial_number = 5;
        emcCommand = &msg;
        call_plan();
    }
    dump("S9");

    // 10: AUTO WAITING immediate command + readahead_waiting (close+synch)
    reset_all();
    emcStatus->task.state = EMC_TASK_STATE_ON;
    emcStatus->task.mode = EMC_TASK_MODE_AUTO;
    emcStatus->task.interpState = EMC_TASK_INTERP_WAITING;
    taskplanopen = 1;
    {
        EMC_TRAJ_SET_SCALE msg;
        msg.serial_number = 5;
        emcCommand = &msg;
        call_plan();
    }
    dump("S10");

    // 11: AUTO PAUSED STEP with motion paused and queue
    reset_all();
    emcStatus->task.state = EMC_TASK_STATE_ON;
    emcStatus->task.mode = EMC_TASK_MODE_AUTO;
    emcStatus->task.interpState = EMC_TASK_INTERP_PAUSED;
    emcStatus->motion.traj.paused = true;
    emcStatus->motion.traj.queue = 2;
    interpResumeState = EMC_TASK_INTERP_READING;
    {
        EMC_TASK_PLAN_STEP msg;
        msg.serial_number = 5;
        emcCommand = &msg;
        call_plan();
    }
    dump("S11");

    // 12: AUTO PAUSED STEP without motion queue -> restore interpResumeState
    reset_all();
    emcStatus->task.state = EMC_TASK_STATE_ON;
    emcStatus->task.mode = EMC_TASK_MODE_AUTO;
    emcStatus->task.interpState = EMC_TASK_INTERP_PAUSED;
    interpResumeState = EMC_TASK_INTERP_READING;
    {
        EMC_TASK_PLAN_STEP msg;
        msg.serial_number = 5;
        emcCommand = &msg;
        call_plan();
    }
    dump("S12");

    // 13: MDI EXECUTE immediate issue + mdi_execute_hook
    reset_all();
    emcStatus->task.state = EMC_TASK_STATE_ON;
    emcStatus->task.mode = EMC_TASK_MODE_MDI;
    {
        EMC_TASK_PLAN_EXECUTE msg;
        msg.serial_number = 5;
        strcpy(msg.command, "G0 X1");
        emcCommand = &msg;
        call_plan();
    }
    dump("S13");

    // 14: MDI EXECUTE queued to MDI queue, then hook moves it to interp_list
    reset_all();
    emcStatus->task.state = EMC_TASK_STATE_ON;
    emcStatus->task.mode = EMC_TASK_MODE_MDI;
    {
        EMC_TRAJ_PAUSE old;
        mdi_execute_queue.append(&old); // keep one queued command
        EMC_TASK_PLAN_EXECUTE msg;
        msg.serial_number = 5;
        strcpy(msg.command, "G0 X2");
        emcCommand = &msg;
        call_plan();
    }
    dump("S14");

    // 15: serial equal echo -> no command
    reset_all();
    emcStatus->task.state = EMC_TASK_STATE_OFF;
    emcStatus->echo_serial_number = 5;
    {
        EMC_JOINT_DISABLE msg;
        msg.serial_number = 5;
        emcCommand = &msg;
        call_plan();
    }
    dump("S15");

    // 16: ON/MDI coolant command
    reset_all();
    emcStatus->task.state = EMC_TASK_STATE_ON;
    emcStatus->task.mode = EMC_TASK_MODE_MDI;
    {
        EMC_COOLANT_MIST_ON msg;
        msg.serial_number = 5;
        emcCommand = &msg;
        call_plan();
    }
    dump("S16");

    // C scenarios: readahead errors
    // C1: bad read (> INTERP_MIN_ERROR)
    reset_all();
    emcStatus->task.interpState = EMC_TASK_INTERP_READING;
    g_plan_read_rc = 4;
    emcStatus->task.state = EMC_TASK_STATE_ON;
    call_readahead_reading();
    dump("C1");

    // C2: exec error clears interp_list and calls abort cleanup 9
    reset_all();
    emcStatus->task.interpState = EMC_TASK_INTERP_READING;
    emcStatus->task.state = EMC_TASK_STATE_ON;
    g_plan_execute_rc = 5;
    {
        EMC_TRAJ_PAUSE m;
        interp_list.append(&m);
    }
    call_readahead_reading();
    dump("C2");

    // C3: execute finish sets wait + synch
    reset_all();
    emcStatus->task.interpState = EMC_TASK_INTERP_READING;
    emcStatus->task.state = EMC_TASK_STATE_ON;
    g_plan_execute_rc = 2;
    call_readahead_reading();
    dump("C3");

    // C4: readahead_waiting with taskplanopen=0 -> IDLE
    reset_all();
    emcStatus->task.interpState = EMC_TASK_INTERP_READING;
    emcStatus->task.state = EMC_TASK_STATE_ON;
    call_readahead_waiting();
    dump("C4");

    // C5: mdi_execute_abort clears queue and resets
    reset_all();
    mdi_execute_wait = 1;
    mdi_execute_next = 1;
    mdi_execute_level = 3;
    emcStatus->task.interpState = EMC_TASK_INTERP_READING;
    {
        EMC_TRAJ_PAUSE a; mdi_execute_queue.append(&a);
        EMC_TRAJ_PAUSE b; mdi_execute_queue.append(&b);
    }
    call_mdi_abort();
    dump("C5");

    // C6: mdi_execute_hook dequeues a queued command
    reset_all();
    {
        EMC_TRAJ_PAUSE a; mdi_execute_queue.append(&a);
    }
    call_mdi_hook();
    dump("C6");

    // C7: mdi_execute_hook finishes an MDI command
    reset_all();
    emcStatus->task.interpState = EMC_TASK_INTERP_READING;
    strcpy(emcStatus->task.command, "G0 X1");
    call_mdi_hook();
    dump("C7");

    // C8: checkInterpList forwards operator errors
    reset_all();
    {
        EMC_OPERATOR_ERROR m;
        m.id = 7;
        strcpy(m.error, "boom");
        interp_list.append(&m);
        EMC_TRAJ_PAUSE p;
        interp_list.append(&p);
    }
    call_check_interp_list();
    dump("C8");

    return 0;
}
