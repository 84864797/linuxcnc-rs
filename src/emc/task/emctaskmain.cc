/********************************************************************
* Description: emctaskmain.cc
*   Main program for EMC task level
*
*   Derived from a work by Fred Proctor & Will Shackleford
*
* Author:
* License: GPL Version 2
* System: Linux
*    
* Copyright (c) 2004 All rights reserved.
*
********************************************************************/
/*
  Principles of operation:

  1.  The main program calls emcTaskPlan() and emcTaskExecute() cyclically.

  2.  emcTaskPlan() reads the new command, and decides what to do with
  it based on the mode (manual, auto, mdi) or state (estop, on) of the
  machine. Many of the commands just go out immediately to the
  subsystems (motion and IO). In auto mode, the interpreter is called
  and as a result the interp_list is appended with NML commands.

  3.  emcTaskExecute() executes a big switch on execState. If it's done,
  it gets the next item off the interp_list, and sets execState to the
  preconditions for that. These preconditions include waiting for motion,
  waiting for IO, etc. Once they are satisfied, it issues the command, and
  sets execState to the postconditions. Once those are satisfied, it gets
  the next item off the interp_list, and so on.

  4.  preconditions and postconditions are only looked at in conjunction
  with commands on the interp_list. Immediate commands won't have any
  pre- or postconditions associated with them looked at.

  5.  At this point, nothing in this file adds anything to the interp_list.
  This could change, for example, when defining pre- and postconditions for
  jog or home commands. If this is done, make sure that the corresponding
  abort command clears out the interp_list.

  6. Single-stepping is handled in checkPreconditions() as the first
  condition. If we're in single-stepping mode, as indicated by the
  variable 'stepping', we set the state to waiting-for-step. This
  polls on the variable 'steppingWait' which is reset to zero when a
  step command is received, and set to one when the command is
  issued.
  */

#include <stdio.h>		// vsprintf()
#include <string.h>		// strcpy()
#include <stdarg.h>		// va_start()
#include <stdlib.h>		// exit()
#include <signal.h>		// signal(), SIGINT
#include <float.h>		// DBL_MAX
#include <sys/types.h>		// pid_t
#include <unistd.h>		// fork()
#include <sys/wait.h>		// waitpid(), WNOHANG, WIFEXITED
#include <ctype.h>		// isspace()
#include <libintl.h>
#include <locale.h>
#include "usrmotintf.h"
#include <rtapi_string.h>	// rtapi_strlcpy()
#include "tooldata.hh"
#include "task_rust.h"

#if 0
// Enable this to niftily trap floating point exceptions for debugging
#include <fpu_control.h>
fpu_control_t __fpu_control = _FPU_IEEE & ~(_FPU_MASK_IM | _FPU_MASK_ZM | _FPU_MASK_OM);
#endif

#include "config.h"
#include "rcs.hh"		// NML classes, nmlErrorFormat()
#include "emc.hh"		// EMC NML
#include "emc_nml.hh"
#include "canon.hh"		// CANON_TOOL_TABLE stuff
#include "inifile.hh"		// INIFILE
#include "interpl.hh"		// NML_INTERP_LIST, interp_list
#include "emcglb.h"		// EMC_INIFILE,NMLFILE, EMC_TASK_CYCLE_TIME
#include "interp_return.hh"	// public interpreter return values
#include "interp_internal.hh"	// interpreter private definitions
#include "rcs_print.hh"
#include "timer.hh"
#include "nml_oi.hh"
#include "task.hh"		// emcTaskCommand etc
#include "taskclass.hh"
#include "motion.h"             // EMCMOT_ORIENT_*
#include "inihal.hh"

static emcmot_config_t emcmotConfig;

/* time after which the user interface is declared dead
 * because it wouldn't read any more messages
 */
#define DEFAULT_EMC_UI_TIMEOUT 5.0


// NML channels
static RCS_CMD_CHANNEL *emcCommandBuffer = 0;
static RCS_STAT_CHANNEL *emcStatusBuffer = 0;
static NML *emcErrorBuffer = 0;

// NML command channel data pointer
static RCS_CMD_MSG *emcCommand = 0;

// global EMC status
EMC_STAT *emcStatus = 0;

// timer stuff
static RCS_TIMER *timer = 0;

// flag signifying that INI file [TASK] CYCLE_TIME is <= 0.0, so
// we should not delay at all between cycles. This means also that
// the EMC_TASK_CYCLE_TIME global will be set to the measured cycle
// time each cycle, in case other code references this.
static int emcTaskNoDelay = 0;
// flag signifying that on the next loop, there should be no delay.
// this is set when transferring trajectory data from userspace to kernel
// space, and reset otherwise.
static int emcTaskEager = 0;

static int no_force_homing = 0; // forces the user to home first before allowing MDI and Program run
//can be overridden by [TRAJ]NO_FORCE_HOMING=1

static double EMC_TASK_CYCLE_TIME_ORIG = 0.0;

// delay counter
static double taskExecDelayTimeout = 0.0;

// emcTaskIssueCommand issues command immediately
static int emcTaskIssueCommand(NMLmsg * cmd);
static void mdi_execute_abort(void);

// pending command to be sent out by emcTaskExecute()
NMLmsg *emcTaskCommand = 0;

// signal handling code to stop main loop
int done;
static int emctask_shutdown(void);
extern void backtrace(int signo);
int _task = 1; // control preview behaviour when remapping

// for operator display on iocontrol signalling a toolchanger fault if io.fault is set
// %d receives io.reason
static const char *io_error = "toolchanger error %d";

extern void setup_signal_handlers(); // backtrace, gdb-in-new-window supportx

int all_homed(void) {
    for (int i = 0; i < emcStatus->motion.traj.joints; i++) {
        if(!emcStatus->motion.joint[i].homed) // XXX
            return 0;
    }
    return 1;
}

bool jogging_is_active(void) {
    return emcStatus->motion.jogging_active;
}

void emctask_quit(int sig)
{
    // set main's done flag
    done = 1;
    // restore signal handler
    signal(sig, emctask_quit);
}

/* make sure at least space bytes are available on
 * error channel; wait a bit to drain if needed
 */
int emcErrorBufferOKtoWrite(int space, const char *caller)
{
    // check channel for validity
    if (emcErrorBuffer == NULL)
	return -1;
    if (!emcErrorBuffer->valid())
	return -1;

    double send_errorchan_timout = etime() + DEFAULT_EMC_UI_TIMEOUT;

    while (etime() < send_errorchan_timout) {
	if (emcErrorBuffer->get_space_available() < space) {
	    esleep(0.01);
	    continue;
	} else {
	    break;
	}
    }
    if (etime() >= send_errorchan_timout) {
	if (emc_debug & EMC_DEBUG_TASK_ISSUE) {
	    rcs_print("timeout waiting for error channel to drain, caller=`%s' request=%d\n", caller,space);
	}
	return -1;
    } else {
	// printf("--- %d bytes available after %f seconds\n", space, etime() - send_errorchan_timout + DEFAULT_EMC_UI_TIMEOUT);
    }
    return 0;
}


// implementation of EMC error logger
int emcOperatorError(int id, const char *fmt, ...)
{
    EMC_OPERATOR_ERROR error_msg;
    va_list ap;

    if ( emcErrorBufferOKtoWrite(sizeof(error_msg) * 2, "emcOperatorError"))
	return -1;

    if (NULL == fmt) {
	return -1;
    }
    if (0 == *fmt) {
	return -1;
    }
    // prepend error code, leave off 0 ad-hoc code
    error_msg.error[0] = 0;
    if (0 != id) {
	snprintf(error_msg.error, sizeof(error_msg.error), "[%d] ", id);
    }
    // append error string
    va_start(ap, fmt);
    vsnprintf(&error_msg.error[strlen(error_msg.error)], 
	      sizeof(error_msg.error) - strlen(error_msg.error), fmt, ap);
    va_end(ap);

    // force a NULL at the end for safety
    error_msg.error[LINELEN - 1] = 0;

    // write it
    rcs_print("%s\n", error_msg.error);
    return emcErrorBuffer->write(error_msg);
}

int emcOperatorText(int id, const char *fmt, ...)
{
    EMC_OPERATOR_TEXT text_msg;
    va_list ap;

    if ( emcErrorBufferOKtoWrite(sizeof(text_msg) * 2, "emcOperatorText"))
	return -1;

    // write args to NML message (ignore int text code)
    va_start(ap, fmt);
    vsnprintf(text_msg.text, sizeof(text_msg.text), fmt, ap);
    va_end(ap);

    // force a NULL at the end for safety
    text_msg.text[LINELEN - 1] = 0;

    // write it
    return emcErrorBuffer->write(text_msg);
}

int emcOperatorDisplay(int id, const char *fmt, ...)
{
    EMC_OPERATOR_DISPLAY display_msg;
    va_list ap;

    if ( emcErrorBufferOKtoWrite(sizeof(display_msg) * 2, "emcOperatorDisplay"))
	return -1;

    // write args to NML message (ignore int display code)
    va_start(ap, fmt);
    vsnprintf(display_msg.display, sizeof(display_msg.display), fmt, ap);
    va_end(ap);

    // force a NULL at the end for safety
    display_msg.display[LINELEN - 1] = 0;

    // write it
    return emcErrorBuffer->write(display_msg);
}

/*
  handling of EMC_SYSTEM_CMD
 */

static pid_t emcSystemCmdPid = 0;

int emcSystemCmd(char *s)
{
    const bool debug = emc_debug & EMC_DEBUG_TASK_ISSUE;
    if (debug && emcSystemCmdPid > 0)
        rcs_print("emcSystemCmd: replacing tracked child %d\n", emcSystemCmdPid);
    const int rc = rust_task_system_cmd(s, &emcSystemCmdPid, debug);
    if (debug && rc != 0) rcs_print("emcSystemCmd: unable to start child\n");
    return rc;
}

// aux input wait state (message fields are decoded in task_rust_bridge.cc)
static int emcAuxInputWaitType = 0;
static int emcAuxInputWaitIndex = -1;

// commands we compose here
static EMC_TASK_PLAN_RUN taskPlanRunCmd;	// 16-Aug-1999 FMP
static EMC_TASK_PLAN_INIT taskPlanInitCmd;
static EMC_TASK_PLAN_SYNCH taskPlanSynchCmd;

static int interpResumeState = EMC_TASK_INTERP_IDLE;
static int programStartLine = 0;	// which line to run program from
// how long the interp list can be

int stepping = 0;
int steppingWait = 0;
static int steppedLine = 0;

/* Rust task state machine bridge (rust/task/src/lib.rs) */
extern "C" {
static int cb_task_issue_command(void *cmd)
{
    return emcTaskIssueCommand((NMLmsg *)cmd);
}
static int cb_task_abort(void)
{
    return emcTaskAbort();
}
static int cb_task_io_abort(int reason)
{
    return emcIoAbort(reason);
}
static int cb_task_spindle_abort(int spindle)
{
    return emcSpindleAbort(spindle);
}
static void cb_task_mdi_abort(void)
{
    mdi_execute_abort();
}
static int cb_task_plan_close(void)
{
    return emcTaskPlanClose();
}
static int cb_task_plan_reset(void)
{
    return emcTaskPlanReset();
}
static void cb_task_abort_cleanup(int reason)
{
    (void)emcAbortCleanup(reason);
}
static void cb_task_queue_synch(void)
{
    emcTaskQueueCommand(&taskPlanSynchCmd);
}
static int cb_task_plan_level(void)
{
    return emcTaskPlanLevel();
}
static void cb_task_set_motion_id(int line)
{
    (void)emcTrajSetMotionId(line);
}
static void cb_task_operator_error_text(const char *msg)
{
    (void)emcOperatorError(0, "%s", msg);
}
static void cb_task_operator_error_orient_fault(int code)
{
    (void)emcOperatorError(0, "wait for orient complete: FAULTED code=%d", code);
}
static int cb_task_orient_state(void)
{
    int state = 0;
    for (int n = 0; n < emcStatus->motion.traj.spindles; n++) {
        if (emcStatus->motion.spindle[n].orient_state > state)
            state = emcStatus->motion.spindle[n].orient_state;
    }
    return state;
}
static void cb_task_report_orient_faults(void)
{
    for (int n = 0; n < emcStatus->motion.traj.spindles; n++) {
        if (emcStatus->motion.spindle[n].orient_fault)
            (void)emcOperatorError(0, "wait for orient complete: FAULTED code=%d",
                                   emcStatus->motion.spindle[n].orient_fault);
    }
}
static int cb_task_synch_di(int index)
{
    if (index < 0 || index >= EMCMOT_MAX_DIO)
        return 0;
    return emcStatus->motion.synch_di[index];
}
static int cb_task_spindle_count(void)
{
    return emcStatus->motion.traj.spindles;
}
static double cb_task_now(void)
{
    return etime();
}
static void *cb_task_interp_get(void)
{
    return interp_list.get();
}
static int cb_task_interp_line_number(void)
{
    return interp_list.get_line_number();
}
static void cb_task_interp_clear(void)
{
    interp_list.clear();
}
static int cb_task_command_type(void *cmd)
{
    return (int)((NMLmsg *)cmd)->type;
}
static int cb_task_command_now(void *cmd)
{
    NMLmsg *msg = (NMLmsg *)cmd;
    if (msg == 0)
        return 0;
    if (msg->type == EMC_MOTION_SET_AOUT_TYPE)
        return ((EMC_MOTION_SET_AOUT *)msg)->now ? 1 : 0;
    if (msg->type == EMC_MOTION_SET_DOUT_TYPE)
        return ((EMC_MOTION_SET_DOUT *)msg)->now ? 1 : 0;
    return 0;
}
static void cb_task_log_line(const char *msg)
{
    rcs_print("%s\n", msg);
}
}

static struct task_rust_exec_env task_exec_env;

static void task_exec_env_fill(void)
{
    memset(&task_exec_env, 0, sizeof task_exec_env);
    task_exec_env.task_command = (void **)&emcTaskCommand;
    task_exec_env.stepping = &stepping;
    task_exec_env.stepping_wait = &steppingWait;
    task_exec_env.stepped_line = &steppedLine;
    task_exec_env.task_eager = &emcTaskEager;
    task_exec_env.system_cmd_pid = (int *)&emcSystemCmdPid;
    task_exec_env.aux_input_wait_index = &emcAuxInputWaitIndex;
    task_exec_env.aux_input_wait_type = &emcAuxInputWaitType;
    task_exec_env.task_exec_delay_timeout = &taskExecDelayTimeout;
    task_exec_env.exec_state = (int *)&emcStatus->task.execState;
    task_exec_env.current_line = &emcStatus->task.currentLine;
    task_exec_env.call_level = &emcStatus->task.callLevel;
    task_exec_env.delay_left = &emcStatus->task.delayLeft;
    task_exec_env.input_timeout = &emcStatus->task.input_timeout;
    task_exec_env.interp_state = (int *)&emcStatus->task.interpState;
    task_exec_env.queue_full = &emcStatus->motion.traj.queueFull;
    task_exec_env.motion_status = (int *)&emcStatus->motion.status;
    task_exec_env.io_status = (int *)&emcStatus->io.status;
    task_exec_env.issue_command = cb_task_issue_command;
    task_exec_env.task_abort = cb_task_abort;
    task_exec_env.io_abort = cb_task_io_abort;
    task_exec_env.spindle_abort = cb_task_spindle_abort;
    task_exec_env.mdi_abort = cb_task_mdi_abort;
    task_exec_env.plan_close = cb_task_plan_close;
    task_exec_env.plan_reset = cb_task_plan_reset;
    task_exec_env.abort_cleanup = cb_task_abort_cleanup;
    task_exec_env.queue_synch = cb_task_queue_synch;
    task_exec_env.plan_level = cb_task_plan_level;
    task_exec_env.set_motion_id = cb_task_set_motion_id;
    task_exec_env.operator_error_text = cb_task_operator_error_text;
    task_exec_env.operator_error_orient_fault = cb_task_operator_error_orient_fault;
    task_exec_env.orient_state = cb_task_orient_state;
    task_exec_env.report_orient_faults = cb_task_report_orient_faults;
    task_exec_env.synch_di = cb_task_synch_di;
    task_exec_env.spindle_count = cb_task_spindle_count;
    task_exec_env.now = cb_task_now;
    task_exec_env.interp_get = cb_task_interp_get;
    task_exec_env.interp_line_number = cb_task_interp_line_number;
    task_exec_env.interp_clear = cb_task_interp_clear;
    task_exec_env.command_type = cb_task_command_type;
    task_exec_env.command_now = cb_task_command_now;
    task_exec_env.log_line = cb_task_log_line;
}


// Variables to handle MDI call interrupts
// Depth of call level before interrupted MDI call
static int mdi_execute_level = -1;
// Schedule execute(0) command
static int mdi_execute_next = 0;
// Wait after interrupted command
static int mdi_execute_wait = 0;
// Side queue to store MDI commands
static NML_INTERP_LIST mdi_execute_queue;

// MDI input queue
static NML_INTERP_LIST mdi_input_queue;
#define  MAX_MDI_QUEUE 10
static int max_mdi_queued_commands = MAX_MDI_QUEUE;

/* Rust task readahead / MDI bridge (rust/task/src/lib.rs) */
extern "C" {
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
static int cb_plan_interp_list_len(void) { return interp_list.len(); }
static void *cb_plan_interp_list_get(void) { return interp_list.get(); }
static void cb_plan_interp_list_clear(void) { interp_list.clear(); }
static int cb_plan_mdi_queue_len(void) { return mdi_execute_queue.len(); }
static int cb_plan_mdi_queue_clear(void) {
    int n = mdi_execute_queue.len();
    mdi_execute_queue.clear();
    return n;
}
static int cb_plan_mdi_queue_pop_to_interp(void) {
    NMLmsg *m = mdi_execute_queue.get();
    if (m) interp_list.append(m);
    return mdi_execute_queue.len();
}
static void cb_plan_mdi_queue_empty_execute(void) {
    EMC_TASK_PLAN_EXECUTE msg;
    msg.command[0] = (char)0xff;
    interp_list.append(msg);
}
static void cb_plan_mdi_abort_log(int n) {
    rcs_print("mdi_execute_abort: dropping %d queued MDI commands\n", n);
}
static void cb_plan_mdi_done_log(const char *command) {
    if (emc_debug & EMC_DEBUG_TASK_ISSUE)
        rcs_print("mdi_execute_hook: MDI command '%s' done (remaining: %d)\n",
                  command, mdi_input_queue.len());
}
static void cb_plan_operator_error_from_msg(void *cmd) {
    EMC_OPERATOR_ERROR *m = (EMC_OPERATOR_ERROR *)cmd;
    (void)emcOperatorError(m->id, "%s", m->error);
}
static void cb_plan_abort_cleanup_msg(int reason, const char *msg) {
    (void)emcAbortCleanup(reason, msg);
}
static int cb_plan_command_type(void *cmd) {
    return (int)((NMLmsg *)cmd)->type;
}
static int cb_plan_current_command_type(void) {
    if (!emcCommandBuffer) return 0;
    RCS_CMD_MSG *cmd = (RCS_CMD_MSG *)emcCommandBuffer->get_address();
    return cmd ? (int)cmd->type : 0;
}
static void cb_plan_canon_update_end_point(void) {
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
}

static struct task_rust_plan_env task_plan_env;

static void task_plan_env_fill(void)
{
    memset(&task_plan_env, 0, sizeof task_plan_env);
    task_plan_env.interp_state = (int *)&emcStatus->task.interpState;
    task_plan_env.exec_state = (int *)&emcStatus->task.execState;
    task_plan_env.read_line = &emcStatus->task.readLine;
    task_plan_env.motion_line = &emcStatus->task.motionLine;
    task_plan_env.task_command = emcStatus->task.command;
    task_plan_env.task_queued_mdi = &emcStatus->task.queuedMDIcommands;
    task_plan_env.motion_queue = &emcStatus->motion.traj.queue;
    task_plan_env.io_status = (int *)&emcStatus->io.status;
    task_plan_env.program_start_line = &programStartLine;
    task_plan_env.mdi_level = &mdi_execute_level;
    task_plan_env.mdi_next = &mdi_execute_next;
    task_plan_env.mdi_wait = &mdi_execute_wait;
    task_plan_env.emc_task_command = (void **)&emcTaskCommand;
    task_plan_env.taskplanopen = &taskplanopen;
    task_plan_env.interp_max_len = &emc_task_interp_max_len;
    task_plan_env.plan_is_wait = cb_plan_is_wait;
    task_plan_env.plan_clear_wait = cb_plan_clear_wait;
    task_plan_env.plan_read = cb_plan_read;
    task_plan_env.plan_line = cb_plan_line;
    task_plan_env.plan_command = cb_plan_command;
    task_plan_env.plan_execute_null = cb_plan_execute_null;
    task_plan_env.plan_set_wait = cb_plan_set_wait;
    task_plan_env.plan_synch = cb_plan_synch;
    task_plan_env.plan_close = cb_plan_close;
    task_plan_env.plan_reset = cb_plan_reset;
    task_plan_env.plan_level = cb_plan_level;
    task_plan_env.queue_synch = cb_plan_queue_synch;
    task_plan_env.interp_list_len = cb_plan_interp_list_len;
    task_plan_env.interp_list_get = cb_plan_interp_list_get;
    task_plan_env.interp_list_clear = cb_plan_interp_list_clear;
    task_plan_env.mdi_queue_len = cb_plan_mdi_queue_len;
    task_plan_env.mdi_queue_pop_to_interp = cb_plan_mdi_queue_pop_to_interp;
    task_plan_env.mdi_queue_clear = cb_plan_mdi_queue_clear;
    task_plan_env.mdi_queue_empty_execute = cb_plan_mdi_queue_empty_execute;
    task_plan_env.mdi_abort_log = cb_plan_mdi_abort_log;
    task_plan_env.mdi_done_log = cb_plan_mdi_done_log;
    task_plan_env.operator_error_from_msg = cb_plan_operator_error_from_msg;
    task_plan_env.abort_cleanup_msg = cb_plan_abort_cleanup_msg;
    task_plan_env.command_type = cb_plan_command_type;
    task_plan_env.current_command_type = cb_plan_current_command_type;
    task_plan_env.canon_update_end_point = cb_plan_canon_update_end_point;
}


/*
  checkInterpList(NML_INTERP_LIST *il, EMC_STAT *stat) takes a pointer
  to an interpreter list and a pointer to the EMC status, pops each NML
  message off the list, and checks it against limits, resource availability,
  etc. in the status.

  It returns 0 if all messages check out, -1 if any of them fail. If one
  fails, the rest of the list is not checked.
 */
extern int emcTaskMopup();

void readahead_reading(void)
{
    task_plan_env_fill();
    rust_task_readahead_reading(&task_plan_env);
}

static void mdi_execute_abort(void)
{
    task_plan_env_fill();
    rust_task_mdi_execute_abort(&task_plan_env);
}

static void mdi_execute_hook(void)
{
    task_plan_env_fill();
    rust_task_mdi_execute_hook(&task_plan_env);
}

void readahead_waiting(void)
{
    task_plan_env_fill();
    rust_task_readahead_waiting(&task_plan_env);
}

static bool allow_while_idle_type() {
    task_plan_env_fill();
    return rust_task_allow_while_idle_type(&task_plan_env) != 0;
}

/* Rust emcTaskPlan bridge */
extern "C" {
static int cb_plan_cmd_mdi_len(void) { return mdi_execute_queue.len(); }
static void cb_plan_cmd_mdi_append(void *cmd) { mdi_execute_queue.append((NMLmsg *)cmd); }
static void *cb_plan_cmd_current(void) { return emcCommand; }
static int cb_plan_cmd_type(void *cmd) { return cmd ? (int)((NMLmsg *)cmd)->type : 0; }
static int cb_plan_cmd_serial(void *cmd) { return cmd ? (int)((RCS_CMD_MSG *)cmd)->serial_number : 0; }
static int cb_plan_cmd_issue(void *cmd) { return emcTaskIssueCommand((NMLmsg *)cmd); }
static int cb_plan_cmd_queue(void *cmd) { return emcTaskQueueCommand((NMLmsg *)cmd); }
static void cb_plan_cmd_queue_synch(void) { emcTaskQueueCommand(&taskPlanSynchCmd); }
static int cb_plan_cmd_issue_synch(void) { return emcTaskIssueCommand(&taskPlanSynchCmd); }
static int cb_plan_cmd_issue_run(void) {
    taskPlanRunCmd.line = 0;
    return emcTaskIssueCommand(&taskPlanRunCmd);
}
static int cb_plan_cmd_set_wait(void) { return emcTaskPlanSetWait(); }
static int cb_plan_cmd_is_wait(void) { return emcTaskPlanIsWait(); }
static void cb_plan_cmd_reading(void) { readahead_reading(); }
static void cb_plan_cmd_waiting(void) { readahead_waiting(); }
static void cb_plan_cmd_mdi_hook(void) { mdi_execute_hook(); }
static int cb_plan_cmd_allow_idle(void) { return allow_while_idle_type() ? 1 : 0; }
static int cb_plan_cmd_traj_pause(void) { return emcTrajPause(); }
static int cb_plan_cmd_traj_step(void) { return emcTrajStep(); }
static void cb_plan_cmd_operator_error(int kind, int type) {
    const char *sym = emc_symbol_lookup((NMLTYPE)type);
    switch (kind) {
    case 0:
        (void)emcOperatorError(0, _("command (%s) cannot be executed until the machine is out of E-stop and turned on"), sym);
        break;
    case 1:
        (void)emcOperatorError(0, _("can't do that (%s:%d) in manual mode"), sym, type);
        break;
    case 2:
        (void)emcOperatorError(0, _("can't do that (%s) in auto mode with the interpreter idle"), sym);
        break;
    case 3:
        (void)emcOperatorError(0, _("can't do that (%s) in auto mode with the interpreter reading"), sym);
        break;
    case 4:
        (void)emcOperatorError(0, _("can't do that (%s) in auto mode with the interpreter paused"), sym);
        break;
    case 5:
        (void)emcOperatorError(0, _("can't do that (%s) in auto mode with the interpreter waiting"), sym);
        break;
    default:
        (void)emcOperatorError(0, _("can't do that (%s:%d) in MDI mode"), sym, type);
        break;
    }
}
static int cb_plan_cmd_offset_applied(void) { return GET_EXTERNAL_OFFSET_APPLIED() ? 1 : 0; }
}

static struct task_rust_plan_cmd_env task_plan_cmd_env;

static void task_plan_cmd_env_fill(void)
{
    memset(&task_plan_cmd_env, 0, sizeof task_plan_cmd_env);
    task_plan_cmd_env.task_state = (int *)&emcStatus->task.state;
    task_plan_cmd_env.task_mode = (int *)&emcStatus->task.mode;
    task_plan_cmd_env.task_interp_state = (int *)&emcStatus->task.interpState;
    task_plan_cmd_env.task_paused = &emcStatus->task.task_paused;
    task_plan_cmd_env.echo_serial = (int *)&emcStatus->echo_serial_number;
    task_plan_cmd_env.motion_paused = &emcStatus->motion.traj.paused;
    task_plan_cmd_env.motion_queue = &emcStatus->motion.traj.queue;
    task_plan_cmd_env.interp_resume_state = &interpResumeState;
    task_plan_cmd_env.stepping = &stepping;
    task_plan_cmd_env.stepping_wait = &steppingWait;
    task_plan_cmd_env.mdi_execute_queue_len = cb_plan_cmd_mdi_len;
    task_plan_cmd_env.mdi_execute_queue_append = cb_plan_cmd_mdi_append;
    task_plan_cmd_env.task_queued_mdi = &emcStatus->task.queuedMDIcommands;
    task_plan_cmd_env.interp_list_len = cb_plan_interp_list_len;
    task_plan_cmd_env.emc_task_command = (void **)&emcTaskCommand;
    task_plan_cmd_env.current_command = cb_plan_cmd_current;
    task_plan_cmd_env.command_type = cb_plan_cmd_type;
    task_plan_cmd_env.command_serial = cb_plan_cmd_serial;
    task_plan_cmd_env.issue_command = cb_plan_cmd_issue;
    task_plan_cmd_env.queue_command = cb_plan_cmd_queue;
    task_plan_cmd_env.queue_synch = cb_plan_cmd_queue_synch;
    task_plan_cmd_env.issue_synch = cb_plan_cmd_issue_synch;
    task_plan_cmd_env.issue_run_from_start = cb_plan_cmd_issue_run;
    task_plan_cmd_env.plan_set_wait = cb_plan_cmd_set_wait;
    task_plan_cmd_env.plan_is_wait = cb_plan_cmd_is_wait;
    task_plan_cmd_env.readahead_reading = cb_plan_cmd_reading;
    task_plan_cmd_env.readahead_waiting = cb_plan_cmd_waiting;
    task_plan_cmd_env.mdi_execute_hook = cb_plan_cmd_mdi_hook;
    task_plan_cmd_env.allow_while_idle_type = cb_plan_cmd_allow_idle;
    task_plan_cmd_env.traj_pause = cb_plan_cmd_traj_pause;
    task_plan_cmd_env.traj_step = cb_plan_cmd_traj_step;
    task_plan_cmd_env.operator_error_type = cb_plan_cmd_operator_error;
    task_plan_cmd_env.external_offset_applied = cb_plan_cmd_offset_applied;
}

/*
  emcTaskPlan()

  Planner for NC code or manual mode operations
  */
static int emcTaskPlan(void)
{
    task_plan_cmd_env_fill();
    return rust_task_plan(&task_plan_cmd_env);
}

/*
   emcTaskCheckPreconditions() is called for commands on the interp_list.
   Immediate commands, i.e., commands sent from calls to emcTaskIssueCommand()
   in emcTaskPlan() directly, are not handled here.

   The return value is a state for emcTaskExecute() to wait on, e.g.,
   EMC_TASK_EXEC_WAITING_FOR_MOTION, before the command can be sent out.
   */
// puts command on interp list
int emcTaskQueueCommand(NMLmsg * cmd)
{
    if (0 == cmd) {
	return 0;
    }
    interp_list.append(cmd);

    return 0;
}

/* Rust emcTaskIssueCommand bridge */
extern "C" {
static void cb_issue_mdi_abort(void) { mdi_execute_abort(); }
static void cb_issue_queue_synch(void) { emcTaskQueueCommand(&taskPlanSynchCmd); }
}

static struct task_rust_issue_env issue_env;

static void issue_env_fill(void)
{
    memset(&issue_env, 0, sizeof issue_env);
    issue_env.task_mode = (int *)&emcStatus->task.mode;
    issue_env.task_interp_state = (int *)&emcStatus->task.interpState;
    issue_env.task_current_line = &emcStatus->task.currentLine;
    issue_env.task_exec_state = (int *)&emcStatus->task.execState;
    issue_env.task_paused = &emcStatus->task.task_paused;
    issue_env.task_file = emcStatus->task.file;
    issue_env.task_command = emcStatus->task.command;
    issue_env.task_tool_offset = &emcStatus->task.toolOffset.tran.x;
    issue_env.task_g5x_offset = &emcStatus->task.g5x_offset.tran.x;
    issue_env.task_g5x_index = &emcStatus->task.g5x_index;
    issue_env.task_g92_offset = &emcStatus->task.g92_offset.tran.x;
    issue_env.task_rotation_xy = &emcStatus->task.rotation_xy;
    issue_env.task_input_timeout = &emcStatus->task.input_timeout;
    issue_env.task_debug = &emcStatus->debug;
    issue_env.taskplanopen = &taskplanopen;
    issue_env.no_force_homing = &no_force_homing;
    issue_env.program_start_line = &programStartLine;
    issue_env.interp_resume_state = &interpResumeState;
    issue_env.mdi_level = &mdi_execute_level;
    issue_env.mdi_next = &mdi_execute_next;
    issue_env.mdi_wait = &mdi_execute_wait;
    issue_env.stepping = &stepping;
    issue_env.stepping_wait = &steppingWait;
    issue_env.aux_input_wait_index = &emcAuxInputWaitIndex;
    issue_env.aux_input_wait_type = &emcAuxInputWaitType;
    issue_env.task_exec_delay_timeout = &taskExecDelayTimeout;
    issue_env.emc_debug = &emc_debug;
    issue_env.motion_spindles = &emcStatus->motion.traj.spindles;
    issue_env.emc_task_command = (void **)&emcTaskCommand;
    issue_env.mdi_execute_abort = cb_issue_mdi_abort;
    issue_env.queue_synch = cb_issue_queue_synch;
}

// issues command immediately
static int emcTaskIssueCommand(NMLmsg * cmd)
{
    if (0 == cmd) {
        return 0;
    }
    if ((emc_debug & EMC_DEBUG_TASK_ISSUE) && emcCommandBuffer) {
        rcs_print("Issuing %s -- \t (%s)\n", emcSymbolLookup(cmd->type),
                  emcCommandBuffer->msg2str(cmd));
    }
    struct task_rust_issue_cmd c;
    task_rust_fill_issue_cmd((const void *)cmd, &c);
    issue_env_fill();
    return rust_task_issue_command(&issue_env, &c);
}

/*
   emcTaskCheckPostconditions() is called for commands on the interp_list.
   Immediate commands, i.e., commands sent from calls to emcTaskIssueCommand()
   in emcTaskPlan() directly, are not handled here.

   The return value is a state for emcTaskExecute() to wait on, e.g.,
   EMC_TASK_EXEC_WAITING_FOR_MOTION, after the command has finished and
   before any other commands can be sent out.
   */
// executor function
static int emcTaskExecute(void)
{
    task_exec_env_fill();
    return rust_task_execute(&task_exec_env);
}

// called to allocate and init resources
static int emctask_startup()
{
    double end;
    int good;

#define RETRY_TIME 10.0		// seconds to wait for subsystems to come up
#define RETRY_INTERVAL 1.0	// seconds between wait tries for a subsystem

    // moved up so it can be exposed in taskmodule at init time
    // // get our status data structure
    // emcStatus = new EMC_STAT;

    // get the NML command buffer
    if (!(emc_debug & EMC_DEBUG_NML)) {
	set_rcs_print_destination(RCS_PRINT_TO_NULL);	// inhibit diag
	// messages
    }
    end = RETRY_TIME;
    good = 0;
    do {
	if (NULL != emcCommandBuffer) {
	    delete emcCommandBuffer;
	}
	emcCommandBuffer =
	    new RCS_CMD_CHANNEL(emcFormat, "emcCommand", "emc",
				emc_nmlfile);
	if (emcCommandBuffer->valid()) {
	    good = 1;
	    break;
	}
	esleep(RETRY_INTERVAL);
	end -= RETRY_INTERVAL;
	if (done) {
	    emctask_shutdown();
	    exit(1);
	}
    } while (end > 0.0);
    set_rcs_print_destination(RCS_PRINT_TO_STDOUT);	// restore diag
    // messages
    if (!good) {
	rcs_print_error("can't get emcCommand buffer\n");
	return -1;
    }
    // get our command data structure
    emcCommand = emcCommandBuffer->get_address();

    // get the NML status buffer
    if (!(emc_debug & EMC_DEBUG_NML)) {
	set_rcs_print_destination(RCS_PRINT_TO_NULL);	// inhibit diag
	// messages
    }
    end = RETRY_TIME;
    good = 0;
    do {
	if (NULL != emcStatusBuffer) {
	    delete emcStatusBuffer;
	}
	emcStatusBuffer =
	    new RCS_STAT_CHANNEL(emcFormat, "emcStatus", "emc",
				 emc_nmlfile);
	if (emcStatusBuffer->valid()) {
	    good = 1;
	    break;
	}
	esleep(RETRY_INTERVAL);
	end -= RETRY_INTERVAL;
	if (done) {
	    emctask_shutdown();
	    exit(1);
	}
    } while (end > 0.0);
    set_rcs_print_destination(RCS_PRINT_TO_STDOUT);	// restore diag
    // messages
    if (!good) {
	rcs_print_error("can't get emcStatus buffer\n");
	return -1;
    }

    if (!(emc_debug & EMC_DEBUG_NML)) {
	set_rcs_print_destination(RCS_PRINT_TO_NULL);	// inhibit diag
	// messages
    }
    end = RETRY_TIME;
    good = 0;
    do {
	if (NULL != emcErrorBuffer) {
	    delete emcErrorBuffer;
	}
	emcErrorBuffer =
	    new NML(nmlErrorFormat, "emcError", "emc", emc_nmlfile);
	if (emcErrorBuffer->valid()) {
	    good = 1;
	    break;
	}
	esleep(RETRY_INTERVAL);
	end -= RETRY_INTERVAL;
	if (done) {
	    emctask_shutdown();
	    exit(1);
	}
    } while (end > 0.0);
    set_rcs_print_destination(RCS_PRINT_TO_STDOUT);	// restore diag
    // messages
    if (!good) {
	rcs_print_error("can't get emcError buffer\n");
	return -1;
    }
    // get the timer
    if (!emcTaskNoDelay) {
	timer = new RCS_TIMER(emc_task_cycle_time, "", "");
    }
    // initialize the subsystems

    // IO first

    if (!(emc_debug & EMC_DEBUG_NML)) {
	set_rcs_print_destination(RCS_PRINT_TO_NULL);	// inhibit diag
	// messages
    }
    end = RETRY_TIME;
    good = 0;
    do {
	if (0 == emcIoInit()) {
	    good = 1;
	    break;
	}
	esleep(RETRY_INTERVAL);
	end -= RETRY_INTERVAL;
	if (done) {
	    emctask_shutdown();
	    exit(1);
	}
    } while (end > 0.0);
    set_rcs_print_destination(RCS_PRINT_TO_STDOUT);	// restore diag
    // messages
    if (!good) {
	rcs_print_error("can't initialize IO\n");
	return -1;
    }

    end = RETRY_TIME;
    good = 0;
    do {
	if (0 == emcIoUpdate(&emcStatus->io)) {
	    good = 1;
	    break;
	}
	esleep(RETRY_INTERVAL);
	end -= RETRY_INTERVAL;
	if (done) {
	    emctask_shutdown();
	    exit(1);
	}
    } while (end > 0.0);
    if (!good) {
	rcs_print_error("can't read IO status\n");
	return -1;
    }


    // now motion

    end = RETRY_TIME;
    good = 0;
    do {
	if (0 == emcMotionInit()) {
	    good = 1;
	    break;
	}
	esleep(RETRY_INTERVAL);
	end -= RETRY_INTERVAL;
	if (done) {
	    emctask_shutdown();
	    exit(1);
	}
    } while (end > 0.0);
    if (!good) {
	rcs_print_error("can't initialize motion\n");
	return -1;
    }

    if (setup_inihal() != 0) {
	rcs_print_error("%s: failed to setup inihal\n", __FUNCTION__);
	return -1;
    }

    end = RETRY_TIME;
    good = 0;
    do {
	if (0 == emcMotionUpdate(&emcStatus->motion)) {
	    good = 1;
	    break;
	}
	esleep(RETRY_INTERVAL);
	end -= RETRY_INTERVAL;
	if (done) {
	    emctask_shutdown();
	    exit(1);
	}
    } while (end > 0.0);
    if (!good) {
	rcs_print_error("can't read motion status\n");
	return -1;
    }
    // now the interpreter

    if (0 != emcTaskPlanInit()) {
	rcs_print_error("can't initialize interpreter\n");
	return -1;
    }

    if (done ) {
	emctask_shutdown();
	exit(1);
    }

    // now task
    if (0 != emcTaskInit()) {
	rcs_print_error("can't initialize task\n");
	return -1;
    }
    emcTaskUpdate(&emcStatus->task);

    return 0;
}

// called to deallocate resources
static int emctask_shutdown(void)
{
    // shut down the subsystems
    if (0 != emcStatus) {
	emcTaskHalt();
	emcTaskPlanExit();
	emcMotionHalt();
	emcIoHalt();
    }
    // delete the timer
    if (0 != timer) {
	delete timer;
	timer = 0;
    }
    // delete the NML channels

    if (0 != emcErrorBuffer) {
	delete emcErrorBuffer;
	emcErrorBuffer = 0;
    }

    if (0 != emcStatusBuffer) {
	delete emcStatusBuffer;
	emcStatusBuffer = 0;
	emcStatus = 0;
    }

    if (0 != emcCommandBuffer) {
	delete emcCommandBuffer;
	emcCommandBuffer = 0;
	emcCommand = 0;
    }

    if (0 != emcStatus) {
	delete emcStatus;
	emcStatus = 0;
    }
    return 0;
}

static int iniLoad(const char *filename)
{
    IniFile inifile;
    const char *inistring;
    char version[LINELEN], machine[LINELEN];
    double saveDouble;
    int saveInt;

    // open it
    if (inifile.Open(filename) == false) {
	return -1;
    }

    if (NULL != (inistring = inifile.Find("DEBUG", "EMC"))) {
	// copy to global
	if (1 != sscanf(inistring, "%i", &emc_debug)) {
	    emc_debug = 0;
	}
    } else {
	// not found, use default
	emc_debug = 0;
    }
    if (emc_debug & EMC_DEBUG_RCS) {
	// set_rcs_print_flag(PRINT_EVERYTHING);
	max_rcs_errors_to_print = -1;
    }

    if (emc_debug & EMC_DEBUG_VERSIONS) {
	if (NULL != (inistring = inifile.Find("VERSION", "EMC"))) {
	    if(sscanf(inistring, "$Revision: %s", version) != 1) {
		rtapi_strlcpy(version, "unknown", LINELEN-1);
	    }
	} else {
	    rtapi_strlcpy(version, "unknown", LINELEN-1);
	}

	if (NULL != (inistring = inifile.Find("MACHINE", "EMC"))) {
	    rtapi_strlcpy(machine, inistring, LINELEN-1);
	} else {
	    rtapi_strlcpy(machine, "unknown", LINELEN-1);
	}
	rcs_print("task: machine: '%s'  version '%s'\n", machine, version);
    }

    if (NULL != (inistring = inifile.Find("NML_FILE", "EMC"))) {
	// copy to global
	rtapi_strxcpy(emc_nmlfile, inistring);
    } else {
	// not found, use default
    }

    saveInt = emc_task_interp_max_len; //remember default or previously set value
    if (NULL != (inistring = inifile.Find("INTERP_MAX_LEN", "TASK"))) {
	if (1 == sscanf(inistring, "%d", &emc_task_interp_max_len)) {
	    if (emc_task_interp_max_len <= 0) {
	    	emc_task_interp_max_len = saveInt;
	    }
	} else {
	    emc_task_interp_max_len = saveInt;
	}
    }

    if (NULL != (inistring = inifile.Find("RS274NGC_STARTUP_CODE", "RS274NGC"))) {
	// copy to global
	rtapi_strxcpy(rs274ngc_startup_code, inistring);
    } else {
	//FIXME-AJ: this is the old (unpreferred) location. just for compatibility purposes
	//it will be dropped in v2.4
	if (NULL != (inistring = inifile.Find("RS274NGC_STARTUP_CODE", "EMC"))) {
	    // copy to global
	    rtapi_strxcpy(rs274ngc_startup_code, inistring);
	} else {
	// not found, use default
	}
    }
    saveDouble = emc_task_cycle_time;
    EMC_TASK_CYCLE_TIME_ORIG = emc_task_cycle_time;
    emcTaskNoDelay = 0;
    if (NULL != (inistring = inifile.Find("CYCLE_TIME", "TASK"))) {
	if (1 == sscanf(inistring, "%lf", &emc_task_cycle_time)) {
	    // found it
	    // if it's <= 0.0, then flag that we don't want to
	    // wait at all, which will set the EMC_TASK_CYCLE_TIME
	    // global to the actual time deltas
	    if (emc_task_cycle_time <= 0.0) {
		emcTaskNoDelay = 1;
	    }
	} else {
	    // found, but invalid
	    emc_task_cycle_time = saveDouble;
	    rcs_print
		("invalid [TASK] CYCLE_TIME in %s (%s); using default %f\n",
		 filename, inistring, emc_task_cycle_time);
	}
    } else {
	// not found, using default
	rcs_print("[TASK] CYCLE_TIME not found in %s; using default %f\n",
		  filename, emc_task_cycle_time);
    }


    if (NULL != (inistring = inifile.Find("NO_FORCE_HOMING", "TRAJ"))) {
	if (1 == sscanf(inistring, "%d", &no_force_homing)) {
	    // found it
	    // if it's <= 0.0, then set it 0 so that homing is required before MDI or Auto
	    if (no_force_homing <= 0) {
		no_force_homing = 0;
	    }
	} else {
	    // found, but invalid
	    no_force_homing = 0;
	    rcs_print
		("invalid [TRAJ] NO_FORCE_HOMING in %s (%s); using default %d\n",
		 filename, inistring, no_force_homing);
	}
    } else {
	// not found, using default
	no_force_homing = 0;
    }

    // configurable template for iocontrol reason display
    if (NULL != (inistring = inifile.Find("IO_ERROR", "TASK"))) {
	io_error = strdup(inistring);
    }

    // max number of queued MDI commands
    if (NULL != (inistring = inifile.Find("MDI_QUEUED_COMMANDS", "TASK"))) {
	max_mdi_queued_commands = atoi(inistring);
    }

    // close it
    inifile.Close();

    return 0;
}

/*
  syntax: a.out {-d -ini <INI file>} {-nml <nml file>} {-shm <key>}
  */
int main(int argc, char *argv[])
{
    int taskPlanError = 0;
    int taskExecuteError = 0;
    double startTime, endTime, deltaTime;
    double first_start_time;
    int num_latency_warnings = 0;
    int latency_excursion_factor = 10;  // if latency is worse than (factor * expected), it's an excursion
    double minTime, maxTime;

    bindtextdomain("linuxcnc", EMC2_PO_DIR);
    setlocale(LC_MESSAGES,"");
    setlocale(LC_CTYPE,"");
    textdomain("linuxcnc");

    // loop until done
    done = 0;
    // trap ^C
    signal(SIGINT, emctask_quit);
    // and SIGTERM (used by runscript to shut down)
    signal(SIGTERM, emctask_quit);

    // create a backtrace on stderr
    signal(SIGSEGV, backtrace);
    signal(SIGFPE, backtrace);
    signal(SIGUSR1, backtrace);

    // set print destination to stdout, for console apps
    set_rcs_print_destination(RCS_PRINT_TO_STDOUT);
    // process command line args
    if (0 != emcGetArgs(argc, argv)) {
	rcs_print_error("error in argument list\n");
	exit(1);
    }

    if (done) {
	emctask_shutdown();
	exit(1);
    }

    if (done) {
	emctask_shutdown();
	exit(1);
    }
    // get configuration information
    iniLoad(emc_inifile);

    if (done) {
	emctask_shutdown();
	exit(1);
    }

    // get our status data structure
    // moved up from emc_startup so we can expose it in Python right away
    emcStatus = new EMC_STAT;

#ifdef TOOL_NML //{
    tool_nml_register( (CANON_TOOL_TABLE*)&emcStatus->io.tool.toolTable);
#else //}{
    tool_mmap_user();
    // initialize database tool finder:
#endif //}
    // get the Python plugin going

    // inistantiate task methods object, too
    emcTaskOnce(emc_inifile);
    rtapi_strxcpy(emcStatus->task.ini_filename, emc_inifile);
    if (task_methods == NULL) {
	set_rcs_print_destination(RCS_PRINT_TO_STDOUT);	// restore diag
	rcs_print_error("can't initialize Task methods\n");
	emctask_shutdown();
	exit(1);
    }

    // this is the place to run any post-HAL-creation halcmd files
    emcRunHalFiles(emc_inifile);

    // initialize everything
    if (0 != emctask_startup()) {
	emctask_shutdown();
	exit(1);
    }
    // set the default startup modes
    emcMotionAbort();
    for (int s = 0; s < emcStatus->motion.traj.spindles; s++) emcSpindleAbort(s);
    emcAuxEstopOn();
    for (int t = 0; t < emcStatus->motion.traj.joints; t++) {
        emcJointDisable(t);
    }
    emcTrajDisable();
    emcLubeOff();
    emcIoAbort(EMC_ABORT_TASK_STATE_ESTOP);
    emcJointUnhome(-2);

    emcTrajSetMode(EMC_TRAJ_MODE_FREE);

    // reflect the initial value of EMC_DEBUG in emcStatus->debug
    emcStatus->debug = emc_debug;

    startTime = etime();	// set start time before entering loop;
    first_start_time = startTime;
    endTime = startTime;
    // it will be set at end of loop from now on
    minTime = DBL_MAX;		// set to value that can never be exceeded
    maxTime = 0.0;		// set to value that can never be underset

    if (0 != usrmotReadEmcmotConfig(&emcmotConfig)) {
        rcs_print("%s failed usrmotReadEmcmotconfig()\n",__FILE__);
    }
    while (!done) {
        static int gave_soft_limit_message = 0;
        check_ini_hal_items(emcStatus->motion.traj.joints);
	// read command
	if (0 != emcCommandBuffer->read()) {
	    // got a new command, so clear out errors
	    taskPlanError = 0;
	    taskExecuteError = 0;
	}
	// run control cycle
	if (0 != emcTaskPlan()) {
	    taskPlanError = 1;
	}
	if (0 != emcTaskExecute()) {
	    taskExecuteError = 1;
	}
	// update subordinate status

	emcIoUpdate(&emcStatus->io);
	emcMotionUpdate(&emcStatus->motion);
	// synchronize subordinate states
	if (emcStatus->io.aux.estop) {
	    if (emcStatus->motion.traj.enabled) {
		emcTrajDisable();
		emcTaskAbort();
        emcIoAbort(EMC_ABORT_AUX_ESTOP);
        for (int s = 0; s < emcStatus->motion.traj.spindles; s++) emcSpindleAbort(s);
        emcJointUnhome(-2); // only those joints which are volatile_home
		mdi_execute_abort();
		emcAbortCleanup(EMC_ABORT_AUX_ESTOP);
		emcTaskPlanSynch();
	    }
	    if (emcStatus->io.coolant.mist) {
		emcCoolantMistOff();
	    }
	    if (emcStatus->io.coolant.flood) {
		emcCoolantFloodOff();
	    }
	    if (emcStatus->io.lube.on) {
		emcLubeOff();
	    }
	    for (int n = 0; n < emcStatus->motion.traj.spindles; n++){
	    	if (emcStatus->motion.spindle[n].enabled) {
	    		emcSpindleOff(n);
	    	}
	    }
	}

	// toolchanger indicated fault code > 0
	if ((emcStatus->io.status == RCS_ERROR) &&
	    emcStatus->io.fault) {
	    static int reported = -1;
	    if (emcStatus->io.reason > 0) {
		if (reported ^ emcStatus->io.fault) {
		    rcs_print("M6: toolchanger soft fault=%d, reason=%d\n",
			      emcStatus->io.fault, emcStatus->io.reason);
		    reported = emcStatus->io.fault;
		}
		emcStatus->io.status = RCS_DONE; // let program continue
	    } else {
		rcs_print("M6: toolchanger hard fault, reason=%d\n",
			  emcStatus->io.reason);
		// abort since io.status is RCS_ERROR
	    }

	}

        if (!emcStatus->motion.on_soft_limit) {gave_soft_limit_message = 0;}

	// check for subordinate errors, and halt task if so
        if (   emcStatus->motion.status == RCS_ERROR
            && emcStatus->motion.on_soft_limit) { 
           if (!gave_soft_limit_message) {
                emcOperatorError(0, "On Soft Limit");
                // if gui does not provide a means to switch to joint mode
                // the  machine may be stuck (a misconfiguration)
                if (emcmotConfig.kinType == KINEMATICS_IDENTITY) {
                    emcOperatorError(0,"Identity kinematics are MISCONFIGURED");
                }
                gave_soft_limit_message = 1;
           }
        } else if (emcStatus->motion.status == RCS_ERROR ||
	    ((emcStatus->io.status == RCS_ERROR) &&
	     (emcStatus->io.reason <= 0))) {
	    /*! \todo FIXME-- duplicate code for abort,
	      also in emcTaskExecute()
	      and in emcTaskIssueCommand() */

	    if (emcStatus->io.status == RCS_ERROR) {
		// this is an aborted M6.
		if (emc_debug & EMC_DEBUG_RCS ) {
		    rcs_print("io.status=RCS_ERROR, fault=%d reason=%d\n",
			      emcStatus->io.fault, emcStatus->io.reason);
		}
		if (emcStatus->io.reason < 0) {
		    emcOperatorError(0, io_error, emcStatus->io.reason);
		}
	    }
	    // motion already should have reported this condition (and set RCS_ERROR?)
	    // an M19 orient failed to complete within timeout
	    // if ((emcStatus->motion.status == RCS_ERROR) && 
	    // 	(emcStatus->motion.spindle.orient_state == EMCMOT_ORIENT_FAULTED) &&
	    // 	(emcStatus->motion.spindle.orient_fault != 0)) {
	    // 	emcOperatorError(0, "wait for orient complete timed out");
	    // }

            // abort everything
            emcTaskAbort();
            emcIoAbort(EMC_ABORT_MOTION_OR_IO_RCS_ERROR);
        for (int s = 0; s < emcStatus->motion.traj.spindles; s++) emcSpindleAbort(s);;
	    mdi_execute_abort();
	    // without emcTaskPlanClose(), a new run command resumes at
	    // aborted line-- feature that may be considered later
	    {
		int was_open = taskplanopen;
		emcTaskPlanClose();
                emcTaskPlanReset();  // Flush any unflushed segments
		if (emc_debug & EMC_DEBUG_INTERP && was_open) {
		    rcs_print("emcTaskPlanClose() called at %s:%d\n",
			      __FILE__, __LINE__);
		}
	    }

	    // clear out the pending command
	    emcTaskCommand = 0;
	    interp_list.clear();
	    emcStatus->task.currentLine = 0;

	    emcAbortCleanup(EMC_ABORT_MOTION_OR_IO_RCS_ERROR);

	    // clear out the interpreter state
	    emcStatus->task.interpState = EMC_TASK_INTERP_IDLE;
	    emcStatus->task.execState = EMC_TASK_EXEC_DONE;
	    stepping = 0;
	    steppingWait = 0;

	    // now queue up command to resynch interpreter
	    emcTaskQueueCommand(&taskPlanSynchCmd);
	}

	// update task-specific status
	emcTaskUpdate(&emcStatus->task);

	// handle RCS_STAT_MSG base class members explicitly, since this
	// is not an NML_MODULE and they won't be set automatically

	// do task
	emcStatus->task.command_type = emcCommand->type;
	emcStatus->task.echo_serial_number = emcCommand->serial_number;

	// do top level
	emcStatus->command_type = emcCommand->type;
	emcStatus->echo_serial_number = emcCommand->serial_number;

	if (taskPlanError || taskExecuteError ||
	    emcStatus->task.execState == EMC_TASK_EXEC_ERROR ||
	    emcStatus->motion.status == RCS_ERROR ||
	    emcStatus->io.status == RCS_ERROR) {
	    emcStatus->status = RCS_ERROR;
	    emcStatus->task.status = RCS_ERROR;
	} else if (!taskPlanError && !taskExecuteError &&
		   emcStatus->task.execState == EMC_TASK_EXEC_DONE &&
		   emcStatus->motion.status == RCS_DONE &&
		   emcStatus->io.status == RCS_DONE &&
		   mdi_execute_queue.len() == 0 &&
		   interp_list.len() == 0 &&
		   emcTaskCommand == 0 &&
		   emcStatus->task.interpState == EMC_TASK_INTERP_IDLE) {
	    emcStatus->status = RCS_DONE;
	    emcStatus->task.status = RCS_DONE;
	} else {
	    emcStatus->status = RCS_EXEC;
	    emcStatus->task.status = RCS_EXEC;
	}

	// write it
	// since emcStatus was passed to the WM init functions, it
	// will be updated in the _update() functions above. There's
	// no need to call the individual functions on all WM items.
	emcStatusBuffer->write(emcStatus);

	// wait on timer cycle, if specified, or calculate actual
	// interval if INI file says to run full out via
	// [TASK] CYCLE_TIME <= 0.0d
	// emcTaskEager = 0;
        endTime = etime();
        deltaTime = endTime - startTime;
        if (deltaTime < minTime)
            minTime = deltaTime;
        else if (deltaTime > maxTime)
            maxTime = deltaTime;
        startTime = endTime;
        if (!getenv( (char*)"QUIET_TASK") ) {
            if (deltaTime > (latency_excursion_factor * emc_task_cycle_time)) {
                if (num_latency_warnings < 10) {
                    rcs_print("task: main loop took %.6f seconds\n", deltaTime);
                }
                num_latency_warnings ++;
            }
        }

	if ((emcTaskNoDelay) || (emcTaskEager)) {
	    emcTaskEager = 0;
	} else {
	    timer->wait();
	}
    }
    // end of while (! done)

    rcs_print(
        "task: %u cycles, min=%.6f, max=%.6f, avg=%.6f, %u latency excursions (> %dx expected cycle time of %.6fs)\n",
        emcStatus->task.heartbeat,
        minTime,
        maxTime,
        (emcStatus->task.heartbeat != 0) ?  (endTime - first_start_time) / emcStatus->task.heartbeat : -1.0,
        num_latency_warnings,
        latency_excursion_factor,
        emc_task_cycle_time
    );

    // clean up everything
    emctask_shutdown();

    // and leave
    exit(0);
}
