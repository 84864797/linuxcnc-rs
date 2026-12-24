/********************************************************************
* Description: emctask.cc
*   Mode and state management for EMC_TASK class
*
*   Derived from a work by Fred Proctor & Will Shackleford
*
* Author:
* License: GPL Version 2
* System: Linux
*    
* Copyright (c) 2004 All rights reserved.
*
* Last change:
********************************************************************/

#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <rtapi_string.h>	// rtapi_strlcpy()
#include <sys/stat.h>		// struct stat
#include <unistd.h>		// stat()
#include <limits.h>		// PATH_MAX
#include <dlfcn.h>

#include "rcs.hh"		// INIFILE
#include "emc.hh"		// EMC NML
#include "emc_nml.hh"
#include "emcglb.h"		// EMC_INIFILE
#include "interpl.hh"		// NML_INTERP_LIST, interp_list
#include "canon.hh"		// CANON_VECTOR, GET_PROGRAM_ORIGIN()
#include "rs274ngc_interp.hh"	// the interpreter
#include "interp_return.hh"	// INTERP_FILE_NOT_OPEN
#include "inifile.hh"
#include "rcs_print.hh"
#include "task.hh"		// emcTaskCommand etc
#include "python_plugin.hh"
#include "taskclass.hh"
#include "motion.h"
#include "task_rust.h"

#define USER_DEFINED_FUNCTION_MAX_DIRS 5
#define MAX_M_DIRS (USER_DEFINED_FUNCTION_MAX_DIRS+1)
//note:the +1 is for the PROGRAM_PREFIX or default directory==nc_files

/* flag for how we want to interpret traj coord mode, as mdi or auto */
static int mdiOrAuto = EMC_TASK_MODE_AUTO;

InterpBase *pinterp=0;
#define interp (*pinterp)
setup_pointer _is = 0; // helper for gdb hardware watchpoints FIXME

/* Rust task mode/state machine bridge (rust/task/src/lib.rs) */
extern "C" {
static int cb_ctl_jogging_is_active(void) { return jogging_is_active() ? 1 : 0; }
static int cb_ctl_all_homed(void) { return all_homed(); }
static void cb_ctl_operator_error_text(const char *msg) { (void)emcOperatorError(0, "%s", msg); }
static int cb_ctl_traj_set_mode(int mode) { return emcTrajSetMode(mode); }
static int cb_ctl_plan_synch(void) { return emcTaskPlanSynch(); }
static int cb_ctl_motion_abort(void) { return emcMotionAbort(); }
static int cb_ctl_spindle_abort(int s) { return emcSpindleAbort(s); }
static int cb_ctl_joint_disable(int j) { return emcJointDisable(j); }
static int cb_ctl_traj_disable(void) { return emcTrajDisable(); }
static int cb_ctl_io_abort(int reason) { return emcIoAbort(reason); }
static int cb_ctl_lube_off(void) { return emcLubeOff(); }
static int cb_ctl_joint_unhome(int j) { return emcJointUnhome(j); }
static void cb_ctl_abort_cleanup(int reason) { (void)emcAbortCleanup(reason); }
static int cb_ctl_traj_enable(void) { return emcTrajEnable(); }
static int cb_ctl_joint_enable(int j) { return emcJointEnable(j); }
static int cb_ctl_lube_on(void) { return emcLubeOn(); }
static int cb_ctl_aux_estop_off(void) { return emcAuxEstopOff(); }
static int cb_ctl_aux_estop_on(void) { return emcAuxEstopOn(); }
static int cb_ctl_plan_close(void) { return emcTaskPlanClose(); }
static int cb_ctl_plan_reset(void) { return emcTaskPlanReset(); }
static void cb_ctl_interp_list_clear(void) { interp_list.clear(); }
static void cb_ctl_queue_synch(void) {
    EMC_TASK_PLAN_SYNCH taskPlanSynchCmd;
    emcTaskQueueCommand(&taskPlanSynchCmd);
}
static int cb_ctl_restore_from_tag(const void *tag) {
    return pinterp->restore_from_tag(*(const StateTag *)tag);
}
static void cb_ctl_interp_file(char *dst) {
    char buf[LINELEN];
    snprintf(dst, LINELEN, "%s", interp.file(buf, LINELEN));
}
static int cb_ctl_interp_active_modes(int *g, int *m, double *s, const void *tag) {
    return interp.active_modes(g, m, s, *(const StateTag *)tag);
}
static void cb_ctl_interp_active_g_codes(int *g) { interp.active_g_codes(g); }
static void cb_ctl_interp_active_m_codes(int *m) { interp.active_m_codes(m); }
static void cb_ctl_interp_active_settings(double *s) { interp.active_settings(s); }
static int cb_ctl_optional_stop(void) { return GET_OPTIONAL_PROGRAM_STOP() ? 1 : 0; }
static int cb_ctl_block_delete(void) { return GET_BLOCK_DELETE() ? 1 : 0; }
}

static struct task_rust_ctl_env task_ctl_env;

static void task_ctl_env_fill(EMC_TASK_STAT *stat)
{
    memset(&task_ctl_env, 0, sizeof task_ctl_env);
    task_ctl_env.mdi_or_auto = &mdiOrAuto;
    task_ctl_env.task_mode = (int *)&stat->mode;
    task_ctl_env.task_state = (int *)&stat->state;
    task_ctl_env.task_interp_state = (int *)&stat->interpState;
    task_ctl_env.task_exec_state = (int *)&stat->execState;
    task_ctl_env.task_paused = &stat->task_paused;
    task_ctl_env.task_motion_line = &stat->motionLine;
    task_ctl_env.task_read_line = &stat->readLine;
    task_ctl_env.task_command = stat->command;
    task_ctl_env.task_call_level = &stat->callLevel;
    task_ctl_env.task_file = stat->file;
    task_ctl_env.task_active_gcodes = &stat->activeGCodes[0];
    task_ctl_env.task_active_mcodes = &stat->activeMCodes[0];
    task_ctl_env.task_active_settings = &stat->activeSettings[0];
    task_ctl_env.task_optional_stop = &stat->optional_stop_state;
    task_ctl_env.task_block_delete = &stat->block_delete_state;
    task_ctl_env.task_heartbeat = (int *)&stat->heartbeat;
    task_ctl_env.motion_mode = (int *)&emcStatus->motion.traj.mode;
    task_ctl_env.motion_enabled = &emcStatus->motion.traj.enabled;
    task_ctl_env.motion_spindles = &emcStatus->motion.traj.spindles;
    task_ctl_env.motion_joints = &emcStatus->motion.traj.joints;
    task_ctl_env.motion_id = &emcStatus->motion.traj.id;
    task_ctl_env.motion_tag = (void *)&emcStatus->motion.traj.tag;
    task_ctl_env.io_estop = &emcStatus->io.aux.estop;
    task_ctl_env.emc_task_command = (void **)&emcTaskCommand;
    task_ctl_env.stepping = &stepping;
    task_ctl_env.stepping_wait = &steppingWait;
    task_ctl_env.jogging_is_active = cb_ctl_jogging_is_active;
    task_ctl_env.all_homed = cb_ctl_all_homed;
    task_ctl_env.operator_error_text = cb_ctl_operator_error_text;
    task_ctl_env.traj_set_mode = cb_ctl_traj_set_mode;
    task_ctl_env.plan_synch = cb_ctl_plan_synch;
    task_ctl_env.motion_abort = cb_ctl_motion_abort;
    task_ctl_env.spindle_abort = cb_ctl_spindle_abort;
    task_ctl_env.joint_disable = cb_ctl_joint_disable;
    task_ctl_env.traj_disable = cb_ctl_traj_disable;
    task_ctl_env.io_abort = cb_ctl_io_abort;
    task_ctl_env.lube_off = cb_ctl_lube_off;
    task_ctl_env.joint_unhome = cb_ctl_joint_unhome;
    task_ctl_env.abort_cleanup = cb_ctl_abort_cleanup;
    task_ctl_env.traj_enable = cb_ctl_traj_enable;
    task_ctl_env.joint_enable = cb_ctl_joint_enable;
    task_ctl_env.lube_on = cb_ctl_lube_on;
    task_ctl_env.aux_estop_off = cb_ctl_aux_estop_off;
    task_ctl_env.aux_estop_on = cb_ctl_aux_estop_on;
    task_ctl_env.plan_close = cb_ctl_plan_close;
    task_ctl_env.plan_reset = cb_ctl_plan_reset;
    task_ctl_env.interp_list_clear = cb_ctl_interp_list_clear;
    task_ctl_env.queue_synch = cb_ctl_queue_synch;
    task_ctl_env.restore_from_tag = cb_ctl_restore_from_tag;
    task_ctl_env.interp_file = cb_ctl_interp_file;
    task_ctl_env.interp_active_modes = cb_ctl_interp_active_modes;
    task_ctl_env.interp_active_g_codes = cb_ctl_interp_active_g_codes;
    task_ctl_env.interp_active_m_codes = cb_ctl_interp_active_m_codes;
    task_ctl_env.interp_active_settings = cb_ctl_interp_active_settings;
    task_ctl_env.optional_stop = cb_ctl_optional_stop;
    task_ctl_env.block_delete = cb_ctl_block_delete;
}



// Print error messages thrown by interpreter
static char interp_error_text_buf[LINELEN];
static char interp_stack_buf[LINELEN];

static void print_interp_error(int retval)
{
    int index = 0;
    if (retval == 0) {
	return;
    }

    if (0 != emcStatus) {
	emcStatus->task.interpreter_errcode = retval;
    }

    interp_error_text_buf[0] = 0;
    interp.error_text(retval, interp_error_text_buf, LINELEN);
    if (0 != interp_error_text_buf[0]) {
	rcs_print_error("interp_error: %s\n", interp_error_text_buf);
    }
    emcOperatorError(0, "%s", interp_error_text_buf);
    index = 0;
    if (emc_debug & EMC_DEBUG_INTERP) {
	rcs_print("Interpreter stack: \t");
	while (index < 5) {
	    interp_stack_buf[0] = 0;
	    interp.stack_name(index, interp_stack_buf, LINELEN);
	    if (0 == interp_stack_buf[0]) {
		break;
	    }
	    rcs_print(" - %s ", interp_stack_buf);
	    index++;
	}
	rcs_print("\n");
    }
}

/*
  format string for user-defined programs, e.g., "programs/M1%02d" means
  user-defined programs are in the programs/ directory and are named
  M1XX, where XX is a two-digit string.
*/
static char user_defined_fmt[MAX_M_DIRS][EMC_SYSTEM_CMD_LEN]; // ex: "dirname/M1%02d"

// index to directory for each user defined function:
static int user_defined_function_dirindex[USER_DEFINED_FUNCTION_NUM];

static void user_defined_add_m_code(int num, double arg1, double arg2)
{
    // num      is the m_code number, typically 00-99 corresponding to M100-M199
    char fmt[EMC_SYSTEM_CMD_LEN];
    EMC_SYSTEM_CMD system_cmd;

    //we call FINISH() to flush any linked motions before the M1xx call, 
    //otherwise they would mix badly
    FINISH();
    rtapi_strxcpy(fmt, user_defined_fmt[user_defined_function_dirindex[num]]);
    rtapi_strxcat(fmt, " %f %f");
    snprintf(system_cmd.string, sizeof(system_cmd.string), fmt, num, arg1, arg2);
    interp_list.append(system_cmd);
}

int emcTaskInit()
{
    char mdir[MAX_M_DIRS][PATH_MAX];
    int num,dct,dmax;
    char path[EMC_SYSTEM_CMD_LEN];
    struct stat buf;
    IniFile inifile;
    const char *inistring;

    inifile.Open(emc_inifile);

    // Identify user_defined_function directories
    if (NULL != (inistring = inifile.Find("PROGRAM_PREFIX", "DISPLAY"))) {
        if (strlen(inistring) >= sizeof(mdir[0])) {
            rcs_print("[DISPLAY]PROGRAM_PREFIX too long (max len %zu)\n", sizeof(mdir[0]));
            return -1;
        }
        strncpy(mdir[0], inistring, sizeof(mdir[0]));
    } else {
        // default dir if no PROGRAM_PREFIX
        rtapi_strlcpy(mdir[0], "nc_files", sizeof(mdir[0]));
    }
    dmax = 1; //one directory mdir[0],  USER_M_PATH specifies additional dirs

    // user can specify a list of directories for user defined functions
    // with a colon (:) separated list
    if (NULL != (inistring = inifile.Find("USER_M_PATH", "RS274NGC"))) {
        char* nextdir;
        char tmpdirs[PATH_MAX];

        for (dct=1; dct < MAX_M_DIRS; dct++) mdir[dct][0] = 0;

        if (strlen(inistring) >= sizeof(tmpdirs)) {
            rcs_print("[RS274NGC]USER_M_PATH too long (max len %zu)\n", sizeof(tmpdirs));
            return -1;
        }
        strncpy(tmpdirs, inistring, sizeof(tmpdirs));

        char* saveptr;
        nextdir = strtok_r(tmpdirs,":", &saveptr);  // first token
        dct = 1;
        while (dct < MAX_M_DIRS) {
            if (nextdir == NULL) break; // no more tokens
            if (strlen(nextdir) >= sizeof(mdir[dct])) {
                rcs_print("[RS274NGC]USER_M_PATH component (%s) too long (max len %zu)\n",
                          nextdir, sizeof(mdir[dct]));
                return -1;
            }
            strncpy(mdir[dct], nextdir, sizeof(mdir[dct]));
            nextdir = strtok_r(NULL,":",&saveptr);
            dct++;
        }
        dmax=dct;
    }
    inifile.Close();

    /* check for programs named programs/M100 .. programs/M199 and add
       any to the user defined functions list */
    for (num = 0; num < USER_DEFINED_FUNCTION_NUM; num++) {
	for (dct=0; dct < dmax; dct++) {
            char expanddir[LINELEN];
	    if (!mdir[dct][0]) continue;
            if (inifile.TildeExpansion(mdir[dct],expanddir,sizeof(expanddir))) {
		rcs_print("emcTaskInit: TildeExpansion failed for %s, ignoring\n",
			 mdir[dct]);
            }
	    size_t ret = snprintf(path, sizeof(path), "%s/M1%02d",expanddir,num);
	    if (ret < sizeof(path) && 0 == stat(path, &buf)) {
	        if (buf.st_mode & S_IXUSR) {
		    // set the user_defined_fmt string with dirname
		    // note the %%02d means 2 digits after the M code
		    // and we need two % to get the literal %
		    ret = snprintf(user_defined_fmt[dct], sizeof(user_defined_fmt[dct]),
			     "%s/M1%%02d", expanddir); // update global
		    if(ret >= sizeof(user_defined_fmt[0])){
			return -EMSGSIZE; // name truncated
		    } else {
		    USER_DEFINED_FUNCTION_ADD(user_defined_add_m_code,num);
		    if (emc_debug & EMC_DEBUG_CONFIG) {
		        rcs_print("emcTaskInit: adding user-defined function %s\n",
			     path);
		    }
	            user_defined_function_dirindex[num] = dct;
	            break; // use first occurrence found for num
		    }
	        } else {
		    if (emc_debug & EMC_DEBUG_CONFIG) {
		        rcs_print("emcTaskInit: user-defined function %s found, but not executable, so ignoring\n",
			     path);
		    }
	        }
	    }
	}
    }

    return 0;
}

int emcTaskHalt()
{
    return 0;
}

int emcTaskStateRestore()
{
    task_ctl_env_fill(&emcStatus->task);
    return rust_task_state_restore(&task_ctl_env);
}

int emcTaskAbort()
{
    task_ctl_env_fill(&emcStatus->task);
    return rust_task_abort(&task_ctl_env);
}

int emcTaskSetMode(int mode)
{
    task_ctl_env_fill(&emcStatus->task);
    return rust_task_set_mode(&task_ctl_env, mode);
}

int emcTaskSetState(int state)
{
    task_ctl_env_fill(&emcStatus->task);
    return rust_task_set_state(&task_ctl_env, state);
}

// WM access functions

static int waitFlag = 0;

/* Rust interpreter/plan adapters (rust/task/src/lib.rs) */
extern "C" {
static void cb_interp_print_error(int retval) { print_interp_error(retval); }
}

static struct task_rust_interp_env task_interp_env;

static void task_interp_env_fill(void)
{
    memset(&task_interp_env, 0, sizeof task_interp_env);
    task_interp_env.plan_wait = &waitFlag;
    task_interp_env.taskplanopen = &taskplanopen;
    task_interp_env.task_motion_line = &emcStatus->task.motionLine;
    task_interp_env.task_current_line = &emcStatus->task.currentLine;
    task_interp_env.task_read_line = &emcStatus->task.readLine;
    task_interp_env.task_file = emcStatus->task.file;
    task_interp_env.motion_inpos = &emcStatus->motion.traj.inpos;
    task_interp_env.print_interp_error = cb_interp_print_error;
}


int emcTaskPlanInit()
{
    if(!pinterp) {
	IniFile inifile;
	const char *inistring;
	inifile.Open(emc_inifile);
	if((inistring = inifile.Find("INTERPRETER", "TASK"))) {
	    pinterp = interp_from_shlib(inistring);
	    fprintf(stderr, "interp_from_shlib() -> %p\n", pinterp);
            if (!pinterp) {
                fprintf(stderr, "failed to load [TASK]INTERPRETER (%s)\n", inistring);
                return -1;
            }
	}
        inifile.Close();
    }
    if(!pinterp) {
        pinterp = new Interp;
    }

    Interp *i = dynamic_cast<Interp*>(pinterp);
    if(i) _is = &i->_setup; // FIXME
    else  _is = 0;
    interp.ini_load(emc_inifile);
    waitFlag = 0;

    int retval = interp.init();
    // In task, enable M99 main program endless looping
    interp.set_loop_on_main_m99(true);
    if (retval > INTERP_MIN_ERROR) {  // I'd think this should be fatal.
	print_interp_error(retval);
    } else {
	if (0 != rs274ngc_startup_code[0]) {
	    retval = interp.execute(rs274ngc_startup_code);
	    while (retval == INTERP_EXECUTE_FINISH) {
		retval = interp.execute(0);
	    }
	    if (retval > INTERP_MIN_ERROR) {
		print_interp_error(retval);
	    }
	}
    }

    if (emc_debug & EMC_DEBUG_INTERP) {
        rcs_print("emcTaskPlanInit() returned %d\n", retval);
    }

    return retval;
}

int emcTaskPlanSetWait()
{
    task_interp_env_fill();
    return rust_task_plan_set_wait(&task_interp_env);
}

int emcTaskPlanIsWait()
{
    task_interp_env_fill();
    return rust_task_plan_is_wait(&task_interp_env);
}

int emcTaskPlanClearWait()
{
    task_interp_env_fill();
    return rust_task_plan_clear_wait(&task_interp_env);
}

int emcTaskPlanSetOptionalStop(bool state)
{
    task_interp_env_fill();
    return rust_task_plan_set_optional_stop(&task_interp_env, state ? 1 : 0);
}

int emcTaskPlanSetBlockDelete(bool state)
{
    task_interp_env_fill();
    return rust_task_plan_set_block_delete(&task_interp_env, state ? 1 : 0);
}

int emcTaskPlanSynch()
{
    task_interp_env_fill();
    const int result = rust_task_plan_synch(&task_interp_env);
    if (emc_debug & EMC_DEBUG_INTERP) rcs_print("%s returned %d\n", __func__, result);
    return result;
}

void emcTaskPlanExit()
{
    task_interp_env_fill();
    rust_task_plan_exit(&task_interp_env);
}

int emcTaskPlanOpen(const char *file)
{
    task_interp_env_fill();
    const int result = rust_task_plan_open(&task_interp_env, file);
    if (emc_debug & EMC_DEBUG_INTERP) rcs_print("%s returned %d\n", __func__, result);
    return result;
}

int emcTaskPlanRead()
{
    task_interp_env_fill();
    return rust_task_plan_read(&task_interp_env);
}

int emcTaskPlanExecute(const char *command)
{
    task_interp_env_fill();
    const int result = rust_task_plan_execute(&task_interp_env, command);
    if (emc_debug & EMC_DEBUG_INTERP) rcs_print("%s returned %d\n", __func__, result);
    return result;
}

int emcTaskPlanExecute(const char *command, int line_number)
{
    task_interp_env_fill();
    const int result = rust_task_plan_execute_line(&task_interp_env, command, line_number);
    if (emc_debug & EMC_DEBUG_INTERP) rcs_print("%s returned %d\n", __func__, result);
    return result;
}

int emcTaskPlanClose()
{
    task_interp_env_fill();
    const int result = rust_task_plan_close(&task_interp_env);
    if (emc_debug & EMC_DEBUG_INTERP) rcs_print("%s returned %d\n", __func__, result);
    return result;
}

int emcTaskPlanReset()
{
    task_interp_env_fill();
    const int result = rust_task_plan_reset(&task_interp_env);
    if (emc_debug & EMC_DEBUG_INTERP) rcs_print("%s returned %d\n", __func__, result);
    return result;
}

int emcTaskPlanLine()
{
    task_interp_env_fill();
    return rust_task_plan_line(&task_interp_env);
}

int emcTaskPlanLevel()
{
    task_interp_env_fill();
    return rust_task_plan_level(&task_interp_env);
}

int emcTaskPlanCommand(char *cmd)
{
    task_interp_env_fill();
    return rust_task_plan_command(&task_interp_env, cmd);
}

int emcTaskUpdate(EMC_TASK_STAT * stat)
{
    task_ctl_env_fill(stat);
    return rust_task_update_state(&task_ctl_env);
}

int emcAbortCleanup(int reason, const char *message)
{
    task_interp_env_fill();
    return rust_task_abort_cleanup(&task_interp_env, reason, message);
}
