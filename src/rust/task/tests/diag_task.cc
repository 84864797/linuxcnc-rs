// SPDX-License-Identifier: GPL-2.0-only
// Differential driver for the task execution parts migrated in P2-04 A:
// pre/post conditions, argvize and system command dispatch.
#include <cstdio>
#include <cstring>
#include "emc.hh"
#include "emc_nml.hh"
#include "task_rust.h"

#if !defined(BASELINE)
#include "diag_task_bridge_stubs.inc"
#endif

#if defined(BASELINE)
#define main baseline_task_main
#include IO_BASELINE_TASK
#undef main
#endif

struct DiagMsg : public NMLmsg {
    DiagMsg(NMLTYPE t) : NMLmsg(t, sizeof(DiagMsg)) {}
};

static int call_pre(int type, int now)
{
#if defined(BASELINE)
    if (type == EMC_MOTION_SET_AOUT_TYPE) {
        EMC_MOTION_SET_AOUT m;
        m.now = now ? 1 : 0;
        return emcTaskCheckPreconditions(&m);
    }
    if (type == EMC_MOTION_SET_DOUT_TYPE) {
        EMC_MOTION_SET_DOUT m;
        m.now = now ? 1 : 0;
        return emcTaskCheckPreconditions(&m);
    }
    DiagMsg m((NMLTYPE)type);
    m.type = (NMLTYPE)type;
    return emcTaskCheckPreconditions(&m);
#else
    return rust_task_check_preconditions(type, now);
#endif
}

static int call_post(int type)
{
#if defined(BASELINE)
    DiagMsg m((NMLTYPE)type);
    m.type = (NMLTYPE)type;
    return emcTaskCheckPostconditions(&m);
#else
    return rust_task_check_postconditions(type);
#endif
}

static int call_argvize(const char *src, char *dst, int len, char **argv, int argv_len)
{
#if defined(BASELINE)
    (void)argv_len;
    return argvize(src, dst, argv, len);
#else
    return rust_task_argvize(src, dst, len, argv, argv_len);
#endif
}

static int call_system_cmd(const char *cmd)
{
    char buf[EMC_SYSTEM_CMD_LEN];
    strncpy(buf, cmd, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = 0;
#if defined(BASELINE)
    return emcSystemCmd(buf);
#else
    int pid = 0;
    return rust_task_system_cmd(buf, &pid, 0);
#endif
}

int main()
{
    const int types[] = {
        EMC_OPERATOR_ERROR_TYPE, EMC_OPERATOR_TEXT_TYPE, EMC_OPERATOR_DISPLAY_TYPE,
        EMC_SYSTEM_CMD_TYPE,
        EMC_TRAJ_SET_VELOCITY_TYPE, EMC_TRAJ_SET_ACCELERATION_TYPE, EMC_TRAJ_DELAY_TYPE,
        EMC_TRAJ_LINEAR_MOVE_TYPE, EMC_TRAJ_CIRCULAR_MOVE_TYPE,
        EMC_TRAJ_SET_TERM_COND_TYPE, EMC_TRAJ_SET_OFFSET_TYPE, EMC_TRAJ_SET_G5X_TYPE,
        EMC_TRAJ_SET_G92_TYPE, EMC_TRAJ_SET_ROTATION_TYPE,
        EMC_TRAJ_CLEAR_PROBE_TRIPPED_FLAG_TYPE, EMC_TRAJ_PROBE_TYPE,
        EMC_TRAJ_SET_TELEOP_ENABLE_TYPE, EMC_TRAJ_SET_SPINDLESYNC_TYPE,
        EMC_TRAJ_SET_FO_ENABLE_TYPE, EMC_TRAJ_SET_FH_ENABLE_TYPE,
        EMC_TRAJ_SET_SO_ENABLE_TYPE, EMC_TRAJ_RIGID_TAP_TYPE,
        EMC_MOTION_SET_AOUT_TYPE, EMC_MOTION_SET_DOUT_TYPE, EMC_MOTION_ADAPTIVE_TYPE,
        EMC_TASK_PLAN_RUN_TYPE, EMC_TASK_PLAN_EXECUTE_TYPE, EMC_TASK_PLAN_PAUSE_TYPE,
        EMC_TASK_PLAN_END_TYPE, EMC_TASK_PLAN_INIT_TYPE, EMC_TASK_PLAN_SYNCH_TYPE,
        EMC_TASK_PLAN_OPTIONAL_STOP_TYPE,
        EMC_TOOL_PREPARE_TYPE, EMC_TOOL_LOAD_TYPE, EMC_TOOL_UNLOAD_TYPE,
        EMC_TOOL_LOAD_TOOL_TABLE_TYPE, EMC_TOOL_SET_OFFSET_TYPE,
        EMC_TOOL_SET_NUMBER_TYPE, EMC_TOOL_START_CHANGE_TYPE,
        EMC_EXEC_PLUGIN_CALL_TYPE, EMC_IO_PLUGIN_CALL_TYPE,
        EMC_AUX_INPUT_WAIT_TYPE,
        EMC_SPINDLE_ON_TYPE, EMC_SPINDLE_OFF_TYPE, EMC_SPINDLE_SPEED_TYPE,
        EMC_SPINDLE_ORIENT_TYPE, EMC_SPINDLE_WAIT_ORIENT_COMPLETE_TYPE,
        EMC_COOLANT_MIST_ON_TYPE, EMC_COOLANT_MIST_OFF_TYPE,
        EMC_COOLANT_FLOOD_ON_TYPE, EMC_COOLANT_FLOOD_OFF_TYPE,
        EMC_LUBE_ON_TYPE, EMC_LUBE_OFF_TYPE,
        999999,
    };
    const int n = (int)(sizeof(types) / sizeof(types[0]));
    for (int i = 0; i < n; i++) {
        printf("PRE %d %d %d\n", types[i], 0, call_pre(types[i], 0));
        printf("PRE %d %d %d\n", types[i], 1, call_pre(types[i], 1));
        printf("POST %d %d\n", types[i], call_post(types[i]));
    }

    const char *cmds[] = {
        "cmd arg1 arg2",
        "  a   b \t c\n",
        "cmd \"quoted arg\" tail",
        "\"\"",
        "a \"b c",
        "",
        "abcdefgh",
    };
    const int ncmds = (int)(sizeof(cmds) / sizeof(cmds[0]));
    for (int i = 0; i < ncmds; i++) {
        char dst[256];
        char *argv[130];
        int argc = call_argvize(cmds[i], dst, 256, argv, 130);
        printf("ARGV %d [%s] argc=%d", i, cmds[i], argc);
        for (int j = 0; j < argc; j++) {
            printf(" [%s]", argv[j] ? argv[j] : "(null)");
        }
        printf("\n");
    }
    // short destination buffer
    {
        char dst[5];
        char *argv[130];
        int argc = call_argvize("abcdefgh", dst, 5, argv, 130);
        printf("ARGVTRUNC argc=%d [%s]\n", argc, argv[0] ? argv[0] : "(null)");
    }
    // system commands: only the return value is deterministic; children exit
    // asynchronously.
    printf("SYSTEM true rc=%d\n", call_system_cmd("/bin/true"));
    printf("SYSTEM true2 rc=%d\n", call_system_cmd("true"));
    return 0;
}
