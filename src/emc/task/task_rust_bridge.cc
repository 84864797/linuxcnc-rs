// SPDX-License-Identifier: GPL-2.0-only
// C++ ABI/field extraction layer for the Rust emcTaskIssueCommand dispatch
// (rust/task/src/lib.rs).  The command switch itself lives in Rust; this file
// only copies NML message fields into task_rust_issue_cmd and provides thin
// extern "C" entry points to the existing emc* implementation functions.
#include <string.h>
#include <libintl.h>
#include "emc.hh"
#include "emc_nml.hh"
#include "task.hh"
#include "task_rust.h"
#include "interpl.hh"
#include "canon.hh"
#include "timer.hh"
#include "rtapi_string.h"

#ifndef _
#define _(s) gettext(s)
#endif

extern int emcSystemCmd(char *line);

static void copy_pose(double out[9], const EmcPose &p)
{
    out[0] = p.tran.x;
    out[1] = p.tran.y;
    out[2] = p.tran.z;
    out[3] = p.a;
    out[4] = p.b;
    out[5] = p.c;
    out[6] = p.u;
    out[7] = p.v;
    out[8] = p.w;
}

extern "C" void task_rust_fill_issue_cmd(const void *cmd, struct task_rust_issue_cmd *out)
{
    memset(out, 0, sizeof *out);
    const NMLmsg *m = (const NMLmsg *)cmd;
    out->cmd_type = (int)m->type;
    out->cmd_ptr = (void *)cmd;
    switch (m->type) {
    case EMC_OPERATOR_ERROR_TYPE: {
        const EMC_OPERATOR_ERROR *p = (const EMC_OPERATOR_ERROR *)cmd;
        out->id = p->id;
        out->str1 = p->error;
        break;
    }
    case EMC_OPERATOR_TEXT_TYPE: {
        const EMC_OPERATOR_TEXT *p = (const EMC_OPERATOR_TEXT *)cmd;
        out->id = p->id;
        out->str1 = p->text;
        break;
    }
    case EMC_OPERATOR_DISPLAY_TYPE: {
        const EMC_OPERATOR_DISPLAY *p = (const EMC_OPERATOR_DISPLAY *)cmd;
        out->id = p->id;
        out->str1 = p->display;
        break;
    }
    case EMC_SYSTEM_CMD_TYPE:
        out->str1 = ((const EMC_SYSTEM_CMD *)cmd)->string;
        break;
    case EMC_JOINT_DISABLE_TYPE:
    case EMC_JOINT_ENABLE_TYPE:
    case EMC_JOINT_HOME_TYPE:
    case EMC_JOINT_UNHOME_TYPE:
    case EMC_JOINT_HALT_TYPE:
    case EMC_JOINT_OVERRIDE_LIMITS_TYPE:
        out->joint = ((const EMC_JOINT_CMD_MSG *)cmd)->joint;
        break;
    case EMC_JOG_CONT_TYPE: {
        const EMC_JOG_CONT *p = (const EMC_JOG_CONT *)cmd;
        out->joint_or_axis = p->joint_or_axis;
        out->vel = p->vel;
        out->jjogmode = p->jjogmode;
        break;
    }
    case EMC_JOG_STOP_TYPE: {
        const EMC_JOG_STOP *p = (const EMC_JOG_STOP *)cmd;
        out->joint_or_axis = p->joint_or_axis;
        out->jjogmode = p->jjogmode;
        break;
    }
    case EMC_JOG_INCR_TYPE: {
        const EMC_JOG_INCR *p = (const EMC_JOG_INCR *)cmd;
        out->joint_or_axis = p->joint_or_axis;
        out->incr = p->incr;
        out->vel = p->vel;
        out->jjogmode = p->jjogmode;
        break;
    }
    case EMC_JOG_ABS_TYPE: {
        const EMC_JOG_ABS *p = (const EMC_JOG_ABS *)cmd;
        out->joint_or_axis = p->joint_or_axis;
        out->pos = p->pos;
        out->vel = p->vel;
        out->jjogmode = p->jjogmode;
        break;
    }
    case EMC_JOINT_SET_BACKLASH_TYPE: {
        const EMC_JOINT_SET_BACKLASH *p = (const EMC_JOINT_SET_BACKLASH *)cmd;
        out->joint = p->joint;
        out->backlash = p->backlash;
        break;
    }
    case EMC_JOINT_SET_HOMING_PARAMS_TYPE: {
        const EMC_JOINT_SET_HOMING_PARAMS *p = (const EMC_JOINT_SET_HOMING_PARAMS *)cmd;
        out->joint = p->joint;
        out->home = p->home;
        out->home_offset = p->offset;
        out->home_final_vel = p->home_final_vel;
        out->search_vel = p->search_vel;
        out->latch_vel = p->latch_vel;
        out->use_index = p->use_index;
        out->encoder_does_not_reset = p->encoder_does_not_reset;
        out->ignore_limits = p->ignore_limits;
        out->is_shared = p->is_shared;
        out->home_sequence = p->home_sequence;
        out->volatile_home = p->volatile_home;
        out->locking_indexer = p->locking_indexer;
        out->absolute_encoder = p->absolute_encoder;
        break;
    }
    case EMC_JOINT_SET_FERROR_TYPE:
        out->joint = ((const EMC_JOINT_SET_FERROR *)cmd)->joint;
        out->ferror = ((const EMC_JOINT_SET_FERROR *)cmd)->ferror;
        break;
    case EMC_JOINT_SET_MIN_FERROR_TYPE:
        out->joint = ((const EMC_JOINT_SET_MIN_FERROR *)cmd)->joint;
        out->ferror = ((const EMC_JOINT_SET_MIN_FERROR *)cmd)->ferror;
        break;
    case EMC_JOINT_SET_MAX_POSITION_LIMIT_TYPE:
        out->joint = ((const EMC_JOINT_SET_MAX_POSITION_LIMIT *)cmd)->joint;
        out->limit = ((const EMC_JOINT_SET_MAX_POSITION_LIMIT *)cmd)->limit;
        break;
    case EMC_JOINT_SET_MIN_POSITION_LIMIT_TYPE:
        out->joint = ((const EMC_JOINT_SET_MIN_POSITION_LIMIT *)cmd)->joint;
        out->limit = ((const EMC_JOINT_SET_MIN_POSITION_LIMIT *)cmd)->limit;
        break;
    case EMC_JOINT_LOAD_COMP_TYPE: {
        const EMC_JOINT_LOAD_COMP *p = (const EMC_JOINT_LOAD_COMP *)cmd;
        out->joint = p->joint;
        out->str1 = p->file;
        out->comp_type = p->type;
        break;
    }
    case EMC_TRAJ_SET_SCALE_TYPE:
        out->scale = ((const EMC_TRAJ_SET_SCALE *)cmd)->scale;
        break;
    case EMC_TRAJ_SET_RAPID_SCALE_TYPE:
        out->scale = ((const EMC_TRAJ_SET_RAPID_SCALE *)cmd)->scale;
        break;
    case EMC_TRAJ_SET_MAX_VELOCITY_TYPE:
        out->velocity = ((const EMC_TRAJ_SET_MAX_VELOCITY *)cmd)->velocity;
        break;
    case EMC_TRAJ_SET_SPINDLE_SCALE_TYPE: {
        const EMC_TRAJ_SET_SPINDLE_SCALE *p = (const EMC_TRAJ_SET_SPINDLE_SCALE *)cmd;
        out->spindle = p->spindle;
        out->scale = p->scale;
        break;
    }
    case EMC_TRAJ_SET_FO_ENABLE_TYPE:
        out->mode = ((const EMC_TRAJ_SET_FO_ENABLE *)cmd)->mode;
        break;
    case EMC_TRAJ_SET_FH_ENABLE_TYPE:
        out->mode = ((const EMC_TRAJ_SET_FH_ENABLE *)cmd)->mode;
        break;
    case EMC_TRAJ_SET_SO_ENABLE_TYPE:
        out->mode = ((const EMC_TRAJ_SET_SO_ENABLE *)cmd)->mode;
        break;
    case EMC_TRAJ_SET_VELOCITY_TYPE: {
        const EMC_TRAJ_SET_VELOCITY *p = (const EMC_TRAJ_SET_VELOCITY *)cmd;
        out->velocity = p->velocity;
        out->ini_maxvel = p->ini_maxvel;
        break;
    }
    case EMC_TRAJ_SET_ACCELERATION_TYPE:
        out->acceleration = ((const EMC_TRAJ_SET_ACCELERATION *)cmd)->acceleration;
        break;
    case EMC_TRAJ_LINEAR_MOVE_TYPE: {
        const EMC_TRAJ_LINEAR_MOVE *p = (const EMC_TRAJ_LINEAR_MOVE *)cmd;
        copy_pose(out->pose1, p->end);
        out->move_type = p->type;
        out->vel = p->vel;
        out->ini_maxvel = p->ini_maxvel;
        out->acceleration = p->acc;
        out->indexer_jnum = p->indexer_jnum;
        break;
    }
    case EMC_TRAJ_CIRCULAR_MOVE_TYPE: {
        const EMC_TRAJ_CIRCULAR_MOVE *p = (const EMC_TRAJ_CIRCULAR_MOVE *)cmd;
        copy_pose(out->pose1, p->end);
        out->cart1[0] = p->center.x;
        out->cart1[1] = p->center.y;
        out->cart1[2] = p->center.z;
        out->cart2[0] = p->normal.x;
        out->cart2[1] = p->normal.y;
        out->cart2[2] = p->normal.z;
        out->turn = p->turn;
        out->move_type = p->type;
        out->vel = p->vel;
        out->ini_maxvel = p->ini_maxvel;
        out->acceleration = p->acc;
        break;
    }
    case EMC_TRAJ_DELAY_TYPE:
        out->delay = ((const EMC_TRAJ_DELAY *)cmd)->delay;
        break;
    case EMC_TRAJ_SET_TERM_COND_TYPE: {
        const EMC_TRAJ_SET_TERM_COND *p = (const EMC_TRAJ_SET_TERM_COND *)cmd;
        out->cond = p->cond;
        out->tolerance = p->tolerance;
        break;
    }
    case EMC_TRAJ_SET_SPINDLESYNC_TYPE: {
        const EMC_TRAJ_SET_SPINDLESYNC *p = (const EMC_TRAJ_SET_SPINDLESYNC *)cmd;
        out->spindle = p->spindle;
        out->feed_per_revolution = p->feed_per_revolution;
        out->velocity_mode = p->velocity_mode ? 1 : 0;
        break;
    }
    case EMC_TRAJ_SET_OFFSET_TYPE:
        copy_pose(out->pose1, ((const EMC_TRAJ_SET_OFFSET *)cmd)->offset);
        break;
    case EMC_TRAJ_SET_ROTATION_TYPE:
        out->rotation = ((const EMC_TRAJ_SET_ROTATION *)cmd)->rotation;
        break;
    case EMC_TRAJ_SET_G5X_TYPE: {
        const EMC_TRAJ_SET_G5X *p = (const EMC_TRAJ_SET_G5X *)cmd;
        out->g5x_index = p->g5x_index;
        copy_pose(out->pose1, p->origin);
        break;
    }
    case EMC_TRAJ_SET_G92_TYPE:
        copy_pose(out->pose1, ((const EMC_TRAJ_SET_G92 *)cmd)->origin);
        break;
    case EMC_TRAJ_PROBE_TYPE: {
        const EMC_TRAJ_PROBE *p = (const EMC_TRAJ_PROBE *)cmd;
        copy_pose(out->pose1, p->pos);
        out->move_type = p->type;
        out->vel = p->vel;
        out->ini_maxvel = p->ini_maxvel;
        out->acceleration = p->acc;
        out->probe_type = p->probe_type;
        break;
    }
    case EMC_TRAJ_RIGID_TAP_TYPE: {
        const EMC_TRAJ_RIGID_TAP *p = (const EMC_TRAJ_RIGID_TAP *)cmd;
        copy_pose(out->pose1, p->pos);
        out->vel = p->vel;
        out->ini_maxvel = p->ini_maxvel;
        out->acceleration = p->acc;
        out->scale = p->scale;
        break;
    }
    case EMC_TRAJ_SET_TELEOP_ENABLE_TYPE:
        out->enable = ((const EMC_TRAJ_SET_TELEOP_ENABLE *)cmd)->enable;
        break;
    case EMC_MOTION_SET_AOUT_TYPE: {
        const EMC_MOTION_SET_AOUT *p = (const EMC_MOTION_SET_AOUT *)cmd;
        out->index = p->index;
        out->start = p->start;
        out->end = p->end;
        out->now = p->now;
        break;
    }
    case EMC_MOTION_SET_DOUT_TYPE: {
        const EMC_MOTION_SET_DOUT *p = (const EMC_MOTION_SET_DOUT *)cmd;
        out->index = p->index;
        out->dout_start = p->start;
        out->dout_end = p->end;
        out->now = p->now;
        break;
    }
    case EMC_MOTION_ADAPTIVE_TYPE:
        out->adaptive_status = ((const EMC_MOTION_ADAPTIVE *)cmd)->status;
        break;
    case EMC_SET_DEBUG_TYPE:
        out->debug = ((const EMC_SET_DEBUG *)cmd)->debug;
        break;
    case EMC_AUX_INPUT_WAIT_TYPE: {
        const EMC_AUX_INPUT_WAIT *p = (const EMC_AUX_INPUT_WAIT *)cmd;
        out->index = p->index;
        out->input_type = p->input_type;
        out->wait_type = p->wait_type;
        out->timeout = p->timeout;
        break;
    }
    case EMC_SPINDLE_WAIT_ORIENT_COMPLETE_TYPE: {
        const EMC_SPINDLE_WAIT_ORIENT_COMPLETE *p =
            (const EMC_SPINDLE_WAIT_ORIENT_COMPLETE *)cmd;
        out->spindle = p->spindle;
        out->timeout = p->timeout;
        break;
    }
    case EMC_SPINDLE_SPEED_TYPE: {
        const EMC_SPINDLE_SPEED *p = (const EMC_SPINDLE_SPEED *)cmd;
        out->spindle = p->spindle;
        out->speed = p->speed;
        out->factor = p->factor;
        out->xoffset = p->xoffset;
        break;
    }
    case EMC_SPINDLE_ORIENT_TYPE: {
        const EMC_SPINDLE_ORIENT *p = (const EMC_SPINDLE_ORIENT *)cmd;
        out->spindle = p->spindle;
        out->orient_angle = p->orientation;
        out->mode = p->mode;
        break;
    }
    case EMC_SPINDLE_ON_TYPE: {
        const EMC_SPINDLE_ON *p = (const EMC_SPINDLE_ON *)cmd;
        out->spindle = p->spindle;
        out->speed = p->speed;
        out->factor = p->factor;
        out->xoffset = p->xoffset;
        out->wait_for_speed = p->wait_for_spindle_at_speed;
        break;
    }
    case EMC_SPINDLE_OFF_TYPE:
    case EMC_SPINDLE_BRAKE_RELEASE_TYPE:
    case EMC_SPINDLE_BRAKE_ENGAGE_TYPE:
    case EMC_SPINDLE_INCREASE_TYPE:
    case EMC_SPINDLE_DECREASE_TYPE:
    case EMC_SPINDLE_CONSTANT_TYPE:
        out->spindle = ((const EMC_SPINDLE_CMD_MSG *)cmd)->spindle;
        break;
    case EMC_TOOL_PREPARE_TYPE:
        out->tool = ((const EMC_TOOL_PREPARE *)cmd)->tool;
        break;
    case EMC_TOOL_LOAD_TOOL_TABLE_TYPE:
        out->str1 = ((const EMC_TOOL_LOAD_TOOL_TABLE *)cmd)->file;
        break;
    case EMC_TOOL_SET_OFFSET_TYPE: {
        const EMC_TOOL_SET_OFFSET *p = (const EMC_TOOL_SET_OFFSET *)cmd;
        out->pocket = p->pocket;
        out->toolno = p->toolno;
        copy_pose(out->pose1, p->offset);
        out->diameter = p->diameter;
        out->frontangle = p->frontangle;
        out->backangle = p->backangle;
        out->orientation = p->orientation;
        break;
    }
    case EMC_TOOL_SET_NUMBER_TYPE:
        out->tool = ((const EMC_TOOL_SET_NUMBER *)cmd)->tool;
        break;
    case EMC_TASK_SET_MODE_TYPE:
        out->mode = ((const EMC_TASK_SET_MODE *)cmd)->mode;
        break;
    case EMC_TASK_SET_STATE_TYPE:
        out->state = ((const EMC_TASK_SET_STATE *)cmd)->state;
        break;
    case EMC_TASK_PLAN_OPEN_TYPE:
        out->str1 = ((const EMC_TASK_PLAN_OPEN *)cmd)->file;
        break;
    case EMC_TASK_PLAN_EXECUTE_TYPE:
        out->str1 = ((const EMC_TASK_PLAN_EXECUTE *)cmd)->command;
        break;
    case EMC_TASK_PLAN_RUN_TYPE:
        out->line = ((const EMC_TASK_PLAN_RUN *)cmd)->line;
        break;
    case EMC_TASK_PLAN_SET_OPTIONAL_STOP_TYPE:
        out->state_bool = ((const EMC_TASK_PLAN_SET_OPTIONAL_STOP *)cmd)->state ? 1 : 0;
        break;
    case EMC_TASK_PLAN_SET_BLOCK_DELETE_TYPE:
        out->state_bool = ((const EMC_TASK_PLAN_SET_BLOCK_DELETE *)cmd)->state ? 1 : 0;
        break;
    default:
        break;
    }
}

extern "C" {
int task_rust_emc_operator_error(int id, const char *msg) {
    return emcOperatorError(id, "%s", msg ? msg : "");
}
int task_rust_emc_operator_text(int id, const char *msg) {
    return emcOperatorText(id, "%s", msg ? msg : "");
}
int task_rust_emc_operator_display(int id, const char *msg) {
    return emcOperatorDisplay(id, "%s", msg ? msg : "");
}
int task_rust_emc_operator_error_kind(int kind, const char *str) {
    switch (kind) {
    case 0:
        return emcOperatorError(0, _("Can't switch mode while mode is AUTO and interpreter is not IDLE"));
    case 1:
        return emcOperatorError(0, _("failed to close file"));
    case 2:
        return emcOperatorError(0, _("can't open %s"), str ? str : "");
    case 3:
        return emcOperatorError(0, _("Can't issue MDI command when not homed"));
    case 4:
        return emcOperatorError(0, _("Must be in MDI mode to issue MDI command"));
    case 5:
        return emcOperatorError(0, _("Can't run a program when not homed"));
    default:
        return 0;
    }
}
int task_rust_emc_system_cmd(const char *s) {
    char buf[512];
    rtapi_strxcpy(buf, s ? s : "");
    return emcSystemCmd(buf);
}
int task_rust_emc_joint_disable(int joint) { return emcJointDisable(joint); }
int task_rust_emc_joint_enable(int joint) { return emcJointEnable(joint); }
int task_rust_emc_joint_home(int joint) { return emcJointHome(joint); }
int task_rust_emc_joint_unhome(int joint) { return emcJointUnhome(joint); }
int task_rust_emc_joint_set_backlash(int joint, double backlash) {
    return emcJointSetBacklash(joint, backlash);
}
int task_rust_emc_joint_set_homing_params(
    int joint, double home, double offset, double home_vel, double search_vel,
    double latch_vel, int use_index, int encoder_does_not_reset, int ignore_limits,
    int is_shared, int home_sequence, int volatile_home, int locking_indexer,
    int absolute_encoder) {
    return emcJointSetHomingParams(joint, home, offset, home_vel, search_vel, latch_vel,
        use_index, encoder_does_not_reset, ignore_limits, is_shared, home_sequence,
        volatile_home, locking_indexer, absolute_encoder);
}
int task_rust_emc_joint_set_ferror(int joint, double ferror) {
    return emcJointSetFerror(joint, ferror);
}
int task_rust_emc_joint_set_min_ferror(int joint, double ferror) {
    return emcJointSetMinFerror(joint, ferror);
}
int task_rust_emc_joint_set_max_position_limit(int joint, double limit) {
    return emcJointSetMaxPositionLimit(joint, limit);
}
int task_rust_emc_joint_set_min_position_limit(int joint, double limit) {
    return emcJointSetMinPositionLimit(joint, limit);
}
int task_rust_emc_joint_halt(int joint) { return emcJointHalt(joint); }
int task_rust_emc_joint_override_limits(int joint) { return emcJointOverrideLimits(joint); }
int task_rust_emc_joint_load_comp(int joint, const char *file, int kind) {
    return emcJointLoadComp(joint, file, kind);
}
int task_rust_emc_jog_cont(int nr, double vel, int jjogmode) {
    return emcJogCont(nr, vel, jjogmode);
}
int task_rust_emc_jog_stop(int nr, int jjogmode) { return emcJogStop(nr, jjogmode); }
int task_rust_emc_jog_incr(int nr, double incr, double vel, int jjogmode) {
    return emcJogIncr(nr, incr, vel, jjogmode);
}
int task_rust_emc_jog_abs(int nr, double pos, double vel, int jjogmode) {
    return emcJogAbs(nr, pos, vel, jjogmode);
}
int task_rust_emc_traj_set_scale(double scale) { return emcTrajSetScale(scale); }
int task_rust_emc_traj_set_rapid_scale(double scale) { return emcTrajSetRapidScale(scale); }
int task_rust_emc_traj_set_max_velocity(double vel) { return emcTrajSetMaxVelocity(vel); }
int task_rust_emc_traj_set_spindle_scale(int spindle, double scale) {
    return emcTrajSetSpindleScale(spindle, scale);
}
int task_rust_emc_traj_set_fo_enable(int mode) {
    return emcTrajSetFOEnable((unsigned char)mode);
}
int task_rust_emc_traj_set_fh_enable(int mode) {
    return emcTrajSetFHEnable((unsigned char)mode);
}
int task_rust_emc_traj_set_so_enable(int mode) {
    return emcTrajSetSOEnable((unsigned char)mode);
}
int task_rust_emc_traj_set_velocity(double vel, double ini_maxvel) {
    return emcTrajSetVelocity(vel, ini_maxvel);
}
int task_rust_emc_traj_set_acceleration(double acc) {
    return emcTrajSetAcceleration(acc);
}
int task_rust_emc_traj_update_tag(void *cmd) {
    return emcTrajUpdateTag(((EMC_TRAJ_CMD_MSG *)cmd)->tag);
}
int task_rust_emc_traj_linear_move(const double *end9, int kind, double vel,
                                   double ini_maxvel, double acc, int indexer_jnum) {
    EmcPose end;
    end.tran.x = end9[0]; end.tran.y = end9[1]; end.tran.z = end9[2];
    end.a = end9[3]; end.b = end9[4]; end.c = end9[5];
    end.u = end9[6]; end.v = end9[7]; end.w = end9[8];
    return emcTrajLinearMove(end, kind, vel, ini_maxvel, acc, indexer_jnum);
}
int task_rust_emc_traj_circular_move(const double *end9, const double *center3,
                                     const double *normal3, int turn, int kind,
                                     double vel, double ini_maxvel, double acc) {
    EmcPose end;
    end.tran.x = end9[0]; end.tran.y = end9[1]; end.tran.z = end9[2];
    end.a = end9[3]; end.b = end9[4]; end.c = end9[5];
    end.u = end9[6]; end.v = end9[7]; end.w = end9[8];
    PM_CARTESIAN center, normal;
    center.x = center3[0]; center.y = center3[1]; center.z = center3[2];
    normal.x = normal3[0]; normal.y = normal3[1]; normal.z = normal3[2];
    return emcTrajCircularMove(end, center, normal, turn, kind, vel, ini_maxvel, acc);
}
int task_rust_emc_traj_pause(void) { return emcTrajPause(); }
int task_rust_emc_traj_resume(void) { return emcTrajResume(); }
int task_rust_emc_traj_abort(void) { return emcTrajAbort(); }
int task_rust_emc_traj_reverse(void) { return emcTrajReverse(); }
int task_rust_emc_traj_forward(void) { return emcTrajForward(); }
int task_rust_emc_traj_set_term_cond(int cond, double tolerance) {
    return emcTrajSetTermCond(cond, tolerance);
}
int task_rust_emc_traj_set_spindlesync(int spindle, double feed_per_revolution,
                                       int wait_for_index) {
    return emcTrajSetSpindleSync(spindle, feed_per_revolution, wait_for_index != 0);
}
int task_rust_emc_traj_set_offset(const double *offset9) {
    EmcPose offset;
    offset.tran.x = offset9[0]; offset.tran.y = offset9[1]; offset.tran.z = offset9[2];
    offset.a = offset9[3]; offset.b = offset9[4]; offset.c = offset9[5];
    offset.u = offset9[6]; offset.v = offset9[7]; offset.w = offset9[8];
    return emcTrajSetOffset(offset);
}
int task_rust_emc_traj_clear_probe_tripped_flag(void) {
    return emcTrajClearProbeTrippedFlag();
}
int task_rust_emc_traj_probe(const double *pos9, int kind, double vel,
                             double ini_maxvel, double acc, int probe_type) {
    EmcPose pos;
    pos.tran.x = pos9[0]; pos.tran.y = pos9[1]; pos.tran.z = pos9[2];
    pos.a = pos9[3]; pos.b = pos9[4]; pos.c = pos9[5];
    pos.u = pos9[6]; pos.v = pos9[7]; pos.w = pos9[8];
    return emcTrajProbe(pos, kind, vel, ini_maxvel, acc, (unsigned char)probe_type);
}
int task_rust_emc_traj_rigid_tap(const double *pos9, double vel, double ini_maxvel,
                                 double acc, double scale) {
    EmcPose pos;
    pos.tran.x = pos9[0]; pos.tran.y = pos9[1]; pos.tran.z = pos9[2];
    pos.a = pos9[3]; pos.b = pos9[4]; pos.c = pos9[5];
    pos.u = pos9[6]; pos.v = pos9[7]; pos.w = pos9[8];
    return emcTrajRigidTap(pos, vel, ini_maxvel, acc, scale);
}
int task_rust_emc_traj_set_mode(int mode) { return emcTrajSetMode(mode); }
int task_rust_emc_motion_set_aout(int index, double start, double end, int now) {
    return emcMotionSetAout((unsigned char)index, start, end, (unsigned char)now);
}
int task_rust_emc_motion_set_dout(int index, int start, int end, int now) {
    return emcMotionSetDout((unsigned char)index, (unsigned char)start,
                            (unsigned char)end, (unsigned char)now);
}
int task_rust_emc_traj_set_af_enable(int enable) {
    return emcTrajSetAFEnable((unsigned char)enable);
}
int task_rust_emc_io_set_debug(int debug) { return emcIoSetDebug(debug); }
int task_rust_emc_motion_set_debug(int debug) { return emcMotionSetDebug(debug); }
int task_rust_emc_spindle_speed(int spindle, double speed, double factor, double xoffset) {
    return emcSpindleSpeed(spindle, speed, factor, xoffset);
}
int task_rust_emc_spindle_orient(int spindle, double angle, int mode) {
    return emcSpindleOrient(spindle, angle, mode);
}
int task_rust_emc_spindle_on(int spindle, double speed, double factor, double xoffset,
                             int wait_for) {
    return emcSpindleOn(spindle, speed, factor, xoffset, wait_for);
}
int task_rust_emc_spindle_off(int spindle) { return emcSpindleOff(spindle); }
int task_rust_emc_spindle_brake_release(int spindle) { return emcSpindleBrakeRelease(spindle); }
int task_rust_emc_spindle_brake_engage(int spindle) { return emcSpindleBrakeEngage(spindle); }
int task_rust_emc_spindle_increase(int spindle) { return emcSpindleIncrease(spindle); }
int task_rust_emc_spindle_decrease(int spindle) { return emcSpindleDecrease(spindle); }
int task_rust_emc_spindle_constant(int spindle) { return emcSpindleConstant(spindle); }
int task_rust_emc_coolant_mist_on(void) { return emcCoolantMistOn(); }
int task_rust_emc_coolant_mist_off(void) { return emcCoolantMistOff(); }
int task_rust_emc_coolant_flood_on(void) { return emcCoolantFloodOn(); }
int task_rust_emc_coolant_flood_off(void) { return emcCoolantFloodOff(); }
int task_rust_emc_lube_on(void) { return emcLubeOn(); }
int task_rust_emc_lube_off(void) { return emcLubeOff(); }
int task_rust_emc_tool_prepare(int tool) { return emcToolPrepare(tool); }
int task_rust_emc_tool_start_change(void) { return emcToolStartChange(); }
int task_rust_emc_tool_load(void) { return emcToolLoad(); }
int task_rust_emc_tool_unload(void) { return emcToolUnload(); }
int task_rust_emc_tool_load_tool_table(const char *file) {
    return emcToolLoadToolTable(file);
}
int task_rust_emc_tool_set_offset(int pocket, int toolno, const double *offset9,
                                  double diameter, double frontangle, double backangle,
                                  int orientation) {
    EmcPose offset;
    offset.tran.x = offset9[0]; offset.tran.y = offset9[1]; offset.tran.z = offset9[2];
    offset.a = offset9[3]; offset.b = offset9[4]; offset.c = offset9[5];
    offset.u = offset9[6]; offset.v = offset9[7]; offset.w = offset9[8];
    return emcToolSetOffset(pocket, toolno, offset, diameter, frontangle, backangle,
                            orientation);
}
int task_rust_emc_tool_set_number(int number) { return emcToolSetNumber(number); }
int task_rust_emc_task_init(void) { return emcTaskInit(); }
int task_rust_emc_task_abort(void) { return emcTaskAbort(); }
int task_rust_emc_motion_abort(void) { return emcMotionAbort(); }
int task_rust_emc_task_state_restore(void) { return emcTaskStateRestore(); }
int task_rust_emc_io_abort(int reason) { return emcIoAbort(reason); }
int task_rust_emc_spindle_abort(int spindle) { return emcSpindleAbort(spindle); }
int task_rust_emc_abort_cleanup(int reason, const char *msg) {
    return emcAbortCleanup(reason, msg ? msg : "");
}
int task_rust_emc_task_set_mode(int mode) { return emcTaskSetMode(mode); }
int task_rust_emc_task_set_state(int state) { return emcTaskSetState(state); }
int task_rust_emc_plan_close(void) { return emcTaskPlanClose(); }
int task_rust_emc_plan_open(const char *file) { return emcTaskPlanOpen(file); }
int task_rust_emc_plan_execute(const char *command, int line) {
    return emcTaskPlanExecute(command, line);
}
int task_rust_emc_plan_level(void) { return emcTaskPlanLevel(); }
int task_rust_emc_plan_init(void) { return emcTaskPlanInit(); }
int task_rust_emc_plan_synch(void) { return emcTaskPlanSynch(); }
int task_rust_emc_plan_set_optional_stop(int state) {
    return emcTaskPlanSetOptionalStop(state != 0);
}
int task_rust_emc_plan_set_block_delete(int state) {
    return emcTaskPlanSetBlockDelete(state != 0);
}
int task_rust_emc_plan_set_wait(void) { return emcTaskPlanSetWait(); }
int task_rust_emc_plugin_call(void *cmd) {
    return emcPluginCall((EMC_EXEC_PLUGIN_CALL *)cmd);
}
int task_rust_emc_io_plugin_call(void *cmd) {
    return emcIoPluginCall((EMC_IO_PLUGIN_CALL *)cmd);
}
int task_rust_emc_all_homed(void) { return all_homed(); }
int task_rust_emc_optional_stop(void) { return GET_OPTIONAL_PROGRAM_STOP() ? 1 : 0; }
double task_rust_emc_now(void) { return etime(); }
void task_rust_emc_interp_list_clear(void) { interp_list.clear(); }
}
