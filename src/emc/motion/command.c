/********************************************************************
* Description: command.c
*   emcmotCommandhandler() takes commands passed from user space and
*   performs various functions based on the value in emcmotCommand->command.
*   For the full list, see the EMCMOT_COMMAND enum in motion.h
*
* pc says:
*
*   Most of the configs would be better off being passed via an ioctl
*   implementation leaving pure realtime data to be handled by
*   emcmotCommandHandler() - This would provide a small performance
*   increase on slower systems.
*
* jmk says:
*
*   Using commands to set config parameters is "undesirable", because
*   of the large amount of code needed for each parameter.  Today you
*   need to do the following to add a single new parameter called foo:
*
*   1)  Add a member 'foo' to the config or joint structure in motion.h
*   2)  Add a command 'EMCMOT_SET_FOO" to the cmd_code_t enum in motion.h
*   3)  Add a field to the command_t struct for the value used by
*       the set command (if there isn't already one that can be used.)
*   4)  Add routing to rust/motion/src/dispatch.rs and a C adapter to
*       handle the 'EMCMOT_SET_FOO' command.
*   5)  Write a function emcSetFoo() in taskintf.cc to issue the command.
*   6)  Add a prototype for emcSetFoo() to emc.hh
*   7)  Add code to iniaxis.cc (or one of the other inixxx.cc files) to
*       get the value from the INI file and call emcSetFoo().  (Note
*       that each parameter has about 16 lines of code, but the code
*       is identical except for variable/parameter names.)
*   8)  Add more code to iniaxis.cc to write the new value back out
*       to the INI file.
*   After all that, you have the abililty to get a number from the
*   INI file to a structure in shared memory where the motion controller
*   can actually use it.  However, if you want to manipulate that number
*   using NML, you have to do more:
*   9)  Add a #define EMC_SET_FOO_TYPE to emc.hh
*   10) Add a class definition for EMC_SET_FOO to emc.hh
*   11) Add a case to a giant switch statement in emctaskmain.cc to
*       call emcSetFoo() when the NML command is received.  (Actually
*       there are about 6 switch statements that need at least a
*       case label added.
*   12) Add cases to two giant switch statements in emc.cc, associated
*       with looking up and formatting the command.
*
*
*   Derived from a work by Fred Proctor & Will Shackleford
*
* Author:
* License: GPL Version 2
* System: Linux
*
* Copyright (c) 2004 All rights reserved.
********************************************************************/

#include <stddef.h>
#include <float.h>
#include "posemath.h"
#include "rtapi.h"
#include "rtapi_mutex.h"
#include "hal.h"
#include "motion.h"
#include "tp.h"
#include "mot_priv.h"
#include "motion_struct.h"
#include "rtapi_math.h"
#include "motion_types.h"
#include "homing.h"
#include "axis.h"

#include "tp_debug.h"

#define ABS(x) (((x) < 0) ? -(x) : (x))

// Mark strings for translation, but defer translation to userspace
#include "spindle_rust.h"
#include "joint_layout.h"
extern int motion_config_count(int, int, int);
extern double motion_config_override(double);
extern unsigned char motion_config_enable(unsigned char, unsigned char, int);
extern void motion_config_ferror(double *, double);
extern unsigned int motion_config_limit_override(EMCMOT_JOINT_FLAG *, unsigned int, int);
extern int motion_comp_append(emcmot_comp_t *, double, double, double);

#define _(s) (s)

extern int motion_num_spindles;

static int rehomeAll;

extern int motion_limits_ok(const emcmot_joint_t *, size_t, const RustJointFields *);
STATIC int limits_ok(void)
{
    return motion_limits_ok(joints, ALL_JOINTS, &rust_joint);
}

typedef struct { double min, max; } RustJogLimits;
typedef struct {
    double velocity, offset, acceleration, position;
    RustJogLimits limits;
    int kind, wheel_active, requires_unlock, both_limits_overridden;
} RustJogRequest;

extern RustJogLimits motion_jog_limits(double, double, double, int);
extern int motion_joint_jog(simple_tp_t *, EMCMOT_JOINT_FLAG *, int *, const RustJogRequest *);
extern void motion_joint_jog_abort(simple_tp_t *, EMCMOT_JOINT_FLAG *, int *, int *);

/* Jogs limits change, based on whether the machine is homed or
   or not.  If not homed, the limits are relative to the current
   position by +/- the full range of travel.  Once homed, they
   are absolute.

   homing api requires joint_num
*/
void refresh_jog_limits(emcmot_joint_t *joint, int joint_num)
{
    RustJogLimits limits = motion_jog_limits(
        joint->min_pos_limit, joint->max_pos_limit, joint->pos_fb, get_homed(joint_num));
    joint->min_jog_limit = limits.min;
    joint->max_jog_limit = limits.max;
}


/* legacy note:
   clearHomes() will clear the homed flags for joints that have moved
   since homing, outside coordinated control, for machines with no
   forward kinematics. This is used in conjunction with the rehomeAll
   flag, which is set for any coordinated move that in general will
   result in all joints moving. The flag is consulted whenever a joint
   is jogged in joint mode, so that either its flag can be cleared if
   no other joints have moved, or all have to be cleared.

   NOTE: dubious usefulness (inverse-only kins etc.)
*/
void clearHomes(int joint_num)
{
    int n;
    if (emcmotConfig->kinType == KINEMATICS_INVERSE_ONLY) {
	if (rehomeAll) {
	    for (n = 0; n < ALL_JOINTS; n++) {
                set_unhomed(n,emcmotStatus->motion_state);
	    }
	} else {
            set_unhomed(joint_num,emcmotStatus->motion_state);
	}
    }
}

void emcmotSetRotaryUnlock(int jnum, int unlock) {
    if (NULL == emcmot_hal_data->joint[jnum].unlock) {
        reportError(
        "emcmotSetRotaryUnlock(): No unlock pin configured for joint %d\n"
        "   Use motmod parameter: unlock_joints_mask=%X",
        jnum,1<<jnum);
        return;
    }
    *(emcmot_hal_data->joint[jnum].unlock) = unlock;
}

int emcmotGetRotaryIsUnlocked(int jnum) {
    static int gave_message = 0;
    if (NULL == emcmot_hal_data->joint[jnum].unlock) {
        if (!gave_message) {
            reportError(
            "emcmotGetRotaryUnlocked(): No unlock pin configured for joint %d\n"
            "   Use motmod parameter: unlock_joints_mask=%X'",
            jnum,1<<jnum);
        }
        gave_message = 1;
        return 0;
    }
    return *(emcmot_hal_data->joint[jnum].is_unlocked);
}

/*! \function emcmotDioWrite()

  sets or clears a HAL DIO pin,
  pins get exported at runtime

  index is valid from 0 to emcmotConfig->num_dio <= EMCMOT_MAX_DIO, defined in emcmotcfg.h

*/
void emcmotDioWrite(int index, char value)
{
    if ((index >= emcmotConfig->numDIO) || (index < 0)) {
	rtapi_print_msg(RTAPI_MSG_ERR, "ERROR: index out of range, %d not in [0..%d] (increase num_dio/EMCMOT_MAX_DIO=%d)\n", index, emcmotConfig->numDIO, EMCMOT_MAX_DIO);
    } else {
	if (value != 0) {
	    *(emcmot_hal_data->synch_do[index])=1;
	} else {
	    *(emcmot_hal_data->synch_do[index])=0;
	}
    }
}

/*! \function emcmotAioWrite()

  sets or clears a HAL AIO pin,
  pins get exported at runtime

  index is valid from 0 to emcmotConfig->num_aio <= EMCMOT_MAX_AIO, defined in emcmotcfg.h

*/
void emcmotAioWrite(int index, double value)
{
    if ((index >= emcmotConfig->numAIO) || (index < 0)) {
	rtapi_print_msg(RTAPI_MSG_ERR, "ERROR: index out of range, %d not in [0..%d] (increase num_aio/EMCMOT_MAX_AIO=%d)\n", index, emcmotConfig->numAIO, EMCMOT_MAX_AIO);
    } else {
        *(emcmot_hal_data->analog_output[index]) = value;
    }
}



/*
  emcmotCommandHandler() is called each main cycle to read the
  shared memory buffer

  This function runs with the emcmotCommand struct locked.
  */
typedef struct {
    unsigned char *status_head, *status_tail;
    const unsigned char *config_head;
    unsigned char *config_tail, *internal_head, *internal_tail;
    cmd_code_t *echo;
    int *sequence;
    cmd_status_t *status;
} RustCommandState;

typedef struct {
    int *enabling, *coordinating, *teleoperating;
    int enable_input, inverse_only, identity, all_homed;
} RustModeRequest;

_Static_assert(sizeof(cmd_code_t) == sizeof(int) && sizeof(cmd_status_t) == sizeof(int)
        && EMCMOT_COMMAND_OK == 0, "Rust command layout");
_Static_assert(EMCMOT_ENABLE == 2 && EMCMOT_DISABLE == 3 && EMCMOT_FREE == 9
        && EMCMOT_COORD == 10, "Rust mode command values");

extern void motion_command_cycle(const RustCommandState *, int, int, void *, long,
        int (*)(void *, long));
extern int motion_request_mode(const RustModeRequest *, int, void (*)(void));

static void command_abort_axis_jogs(void)
{
    axis_jog_abort_all(0);
}

static void command_request_mode(cmd_code_t code)
{
    const RustModeRequest request = {
        .enabling = &emcmotInternal->enabling,
        .coordinating = &emcmotInternal->coordinating,
        .teleoperating = &emcmotInternal->teleoperating,
        .enable_input = *emcmot_hal_data->enable,
        .inverse_only = emcmotConfig->kinType == KINEMATICS_INVERSE_ONLY,
        .identity = emcmotConfig->kinType == KINEMATICS_IDENTITY,
        .all_homed = code == EMCMOT_COORD && get_allhomed(),
    };
    switch (motion_request_mode(&request, code, command_abort_axis_jogs)) {
    case 1: reportError(_("can't enable motion, enable input is false")); break;
    case 2: reportError(_("all joints must be homed before going into coordinated mode")); break;
    }
}

typedef struct {
    EMCMOT_MOTION_FLAG *flags;
    int *paused, *stepping;
    const int *id;
    int *step_id;
    emcmot_joint_t *joints;
    size_t joint_count, joint_width, joint_flags, free_planner;
} RustRunState;

typedef struct {
    void (*pause)(void);
    void (*resume)(void);
    void (*set_direction)(int);
    void (*abort_trajectory)(void);
    void (*abort_axis_jogs)(void);
    int (*home_idle)(int);
    void (*cancel_home)(int);
} RustRunOps;

_Static_assert(EMCMOT_ABORT == 1 && EMCMOT_PAUSE == 4 && EMCMOT_REVERSE == 5
        && EMCMOT_FORWARD == 6 && EMCMOT_RESUME == 7 && EMCMOT_STEP == 8,
        "Rust run command values");
extern int motion_run_command(const RustRunState *, int, const RustRunOps *);

static void command_pause(void) { tpPause(&emcmotInternal->coord_tp); }
static void command_resume(void) { tpResume(&emcmotInternal->coord_tp); }
static void command_abort_trajectory(void) { tpAbort(&emcmotInternal->coord_tp); }
static void command_set_direction(int reverse)
{
    tpSetRunDir(&emcmotInternal->coord_tp, reverse ? TC_DIR_REVERSE : TC_DIR_FORWARD);
}
static int command_home_idle(int joint) { return get_home_is_idle(joint); }
static void command_cancel_home(int joint) { do_cancel_homing(joint); }

static void command_run(cmd_code_t code)
{
    static const RustRunOps ops = {
        .pause = command_pause,
        .resume = command_resume,
        .set_direction = command_set_direction,
        .abort_trajectory = command_abort_trajectory,
        .abort_axis_jogs = command_abort_axis_jogs,
        .home_idle = command_home_idle,
        .cancel_home = command_cancel_home,
    };
    const RustRunState state = {
        .flags = &emcmotStatus->motionFlag,
        .paused = &emcmotStatus->paused,
        .stepping = &emcmotStatus->stepping,
        .id = &emcmotStatus->id,
        .step_id = &emcmotInternal->idForStep,
        .joints = joints,
        .joint_count = ALL_JOINTS,
        .joint_width = sizeof(emcmot_joint_t),
        .joint_flags = offsetof(emcmot_joint_t, flag),
        .free_planner = offsetof(emcmot_joint_t, free_tp),
    };
    if (motion_run_command(&state, code, &ops) != 0) {
        reportError(_("MOTION: can't STEP while already executing"));
    }
}

enum { MOVE_LINE, MOVE_CIRCLE, MOVE_PROBE, MOVE_RIGID_TAP };
typedef struct {
    EMCMOT_MOTION_FLAG *flags;
    cmd_status_t *command_status;
    int *at_speed, *probing;
    unsigned char *probe_type;
    int *rehome_all;
} RustMoveState;

typedef struct {
    int kind, motion_type, spindle;
    unsigned char probe_type;
} RustMoveRequest;

typedef struct {
    int (*in_range)(int);
    int (*hard_limits_ok)(void);
    int (*probe_pin)(void);
    int (*css)(int);
    int (*enqueue)(int, int);
    void (*abort)(void);
    void (*report)(int, int, int);
} RustMoveOps;

_Static_assert(EMCMOT_COMMAND_INVALID_COMMAND == 2 && EMCMOT_COMMAND_INVALID_PARAMS == 3
        && EMCMOT_COMMAND_BAD_EXEC == 4 && EMC_MOTION_TYPE_FEED == 2
        && EMC_MOTION_TYPE_ARC == 3 && EMC_MOTION_TYPE_PROBING == 5, "Rust move command values");
_Static_assert(EMCMOT_MOTION_ENABLE_BIT == 0x0001 && EMCMOT_MOTION_COORD_BIT == 0x0004
        && EMCMOT_MOTION_ERROR_BIT == 0x0008 && EMCMOT_JOINT_ACTIVE_BIT == 0x0002
        && EMCMOT_JOINT_MAX_HARD_LIMIT_BIT == 0x0010 && EMCMOT_JOINT_MIN_HARD_LIMIT_BIT == 0x0020,
        "Rust move status flags");
extern void motion_admit_move(const RustMoveState *, const RustMoveRequest *, const RustMoveOps *);

typedef struct {
    double targets[9];
    int (*inverse)(const double *, double *);
    void (*constraints)(double *, int *);
    void (*report)(int, int, int, int);
    int line, kind;
} RustEndpoint;

extern int motion_endpoint(const emcmot_joint_t *, size_t, const RustJointFields *, const RustEndpoint *);

static int endpoint_inverse(const double *p, double *positions)
{
    const EmcPose target = {{p[0],p[1],p[2]},p[3],p[4],p[5],p[6],p[7],p[8]};
    return kinematicsInverse(&target, positions, &iflags, &fflags);
}

static void endpoint_report(int kind, int line, int index, int reason)
{
    static const char *const labels[] = {"Linear", "Circular", "Probe", "Rigid tap"};
    const char *type = labels[kind];
    if (reason == -1 || reason == 1) {
        reportError(_("%s move on line %d would exceed %c's %s limit"),
                type, line, "XYZABCUVW"[index], reason < 0 ? _("negative") : _("positive"));
    } else if (reason == 2) {
        reportError(_("%s move on line %d fails kinematicsInverse"), type, line);
    } else {
        if (reason & 16) reportError(_("%s move on line %d gave non-finite joint location on joint %d"), type, line, index);
        if (reason & 4) reportError(_("%s move on line %d would exceed joint %d's positive limit"), type, line, index);
        if (reason & 8) reportError(_("%s move on line %d would exceed joint %d's negative limit"), type, line, index);
    }
}

static int move_in_range(int kind)
{
    const EmcPose *p = &emcmotCommand->pos;
    const RustEndpoint request = {
        .targets = {p->tran.x, p->tran.y, p->tran.z, p->a, p->b, p->c, p->u, p->v, p->w},
        .inverse = endpoint_inverse, .constraints = axis_check_constraints,
        .report = endpoint_report, .line = emcmotCommand->id, .kind = kind,
    };
    return motion_endpoint(joints, ALL_JOINTS, &rust_joint, &request);
}

static int move_probe_pin(void) { return *emcmot_hal_data->probe_input; }

static int move_css(int spindle)
{
    return spindle >= 0 && spindle < emcmotConfig->numSpindles
        && emcmotStatus->spindle_status[spindle].css_factor != 0.;
}

static int move_enqueue(int kind, int wait)
{
    TP_STRUCT *tp = &emcmotInternal->coord_tp;
    const emcmot_command_t *cmd = emcmotCommand;
    unsigned char enables = emcmotStatus->enables_new;
    tpSetId(tp, cmd->id);
    switch (kind) {
    case MOVE_CIRCLE:
        return tpAddCircle(tp, cmd->pos, cmd->center, cmd->normal, cmd->turn,
                cmd->motion_type, cmd->vel, cmd->ini_maxvel, cmd->acc, enables, wait, cmd->tag);
    case MOVE_RIGID_TAP:
        return tpAddRigidTap(tp, cmd->pos, cmd->vel, cmd->ini_maxvel, cmd->acc, enables,
                cmd->scale, cmd->tag);
    default:
        return tpAddLine(tp, cmd->pos, cmd->motion_type, cmd->vel, cmd->ini_maxvel, cmd->acc,
                enables, wait, kind == MOVE_PROBE ? -1 : cmd->turn, cmd->tag);
    }
}

static void move_report(int kind, int reason, int detail)
{
    static const char *const labels[] = {"linear", "circular", "probe", "rigid tap"};
    const char *move = labels[kind];
    switch (reason) {
    case 1: reportError(_("need to be enabled, in coord mode for %s move"), move); break;
    case 2:
        if (kind == MOVE_LINE) reportError(_("invalid params in linear command"));
        break;
    case 3: reportError(_("can't do %s move with limits exceeded"), move); break;
    case 4: reportError(_("Probe is already tripped when starting G38.2 or G38.3 move")); break;
    case 5: reportError(_("Probe is already clear when starting G38.4 or G38.5 move")); break;
    case 6:
        if (kind == MOVE_PROBE) {
            reportError(_("can't add probe move"));
        } else {
            reportError(_("can't add %s move at line %d, error code %d"),
                    move, emcmotCommand->id, detail);
        }
        break;
    }
}

static void command_admit_move(int kind)
{
    static const RustMoveOps ops = {
        .in_range = move_in_range,
        .hard_limits_ok = limits_ok,
        .probe_pin = move_probe_pin,
        .css = move_css,
        .enqueue = move_enqueue,
        .abort = command_abort_trajectory,
        .report = move_report,
    };
    RustMoveState state = {
        .flags = &emcmotStatus->motionFlag,
        .command_status = &emcmotStatus->commandStatus,
        .at_speed = &emcmotStatus->atspeed_next_feed,
        .probing = &emcmotStatus->probing,
        .probe_type = &emcmotStatus->probe_type,
        .rehome_all = &rehomeAll,
    };
    const RustMoveRequest request = {
        .kind = kind,
        .motion_type = emcmotCommand->motion_type,
        .spindle = emcmotCommand->spindle,
        .probe_type = emcmotCommand->probe_type,
    };
    motion_admit_move(&state, &request, &ops);
}

static void command_joint_jog(emcmot_joint_t *joint, int joint_num, int kind)
{
    refresh_jog_limits(joint, joint_num);
    unsigned int mask = 3u << (2 * joint_num);
    const RustJogRequest request = {
        .velocity = emcmotCommand->vel,
        .offset = emcmotCommand->offset,
        .acceleration = joint->acc_limit,
        .position = joint->pos_cmd,
        .limits = {joint->min_jog_limit, joint->max_jog_limit},
        .kind = kind,
        .wheel_active = joint->wheel_jjog_active,
        .requires_unlock = get_home_needs_unlock_first(joint_num),
        .both_limits_overridden = (emcmotStatus->overrideLimitMask & mask) == mask,
    };
    int result = motion_joint_jog(&joint->free_tp, &joint->flag, &joint->kb_jjog_active, &request);
    switch (result) {
    case 1:
        if (kind != 2) axis_jog_abort_all(0);
        clearHomes(joint_num);
        break;
    case 2: reportError(_("Can't jog locking joint_num=%d"), joint_num); break;
    case 3: reportError(_("Invalid jog velocity or position for joint %d"), joint_num); break;
    case 4: reportError(_("Can't jog joint %d further past max hard limit."), joint_num); break;
    case 5: reportError(_("Can't jog joint %d further past min hard limit."), joint_num); break;
    case 6: reportError(_("Can't jog joint %d further past max soft limit."), joint_num); break;
    case 7: reportError(_("Can't jog joint %d further past min soft limit."), joint_num); break;
    }
}

static void command_spindle(int action,int first,int end)
{
    const RustSpindleCommand command = {
        .action = action,
        .speed = emcmotCommand->vel,
        .css_factor = emcmotCommand->ini_maxvel,
        .xoffset = emcmotCommand->acc,
        .state = emcmotCommand->state,
        .max_positive = emcmotCommand->maxLimit,
        .min_positive = emcmotCommand->min_pos_speed,
        .max_negative = emcmotCommand->max_neg_speed,
        .min_negative = emcmotCommand->minLimit,
        .home_search_velocity = emcmotCommand->search_vel,
        .home_sequence = emcmotCommand->home_sequence,
        .increment = emcmotCommand->offset,
        .scale = emcmotCommand->scale,
    };
    for (int n = first; n < end; ++n) {
        motion_spindle_command(&emcmotStatus->spindle_status[n], &command);
        if (action == SPINDLE_START || action == SPINDLE_STOP) {
            *emcmot_hal_data->spindle[n].spindle_locked = 0;
            *emcmot_hal_data->spindle[n].spindle_orient = 0;
        } else if (action == SPINDLE_ORIENT) {
            *emcmot_hal_data->spindle[n].spindle_on = 0;
            *emcmot_hal_data->spindle[n].spindle_orient_angle = emcmotCommand->orientation;
            *emcmot_hal_data->spindle[n].spindle_orient_mode = emcmotCommand->mode;
            *emcmot_hal_data->spindle[n].spindle_locked = 0;
            *emcmot_hal_data->spindle[n].spindle_orient = 1;
        }
    }
    if (action == SPINDLE_START) {
        emcmotStatus->atspeed_next_feed = emcmotCommand->wait_for_spindle_at_speed;
    }
}

// Rust owns command selection, range validation and interlocks. These
// adapters transfer command fields to the shared C ABI and device APIs.
typedef struct {
    int code, joint, axis, count, state, spindle, spindles, capacity;
    bool enabled, teleop, fault, homing, inhibit_home, inhibit_jog, now;
    double velocity, offset;
} Dispatch;

_Static_assert(EMCMOT_ABORT == 1, "command ABI: ABORT");
_Static_assert(EMCMOT_ENABLE == 2, "command ABI: ENABLE");
_Static_assert(EMCMOT_DISABLE == 3, "command ABI: DISABLE");
_Static_assert(EMCMOT_PAUSE == 4, "command ABI: PAUSE");
_Static_assert(EMCMOT_REVERSE == 5, "command ABI: REVERSE");
_Static_assert(EMCMOT_FORWARD == 6, "command ABI: FORWARD");
_Static_assert(EMCMOT_RESUME == 7, "command ABI: RESUME");
_Static_assert(EMCMOT_STEP == 8, "command ABI: STEP");
_Static_assert(EMCMOT_FREE == 9, "command ABI: FREE");
_Static_assert(EMCMOT_COORD == 10, "command ABI: COORD");
_Static_assert(EMCMOT_TELEOP == 11, "command ABI: TELEOP");
_Static_assert(EMCMOT_SPINDLE_SCALE == 12, "command ABI: SPINDLE_SCALE");
_Static_assert(EMCMOT_SS_ENABLE == 13, "command ABI: SS_ENABLE");
_Static_assert(EMCMOT_FEED_SCALE == 14, "command ABI: FEED_SCALE");
_Static_assert(EMCMOT_RAPID_SCALE == 15, "command ABI: RAPID_SCALE");
_Static_assert(EMCMOT_FS_ENABLE == 16, "command ABI: FS_ENABLE");
_Static_assert(EMCMOT_FH_ENABLE == 17, "command ABI: FH_ENABLE");
_Static_assert(EMCMOT_AF_ENABLE == 18, "command ABI: AF_ENABLE");
_Static_assert(EMCMOT_OVERRIDE_LIMITS == 19, "command ABI: OVERRIDE_LIMITS");
_Static_assert(EMCMOT_SET_LINE == 20, "command ABI: SET_LINE");
_Static_assert(EMCMOT_SET_CIRCLE == 21, "command ABI: SET_CIRCLE");
_Static_assert(EMCMOT_SET_TELEOP_VECTOR == 22, "command ABI: SET_TELEOP_VECTOR");
_Static_assert(EMCMOT_CLEAR_PROBE_FLAGS == 23, "command ABI: CLEAR_PROBE_FLAGS");
_Static_assert(EMCMOT_PROBE == 24, "command ABI: PROBE");
_Static_assert(EMCMOT_RIGID_TAP == 25, "command ABI: RIGID_TAP");
_Static_assert(EMCMOT_SET_VEL == 26, "command ABI: SET_VEL");
_Static_assert(EMCMOT_SET_VEL_LIMIT == 27, "command ABI: SET_VEL_LIMIT");
_Static_assert(EMCMOT_SET_ACC == 28, "command ABI: SET_ACC");
_Static_assert(EMCMOT_SET_TERM_COND == 29, "command ABI: SET_TERM_COND");
_Static_assert(EMCMOT_SET_NUM_JOINTS == 30, "command ABI: SET_NUM_JOINTS");
_Static_assert(EMCMOT_SET_NUM_SPINDLES == 31, "command ABI: SET_NUM_SPINDLES");
_Static_assert(EMCMOT_SET_WORLD_HOME == 32, "command ABI: SET_WORLD_HOME");
_Static_assert(EMCMOT_SET_DEBUG == 33, "command ABI: SET_DEBUG");
_Static_assert(EMCMOT_SET_DOUT == 34, "command ABI: SET_DOUT");
_Static_assert(EMCMOT_SET_AOUT == 35, "command ABI: SET_AOUT");
_Static_assert(EMCMOT_SET_SPINDLESYNC == 36, "command ABI: SET_SPINDLESYNC");
_Static_assert(EMCMOT_SPINDLE_ON == 37, "command ABI: SPINDLE_ON");
_Static_assert(EMCMOT_SPINDLE_OFF == 38, "command ABI: SPINDLE_OFF");
_Static_assert(EMCMOT_SPINDLE_INCREASE == 39, "command ABI: SPINDLE_INCREASE");
_Static_assert(EMCMOT_SPINDLE_DECREASE == 40, "command ABI: SPINDLE_DECREASE");
_Static_assert(EMCMOT_SPINDLE_BRAKE_ENGAGE == 41, "command ABI: SPINDLE_BRAKE_ENGAGE");
_Static_assert(EMCMOT_SPINDLE_BRAKE_RELEASE == 42, "command ABI: SPINDLE_BRAKE_RELEASE");
_Static_assert(EMCMOT_SPINDLE_ORIENT == 43, "command ABI: SPINDLE_ORIENT");
_Static_assert(EMCMOT_SET_OFFSET == 44, "command ABI: SET_OFFSET");
_Static_assert(EMCMOT_SET_MAX_FEED_OVERRIDE == 45, "command ABI: SET_MAX_FEED_OVERRIDE");
_Static_assert(EMCMOT_SETUP_ARC_BLENDS == 46, "command ABI: SETUP_ARC_BLENDS");
_Static_assert(EMCMOT_SET_PROBE_ERR_INHIBIT == 47, "command ABI: SET_PROBE_ERR_INHIBIT");
_Static_assert(EMCMOT_ENABLE_WATCHDOG == 48, "command ABI: ENABLE_WATCHDOG");
_Static_assert(EMCMOT_DISABLE_WATCHDOG == 49, "command ABI: DISABLE_WATCHDOG");
_Static_assert(EMCMOT_JOG_CONT == 50, "command ABI: JOG_CONT");
_Static_assert(EMCMOT_JOG_INCR == 51, "command ABI: JOG_INCR");
_Static_assert(EMCMOT_JOG_ABS == 52, "command ABI: JOG_ABS");
_Static_assert(EMCMOT_JOG_ABORT == 53, "command ABI: JOG_ABORT");
_Static_assert(EMCMOT_JOINT_ACTIVATE == 54, "command ABI: JOINT_ACTIVATE");
_Static_assert(EMCMOT_JOINT_DEACTIVATE == 55, "command ABI: JOINT_DEACTIVATE");
_Static_assert(EMCMOT_JOINT_ENABLE_AMPLIFIER == 56, "command ABI: JOINT_ENABLE_AMPLIFIER");
_Static_assert(EMCMOT_JOINT_DISABLE_AMPLIFIER == 57, "command ABI: JOINT_DISABLE_AMPLIFIER");
_Static_assert(EMCMOT_JOINT_HOME == 58, "command ABI: JOINT_HOME");
_Static_assert(EMCMOT_JOINT_UNHOME == 59, "command ABI: JOINT_UNHOME");
_Static_assert(EMCMOT_SET_JOINT_POSITION_LIMITS == 60, "command ABI: SET_JOINT_POSITION_LIMITS");
_Static_assert(EMCMOT_SET_JOINT_BACKLASH == 61, "command ABI: SET_JOINT_BACKLASH");
_Static_assert(EMCMOT_SET_JOINT_MIN_FERROR == 62, "command ABI: SET_JOINT_MIN_FERROR");
_Static_assert(EMCMOT_SET_JOINT_MAX_FERROR == 63, "command ABI: SET_JOINT_MAX_FERROR");
_Static_assert(EMCMOT_SET_JOINT_VEL_LIMIT == 64, "command ABI: SET_JOINT_VEL_LIMIT");
_Static_assert(EMCMOT_SET_JOINT_ACC_LIMIT == 65, "command ABI: SET_JOINT_ACC_LIMIT");
_Static_assert(EMCMOT_SET_JOINT_HOMING_PARAMS == 66, "command ABI: SET_JOINT_HOMING_PARAMS");
_Static_assert(EMCMOT_UPDATE_JOINT_HOMING_PARAMS == 67, "command ABI: UPDATE_JOINT_HOMING_PARAMS");
_Static_assert(EMCMOT_SET_JOINT_MOTOR_OFFSET == 68, "command ABI: SET_JOINT_MOTOR_OFFSET");
_Static_assert(EMCMOT_SET_JOINT_COMP == 69, "command ABI: SET_JOINT_COMP");
_Static_assert(EMCMOT_SET_AXIS_POSITION_LIMITS == 70, "command ABI: SET_AXIS_POSITION_LIMITS");
_Static_assert(EMCMOT_SET_AXIS_VEL_LIMIT == 71, "command ABI: SET_AXIS_VEL_LIMIT");
_Static_assert(EMCMOT_SET_AXIS_ACC_LIMIT == 72, "command ABI: SET_AXIS_ACC_LIMIT");
_Static_assert(EMCMOT_SET_AXIS_LOCKING_JOINT == 73, "command ABI: SET_AXIS_LOCKING_JOINT");
_Static_assert(EMCMOT_SET_SPINDLE_PARAMS == 74, "command ABI: SET_SPINDLE_PARAMS");

_Static_assert(EMCMOT_MOTION_DISABLED == 0 && EMCMOT_MOTION_FREE == 1
    && EMCMOT_MAX_AXIS == 9 && EMCMOT_MAX_JOINTS == 16, "Rust command bounds");

static void apply_set_num_joints(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    ALL_JOINTS = motion_config_count(cmd->joint, EMCMOT_MAX_JOINTS, ALL_JOINTS);
}

static void apply_set_num_spindles(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    int capacity = motion_num_spindles < EMCMOT_MAX_SPINDLES
            ? motion_num_spindles : EMCMOT_MAX_SPINDLES;
    int count = motion_config_count(cmd->spindle, capacity, 0);
    if (count == 0) {
        reportError(_("Requested %d spindles, using the %d configured spindles"),
                cmd->spindle, capacity);
        count = capacity;
    }
    emcmotConfig->numSpindles = count;
}

static void apply_set_world_home(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    emcmotStatus->world_home = cmd->pos;
}

static void apply_set_joint_homing_params(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    set_joint_homing_params(cmd->joint, cmd->offset, cmd->home, cmd->home_final_vel,
            cmd->search_vel, cmd->latch_vel, cmd->flags, cmd->home_sequence, cmd->volatile_home);
}

static void apply_update_joint_homing_params(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    update_joint_homing_params(cmd->joint, cmd->offset, cmd->home, cmd->home_sequence);
}

static void apply_override_limits(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    emcmotStatus->overrideLimitMask = 0;
    emcmotInternal->overriding = 0;
    for (int j = 0; j < ALL_JOINTS; j++) {
        emcmotStatus->overrideLimitMask |= motion_config_limit_override(
                &joints[j].flag, j, cmd->joint >= 0);
    }
}

static void apply_set_joint_motor_offset(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    emcmot_joint_t *joint = &joints[cmd->joint];
    joint->motor_offset = cmd->motor_offset;
}

static void apply_set_joint_position_limits(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    emcmot_joint_t *joint = &joints[cmd->joint];
    joint->min_pos_limit = cmd->minLimit;
    joint->max_pos_limit = cmd->maxLimit;
}

static void apply_set_joint_backlash(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    emcmot_joint_t *joint = &joints[cmd->joint];
    joint->backlash = cmd->backlash;
}

static void apply_set_joint_max_ferror(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    emcmot_joint_t *joint = &joints[cmd->joint];
    motion_config_ferror(&joint->max_ferror, cmd->maxFerror);
}

static void apply_set_joint_min_ferror(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    emcmot_joint_t *joint = &joints[cmd->joint];
    motion_config_ferror(&joint->min_ferror, cmd->minFerror);
}

static void apply_set_term_cond(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    tpSetTermCond(&emcmotInternal->coord_tp, cmd->termCond, cmd->tolerance);
}

static void apply_set_spindlesync(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    tpSetSpindleSync(&emcmotInternal->coord_tp, cmd->spindle, cmd->spindlesync, cmd->flags);
}

static void apply_set_vel(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    emcmotStatus->vel = cmd->vel;
    tpSetVmax(&emcmotInternal->coord_tp, emcmotStatus->vel, cmd->ini_maxvel);
}

static void apply_set_vel_limit(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    emcmotConfig->limitVel = cmd->vel;
    tpSetVlimit(&emcmotInternal->coord_tp, emcmotConfig->limitVel);
}

static void apply_set_joint_vel_limit(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    emcmot_joint_t *joint = &joints[cmd->joint];
    joint->vel_limit = cmd->vel;
}

static void apply_set_joint_acc_limit(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    emcmot_joint_t *joint = &joints[cmd->joint];
    joint->acc_limit = cmd->acc;
}

static void apply_set_acc(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    emcmotStatus->acc = cmd->acc;
    tpSetAmax(&emcmotInternal->coord_tp, emcmotStatus->acc);
}

static void apply_feed_scale(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    emcmotStatus->feed_scale = motion_config_override(cmd->scale);
}

static void apply_rapid_scale(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    emcmotStatus->rapid_scale = motion_config_override(cmd->scale);
}

static void apply_fs_enable(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    emcmotStatus->enables_new = motion_config_enable(
            emcmotStatus->enables_new, FS_ENABLED, cmd->mode);
}

static void apply_fh_enable(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    emcmotStatus->enables_new = motion_config_enable(
            emcmotStatus->enables_new, FH_ENABLED, cmd->mode);
}

static void apply_ss_enable(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    emcmotStatus->enables_new = motion_config_enable(
            emcmotStatus->enables_new, SS_ENABLED, cmd->mode);
}

static void apply_af_enable(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    emcmotStatus->enables_new = motion_config_enable(
            emcmotStatus->enables_new, AF_ENABLED, cmd->flags);
}

static void apply_joint_activate(void)
{
    SET_JOINT_ACTIVE_FLAG(&joints[emcmotCommand->joint], 1);
}

static void apply_joint_deactivate(void)
{
    SET_JOINT_ACTIVE_FLAG(&joints[emcmotCommand->joint], 0);
}

static void apply_clear_probe_flags(void)
{
    emcmotStatus->probing = 0;
    emcmotStatus->probeTripped = 0;
}

static void apply_set_debug(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    emcmotConfig->debug = cmd->debug;
}

static void apply_set_joint_comp(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    emcmot_joint_t *joint = &joints[cmd->joint];
    int result = motion_comp_append(&joint->comp, cmd->comp_nominal,
            cmd->comp_forward, cmd->comp_reverse);
    if (result == 1) {
        reportError(_("joint %d: too many compensation entries"), cmd->joint);
    } else if (result == 2) {
        reportError(_("joint %d: invalid compensation entry"), cmd->joint);
    }
}

static void apply_set_offset(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    emcmotStatus->tool_offset = cmd->tool_offset;
}

static void apply_set_axis_position_limits(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    axis_set_min_pos_limit(cmd->axis, cmd->minLimit);
    axis_set_max_pos_limit(cmd->axis, cmd->maxLimit);
}

static void apply_set_axis_vel_limit(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    axis_set_vel_limit(cmd->axis, cmd->vel);
    axis_set_ext_offset_vel_limit(cmd->axis, cmd->ext_offset_vel);
}

static void apply_set_axis_acc_limit(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    axis_set_acc_limit(cmd->axis, cmd->acc);
    axis_set_ext_offset_acc_limit(cmd->axis, cmd->ext_offset_acc);
}

static void apply_set_axis_locking_joint(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    axis_set_locking_joint(cmd->axis, cmd->joint);
}

static void apply_set_max_feed_override(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    emcmotConfig->maxFeedScale = cmd->maxFeedScale;
}

static void apply_setup_arc_blends(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    emcmotConfig->arcBlendEnable = cmd->arcBlendEnable;
    emcmotConfig->arcBlendFallbackEnable = cmd->arcBlendFallbackEnable;
    emcmotConfig->arcBlendOptDepth = cmd->arcBlendOptDepth;
    emcmotConfig->arcBlendGapCycles = cmd->arcBlendGapCycles;
    emcmotConfig->arcBlendRampFreq = cmd->arcBlendRampFreq;
    emcmotConfig->arcBlendTangentKinkRatio = cmd->arcBlendTangentKinkRatio;
}

static void apply_set_probe_err_inhibit(void)
{
    const emcmot_command_t *cmd = emcmotCommand;
    emcmotConfig->inhibit_probe_jog_error = cmd->probe_jog_err_inhibit;
    emcmotConfig->inhibit_probe_home_error = cmd->probe_home_err_inhibit;
}

static void apply_home(void) { do_home_joint(emcmotCommand->joint); }
static void apply_unhome(void) { set_unhomed(emcmotCommand->joint,emcmotStatus->motion_state); }
static void apply_mode(void) { command_request_mode(emcmotCommand->command); }
static void apply_run(void) { command_run(emcmotCommand->command); }
static void apply_aout(void) { emcmotAioWrite(emcmotCommand->out,emcmotCommand->minLimit); }
static void apply_dout(void) { emcmotDioWrite(emcmotCommand->out,emcmotCommand->start); }
static void queue_aout(void) {
    tpSetAout(&emcmotInternal->coord_tp,emcmotCommand->out,emcmotCommand->minLimit,emcmotCommand->maxLimit);
}
static void queue_dout(void) {
    tpSetDout(&emcmotInternal->coord_tp,emcmotCommand->out,emcmotCommand->start,emcmotCommand->end);
}
static void stop_joint_planners(void) {
    motion_stop_joints(joints, ALL_JOINTS, &rust_joint, false, false);
}
static void jog_joint(int j,int kind) { command_joint_jog(&joints[j],j,kind); }
static void stop_joint(int j) {
    emcmot_joint_t *joint=&joints[j];
    motion_joint_jog_abort(&joint->free_tp,&joint->flag,&joint->kb_jjog_active,&joint->wheel_jjog_active);
}
static void stop_axis(int a) { axis_jog_abort(a,0); }

static void dispatch_error(int reason, int j)
{
    switch (reason) {
    case 1: reportError(_("must be in joint mode to home")); break;
    case 2: reportError(_("Homing denied by motion.homing-inhibit joint=%d"),j); break;
    case 3: reportError(_("must be in joint mode or disabled to unhome")); break;
    case 4: reportError(_("Invalid joint number %d"),j); break;
    case 5: reportError(_("Invalid teleop axis %d"),emcmotCommand->axis); break;
    case 6: reportError(_("Cannot jog a locking indexer AXIS_%c"),"XYZABCUVW"[emcmotCommand->axis]); break;
    case 7: reportError(_("Cannot jog joint %d because home_sequence is synchronized (%d)"),j,get_home_sequence(j)); break;
    case 8: reportError(_("Can't jog joint when not enabled.")); break;
    case 9: reportError(_("Cannot jog while jog-inhibit is active.")); break;
    case 10: reportError(_("Can't jog any joints while homing.")); break;
    case 11: reportError(_("Invalid spindle number %d"),emcmotCommand->spindle);
             emcmotStatus->commandStatus=EMCMOT_COMMAND_INVALID_COMMAND; break;
    default: reportError(_("unrecognized command %d"),emcmotCommand->command);
             emcmotStatus->commandStatus=EMCMOT_COMMAND_UNKNOWN_COMMAND;
    }
}
static void mark_joint_error(int j) { SET_JOINT_ERROR_FLAG(&joints[j],1); }
typedef struct {
    void (*apply_set_num_joints)(void);
    void (*apply_set_num_spindles)(void);
    void (*apply_set_world_home)(void);
    void (*apply_set_joint_homing_params)(void);
    void (*apply_update_joint_homing_params)(void);
    void (*apply_override_limits)(void);
    void (*apply_set_joint_motor_offset)(void);
    void (*apply_set_joint_position_limits)(void);
    void (*apply_set_joint_backlash)(void);
    void (*apply_set_joint_max_ferror)(void);
    void (*apply_set_joint_min_ferror)(void);
    void (*apply_set_term_cond)(void);
    void (*apply_set_spindlesync)(void);
    void (*apply_set_vel)(void);
    void (*apply_set_vel_limit)(void);
    void (*apply_set_joint_vel_limit)(void);
    void (*apply_set_joint_acc_limit)(void);
    void (*apply_set_acc)(void);
    void (*apply_feed_scale)(void);
    void (*apply_rapid_scale)(void);
    void (*apply_fs_enable)(void);
    void (*apply_fh_enable)(void);
    void (*apply_ss_enable)(void);
    void (*apply_af_enable)(void);
    void (*apply_joint_activate)(void);
    void (*apply_joint_deactivate)(void);
    void (*apply_clear_probe_flags)(void);
    void (*apply_set_debug)(void);
    void (*apply_set_joint_comp)(void);
    void (*apply_set_offset)(void);
    void (*apply_set_axis_position_limits)(void);
    void (*apply_set_axis_vel_limit)(void);
    void (*apply_set_axis_acc_limit)(void);
    void (*apply_set_axis_locking_joint)(void);
    void (*apply_set_max_feed_override)(void);
    void (*apply_setup_arc_blends)(void);
    void (*apply_set_probe_err_inhibit)(void);
    void (*apply_home)(void);
    void (*apply_unhome)(void);
    void (*apply_mode)(void);
    void (*apply_run)(void);
    void (*apply_aout)(void);
    void (*apply_dout)(void);
    void (*queue_aout)(void);
    void (*queue_dout)(void);
    void (*stop_joint_planners)(void);
    void (*switch_to_teleop_mode)(void);
    void (*emcmot_config_change)(void);
    int (*locking_joint)(int);
    bool (*synchronized)(int), (*idle)(int);
    void (*cancel)(int), (*joint_error)(int), (*stop_joint)(int), (*stop_axis)(int);
    void (*jog)(int,int), (*error)(int,int), (*move)(int), (*spindle)(int,int,int);
    void (*cont)(int,double,long), (*incr)(int,double,double,long), (*absolute)(int,double,double);
} DispatchOps;

extern void motion_dispatch(const Dispatch *, long, const DispatchOps *);
static int dispatch_motion_command(void *arg, long servo_period)
{
    static const DispatchOps ops = {
        .apply_set_num_joints = apply_set_num_joints,
        .apply_set_num_spindles = apply_set_num_spindles,
        .apply_set_world_home = apply_set_world_home,
        .apply_set_joint_homing_params = apply_set_joint_homing_params,
        .apply_update_joint_homing_params = apply_update_joint_homing_params,
        .apply_override_limits = apply_override_limits,
        .apply_set_joint_motor_offset = apply_set_joint_motor_offset,
        .apply_set_joint_position_limits = apply_set_joint_position_limits,
        .apply_set_joint_backlash = apply_set_joint_backlash,
        .apply_set_joint_max_ferror = apply_set_joint_max_ferror,
        .apply_set_joint_min_ferror = apply_set_joint_min_ferror,
        .apply_set_term_cond = apply_set_term_cond,
        .apply_set_spindlesync = apply_set_spindlesync,
        .apply_set_vel = apply_set_vel,
        .apply_set_vel_limit = apply_set_vel_limit,
        .apply_set_joint_vel_limit = apply_set_joint_vel_limit,
        .apply_set_joint_acc_limit = apply_set_joint_acc_limit,
        .apply_set_acc = apply_set_acc,
        .apply_feed_scale = apply_feed_scale,
        .apply_rapid_scale = apply_rapid_scale,
        .apply_fs_enable = apply_fs_enable,
        .apply_fh_enable = apply_fh_enable,
        .apply_ss_enable = apply_ss_enable,
        .apply_af_enable = apply_af_enable,
        .apply_joint_activate = apply_joint_activate,
        .apply_joint_deactivate = apply_joint_deactivate,
        .apply_clear_probe_flags = apply_clear_probe_flags,
        .apply_set_debug = apply_set_debug,
        .apply_set_joint_comp = apply_set_joint_comp,
        .apply_set_offset = apply_set_offset,
        .apply_set_axis_position_limits = apply_set_axis_position_limits,
        .apply_set_axis_vel_limit = apply_set_axis_vel_limit,
        .apply_set_axis_acc_limit = apply_set_axis_acc_limit,
        .apply_set_axis_locking_joint = apply_set_axis_locking_joint,
        .apply_set_max_feed_override = apply_set_max_feed_override,
        .apply_setup_arc_blends = apply_setup_arc_blends,
        .apply_set_probe_err_inhibit = apply_set_probe_err_inhibit,
        .apply_home = apply_home,
        .apply_unhome = apply_unhome,
        .apply_mode = apply_mode,
        .apply_run = apply_run,
        .apply_aout = apply_aout,
        .apply_dout = apply_dout,
        .queue_aout = queue_aout,
        .queue_dout = queue_dout,
        .stop_joint_planners = stop_joint_planners,
        .switch_to_teleop_mode = switch_to_teleop_mode,
        .emcmot_config_change = emcmot_config_change,
        .locking_joint = axis_get_locking_joint, .synchronized = get_home_is_synchronized,
        .idle = get_home_is_idle, .cancel = do_cancel_homing, .joint_error = mark_joint_error,
        .stop_joint = stop_joint, .stop_axis = stop_axis, .jog = jog_joint, .error = dispatch_error,
        .move = command_admit_move, .spindle = command_spindle,
        .cont = axis_jog_cont, .incr = axis_jog_incr, .absolute = axis_jog_abs,
    };
    const emcmot_command_t *cmd = emcmotCommand;
    const Dispatch request = {
        .code = cmd->command, .joint = cmd->joint, .axis = cmd->axis, .count = ALL_JOINTS,
        .state = emcmotStatus->motion_state, .spindle = cmd->spindle,
        .spindles = emcmotConfig->numSpindles, .capacity = motion_num_spindles,
        .enabled = GET_MOTION_ENABLE_FLAG(), .teleop = GET_MOTION_TELEOP_FLAG(),
        .fault = GET_MOTION_ERROR_FLAG(), .homing = get_homing_is_active(),
        .inhibit_home = *emcmot_hal_data->homing_inhibit,
        .inhibit_jog = *emcmot_hal_data->jog_inhibit, .now = cmd->now,
        .velocity = cmd->vel, .offset = cmd->offset,
    };
    motion_dispatch(&request,servo_period,&ops);
    return 1;
}

void emcmotCommandHandler_locked(void *arg, long servo_period)
{
    const RustCommandState state = {
        .status_head = &emcmotStatus->head,
        .status_tail = &emcmotStatus->tail,
        .config_head = &emcmotConfig->head,
        .config_tail = &emcmotConfig->tail,
        .internal_head = &emcmotInternal->head,
        .internal_tail = &emcmotInternal->tail,
        .echo = &emcmotStatus->commandEcho,
        .sequence = &emcmotStatus->commandNumEcho,
        .status = &emcmotStatus->commandStatus,
    };
    motion_command_cycle(&state, emcmotCommand->command, emcmotCommand->commandNum,
            arg, servo_period, dispatch_motion_command);
}


void emcmotCommandHandler(void *arg, long servo_period) {
    if (rtapi_mutex_try(&emcmotStruct->command_mutex) != 0) {
        // Failed to take the mutex, because it is held by Task.
        // This means Task is in the process of updating the command.
        // Give up for now, and try again on the next invocation.
        return;
    }
    emcmotCommandHandler_locked(arg, servo_period);
    rtapi_mutex_give(&emcmotStruct->command_mutex);
}
