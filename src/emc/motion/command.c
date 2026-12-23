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
*   4)  Add a case to the giant switch statement in command.c to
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
extern int motion_config_count(int, int, int);
extern double motion_config_override(double);
extern unsigned char motion_config_enable(unsigned char, unsigned char, int);
extern void motion_config_ferror(double *, double);
extern unsigned int motion_config_limit_override(EMCMOT_JOINT_FLAG *, unsigned int, int);
extern int motion_comp_append(emcmot_comp_t *, double, double, double);

#define _(s) (s)

extern int motion_num_spindles;

static int rehomeAll;

extern int motion_joint_hard_limit(EMCMOT_JOINT_FLAG);
extern int motion_joint_endpoint(EMCMOT_JOINT_FLAG, double, double, double);

/* limits_ok() returns 1 if none of the hard limits are set,
   0 if any are set. Called on a linear and circular move. */
STATIC int limits_ok(void)
{
    int joint_num;
    emcmot_joint_t *joint;

    for (joint_num = 0; joint_num < ALL_JOINTS; joint_num++) {
	/* point to joint data */
	joint = &joints[joint_num];
        if (motion_joint_hard_limit(joint->flag)) {
            return 0;
        }
    }

    return 1;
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


/* inRange() returns non-zero if the position lies within the joint
   limits, or 0 if not.  It also reports an error for each joint limit
   violation.  It's possible to get more than one violation per move. */
STATIC int inRange(EmcPose pos, int id, char *move_type)
{
    double joint_pos[EMCMOT_MAX_JOINTS];
    int joint_num, axis_num;
    emcmot_joint_t *joint;
    int in_range = 1;
    int failing_axes[EMCMOT_MAX_AXIS];
    double targets[EMCMOT_MAX_AXIS];
    const char axis_letters[] = "XYZABCUVW";

    if (EMCMOT_MAX_AXIS != 9) {
        rtapi_print_msg(RTAPI_MSG_ERR, "BUG: %s(): invalid number of axes defined", __func__);
    } else {
        targets[0] = pos.tran.x;
        targets[1] = pos.tran.y;
        targets[2] = pos.tran.z;
        targets[3] = pos.a;
        targets[4] = pos.b;
        targets[5] = pos.c;
        targets[6] = pos.u;
        targets[7] = pos.v;
        targets[8] = pos.w;
        axis_check_constraints(targets, failing_axes);
        for (axis_num = 0; axis_num < EMCMOT_MAX_AXIS; axis_num += 1) {
            if (failing_axes[axis_num] == -1) {
                reportError(_("%s move on line %d would exceed %c's %s limit"),
                                move_type, id, axis_letters[axis_num], _("negative"));
                in_range = 0;
            }
            if (failing_axes[axis_num] == 1) {
                reportError(_("%s move on line %d would exceed %c's %s limit"),
                                move_type, id, axis_letters[axis_num], _("positive"));
                in_range = 0;
            }
        }
    }

    /* Now, check that the endpoint puts the joints within their limits too */

    /* fill in all joints with 0 */
    for (joint_num = 0; joint_num < ALL_JOINTS; joint_num++) {
        joint = &joints[joint_num];
        joint_pos[joint_num] = joint->pos_cmd;
    }

    /* now fill in with real values, for joints that are used */
    if (kinematicsInverse(&pos, joint_pos, &iflags, &fflags) != 0)
    {
	reportError(_("%s move on line %d fails kinematicsInverse"),
		    move_type, id);
	return 0;
    }

    for (joint_num = 0; joint_num < ALL_JOINTS; joint_num++) {
	/* point to joint data */
	joint = &joints[joint_num];

        int violations = motion_joint_endpoint(joint->flag, joint_pos[joint_num],
                joint->min_pos_limit, joint->max_pos_limit);
        if (violations) {
            in_range = 0;
        }
        if (violations & 4) {
            reportError(_("%s move on line %d gave non-finite joint location on joint %d"),
                    move_type, id, joint_num);
        }
        if (violations & 1) {
            reportError(_("%s move on line %d would exceed joint %d's positive limit"),
                    move_type, id, joint_num);
        }
        if (violations & 2) {
            reportError(_("%s move on line %d would exceed joint %d's negative limit"),
                    move_type, id, joint_num);
        }
    }
    return in_range;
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

static int move_in_range(int kind)
{
    static char *const labels[] = {"Linear", "Circular", "Probe", "Rigid tap"};
    return inRange(emcmotCommand->pos, emcmotCommand->id, labels[kind]);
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

static void command_spindle(int action)
{
    int selected = emcmotCommand->spindle;
    int broadcast = action != SPINDLE_CONFIG && action != SPINDLE_OVERRIDE && selected == -1;
    if (!broadcast && (selected < 0 || selected >= emcmotConfig->numSpindles)) {
        reportError(_("Invalid spindle number %d"), selected);
        emcmotStatus->commandStatus = EMCMOT_COMMAND_INVALID_COMMAND;
        return;
    }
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
    int first = broadcast ? 0 : selected;
    int end = broadcast ? motion_num_spindles : selected + 1;
    if (action == SPINDLE_ORIENT && end > emcmotConfig->numSpindles) {
        end = emcmotConfig->numSpindles;
    }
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

static int dispatch_motion_command(void *arg, long servo_period)
{
    int joint_num;
    emcmot_joint_t *joint;
    int abort = 0;
    char* emsg = "";

    {
	/* ...and process command */

        joint = 0;
        joint_num = emcmotCommand->joint;

//-----------------------------------------------------------------------------
// joints_axes test for unexpected conditions
// example: non-cooperating guis
// example: attempt to jog locking indexer axis letter
        if (   emcmotCommand->command == EMCMOT_JOG_CONT
            || emcmotCommand->command == EMCMOT_JOG_INCR
            || emcmotCommand->command == EMCMOT_JOG_ABS
           ) {
           if (GET_MOTION_TELEOP_FLAG() && (emcmotCommand->axis < 0)) {
               emsg = "command.com teleop: unexpected negative axis_num";
               if (joint_num >= 0) {
                   emsg = "Mode is TELEOP, cannot jog joint";
               }
               abort = 1;
           }
           if (!GET_MOTION_TELEOP_FLAG() && joint_num < 0) {
               emsg = "command.com !teleop: unexpected negative joint_num";
               if (emcmotCommand->axis >= 0) {
                   emsg = "Mode is NOT TELEOP, cannot jog axis coordinate";
               }
               abort = 1;
           }
           if (   !GET_MOTION_TELEOP_FLAG()
               && (joint_num >= ALL_JOINTS || joint_num <  0)
              ) {
               rtapi_print_msg(RTAPI_MSG_ERR,
                    "Joint jog requested for undefined joint number=%d (min=0,max=%d)",
                    joint_num,ALL_JOINTS-1);
               return 0;
           }
           if (GET_MOTION_TELEOP_FLAG()) {
                if ( (emcmotCommand->axis >= 0) && (axis_get_locking_joint(emcmotCommand->axis) >= 0) ) {
                    rtapi_print_msg(RTAPI_MSG_ERR,
                    "Cannot jog a locking indexer AXIS_%c,joint_num=%d\n",
                    "XYZABCUVW"[emcmotCommand->axis], axis_get_locking_joint(emcmotCommand->axis));
                    return 0;
                }
           }
        }
        if (abort) {
          switch (emcmotCommand->command) {
          case EMCMOT_JOG_CONT:
               rtapi_print_msg(RTAPI_MSG_ERR,"JOG_CONT %s\n",emsg);
               break;
          case EMCMOT_JOG_INCR:
               rtapi_print_msg(RTAPI_MSG_ERR,"JOG_INCR %s\n",emsg);
               break;
          case EMCMOT_JOG_ABS:
               rtapi_print_msg(RTAPI_MSG_ERR,"JOG_ABS %s\n",emsg);
               break;
          default: break;
          }
          return 0;
        }

        if (joint_num >= 0 && joint_num < ALL_JOINTS) {
            joint = &joints[joint_num];
            if (   (   emcmotCommand->command == EMCMOT_JOG_CONT
                    || emcmotCommand->command == EMCMOT_JOG_INCR
                    || emcmotCommand->command == EMCMOT_JOG_ABS
                   )
                && !(GET_MOTION_TELEOP_FLAG())
                && get_home_is_synchronized(joint_num)
                && !get_homing_is_active()
               ) {
                  if (emcmotConfig->kinType == KINEMATICS_IDENTITY) {
                      rtapi_print_msg(RTAPI_MSG_ERR,
                      "Homing is REQUIRED to jog requested coordinate\n"
                      "because joint (%d) home_sequence is synchronized (%d)\n"
                      ,joint_num,get_home_sequence(joint_num));
                  } else {
                      rtapi_print_msg(RTAPI_MSG_ERR,
                      "Cannot jog joint %d because home_sequence is synchronized (%d)\n"
                      ,joint_num,get_home_sequence(joint_num));
                  }
                  return 0;
            }
        }
	switch (emcmotCommand->command) {
	case EMCMOT_ABORT:
            command_run(emcmotCommand->command);
	    break;

	case EMCMOT_JOG_ABORT:
	    /* abort one joint number or axis number */
	    /* can happen at any time */
	    if (GET_MOTION_TELEOP_FLAG()) {
	        /* tell teleop planner to stop */
	        if ((emcmotCommand->axis >= 0) && (emcmotCommand->axis < EMCMOT_MAX_AXIS)) {
	            axis_jog_abort(emcmotCommand->axis, 0);
	        }
	    } else {
	        if (joint == 0) { break; }
                motion_joint_jog_abort(&joint->free_tp, &joint->flag,
                        &joint->kb_jjog_active, &joint->wheel_jjog_active);
                if (!get_home_is_idle(joint_num)) do_cancel_homing(joint_num);
	    }
	    break;

	case EMCMOT_FREE:
            command_request_mode(emcmotCommand->command);
	    break;

	case EMCMOT_COORD:
            command_request_mode(emcmotCommand->command);
	    break;

	case EMCMOT_TELEOP:
	    rtapi_print_msg(RTAPI_MSG_DBG, "TELEOP");
            switch_to_teleop_mode();
	    break;

	case EMCMOT_SET_NUM_JOINTS:
	    /* set the global NUM_JOINTS, which must be between 1 and
	       EMCMOT_MAX_JOINTS, inclusive.
	       Called  by task using [KINS]JOINTS= which is typically
	       the same value as the motmod num_joints= parameter
	    */
	    rtapi_print_msg(RTAPI_MSG_DBG, "SET_NUM_JOINTS");
	    rtapi_print_msg(RTAPI_MSG_DBG, " %d", emcmotCommand->joint);
            ALL_JOINTS = motion_config_count(emcmotCommand->joint, EMCMOT_MAX_JOINTS, ALL_JOINTS);
	    break;

	case EMCMOT_SET_NUM_SPINDLES:
	    /* set the global NUM_SPINDLES, which must be between 1 and
	       EMCMOT_MAX_SPINDLES, inclusive and less than or equal to
	       the number of spindles configured for the motion module
	       (motion_num_spindles)
	    */
	    rtapi_print_msg(RTAPI_MSG_DBG, "SET_NUM_SPINDLES");
	    rtapi_print_msg(RTAPI_MSG_DBG, " %d", emcmotCommand->spindle);
            {
            int capacity = motion_num_spindles < EMCMOT_MAX_SPINDLES
                ? motion_num_spindles : EMCMOT_MAX_SPINDLES;
            int count = motion_config_count(emcmotCommand->spindle, capacity, 0);
            if (count == 0) {
                reportError(_("Requested %d spindles, using the %d configured spindles"),
                        emcmotCommand->spindle, capacity);
                count = capacity;
            }
            emcmotConfig->numSpindles = count;
            }
	    break;

	case EMCMOT_SET_WORLD_HOME:
	    rtapi_print_msg(RTAPI_MSG_DBG, "SET_WORLD_HOME");
	    emcmotStatus->world_home = emcmotCommand->pos;
	    break;

	case EMCMOT_SET_JOINT_HOMING_PARAMS:
	    rtapi_print_msg(RTAPI_MSG_DBG, "SET_JOINT_HOMING_PARAMS");
	    rtapi_print_msg(RTAPI_MSG_DBG, " %d", joint_num);
	    emcmot_config_change();
	    if (joint == 0) {
		break;
	    }
	    set_joint_homing_params(joint_num,
	                            emcmotCommand->offset,
	                            emcmotCommand->home,
	                            emcmotCommand->home_final_vel,
	                            emcmotCommand->search_vel,
	                            emcmotCommand->latch_vel,
	                            emcmotCommand->flags,
	                            emcmotCommand->home_sequence,
	                            emcmotCommand->volatile_home
	                           );
	    break;

	case EMCMOT_UPDATE_JOINT_HOMING_PARAMS:
	    rtapi_print_msg(RTAPI_MSG_DBG, "UPDATE_JOINT_HOMING_PARAMS");
	    rtapi_print_msg(RTAPI_MSG_DBG, " %d", joint_num);
	    emcmot_config_change();
	    if (joint == 0) {
		break;
	    }
	    update_joint_homing_params(joint_num,
	                               emcmotCommand->offset,
	                               emcmotCommand->home,
	                               emcmotCommand->home_sequence
	                               );
	    break;

	case EMCMOT_OVERRIDE_LIMITS:
	    /* this command can be issued with joint < 0 to re-enable
	       limits, but they are automatically re-enabled at the
	       end of the next jog */
	    rtapi_print_msg(RTAPI_MSG_DBG, "OVERRIDE_LIMITS");
	    rtapi_print_msg(RTAPI_MSG_DBG, " %d", joint_num);
            emcmotStatus->overrideLimitMask = 0;
            emcmotInternal->overriding = 0;
            for (int j = 0; j < ALL_JOINTS; j++) {
                emcmotStatus->overrideLimitMask |= motion_config_limit_override(
                        &joints[j].flag, j, joint_num >= 0);
            }
	    break;

	case EMCMOT_SET_JOINT_MOTOR_OFFSET:
	    rtapi_print_msg(RTAPI_MSG_DBG, "SET_JOINT_MOTOR_OFFSET");
	    rtapi_print_msg(RTAPI_MSG_DBG, " %d", joint_num);
	    if(joint == 0) {
		break;
	    }
	    joint->motor_offset = emcmotCommand->motor_offset;
	    break;

	case EMCMOT_SET_JOINT_POSITION_LIMITS:
	    /* set the position limits for the joint */
	    /* can be done at any time */
	    rtapi_print_msg(RTAPI_MSG_DBG, "SET_JOINT_POSITION_LIMITS");
	    rtapi_print_msg(RTAPI_MSG_DBG, " %d", joint_num);
	    emcmot_config_change();
	    if (joint == 0) {
		break;
	    }
	    joint->min_pos_limit = emcmotCommand->minLimit;
	    joint->max_pos_limit = emcmotCommand->maxLimit;
	    break;

	case EMCMOT_SET_JOINT_BACKLASH:
	    /* set the backlash for the joint */
	    /* can be done at any time */
	    rtapi_print_msg(RTAPI_MSG_DBG, "SET_JOINT_BACKLASH");
	    rtapi_print_msg(RTAPI_MSG_DBG, " %d", joint_num);
	    emcmot_config_change();
	    if (joint == 0) {
		break;
	    }
	    joint->backlash = emcmotCommand->backlash;
	    break;

	    /*
	       Max and min ferror work like this: limiting ferror is
	       determined by slope of ferror line, = maxFerror/limitVel ->
	       limiting ferror = maxFerror/limitVel * vel. If ferror <
	       minFerror then OK else if ferror < limiting ferror then OK
	       else ERROR */
	case EMCMOT_SET_JOINT_MAX_FERROR:
	    rtapi_print_msg(RTAPI_MSG_DBG, "SET_JOINT_MAX_FERROR");
	    rtapi_print_msg(RTAPI_MSG_DBG, " %d", joint_num);
	    emcmot_config_change();
            if (joint) motion_config_ferror(&joint->max_ferror, emcmotCommand->maxFerror);
	    break;

	case EMCMOT_SET_JOINT_MIN_FERROR:
	    rtapi_print_msg(RTAPI_MSG_DBG, "SET_JOINT_MIN_FERROR");
	    rtapi_print_msg(RTAPI_MSG_DBG, " %d", joint_num);
	    emcmot_config_change();
            if (joint) motion_config_ferror(&joint->min_ferror, emcmotCommand->minFerror);
	    break;

        case EMCMOT_JOG_CONT:
        case EMCMOT_JOG_INCR:
        case EMCMOT_JOG_ABS: {
            int kind = emcmotCommand->command == EMCMOT_JOG_CONT ? 0 :
                       emcmotCommand->command == EMCMOT_JOG_INCR ? 1 : 2;
            if (kind == 2 && joint == NULL) break;
            if (!GET_MOTION_ENABLE_FLAG()) {
                reportError(_("Can't jog joint when not enabled."));
                if (joint) { SET_JOINT_ERROR_FLAG(joint, 1); }
                break;
            }
            if (*emcmot_hal_data->jog_inhibit) {
                reportError(_("Cannot jog while jog-inhibit is active."));
                break;
            }
            if (get_homing_is_active()) {
                reportError(_("Can't jog any joints while homing."));
                if (joint) { SET_JOINT_ERROR_FLAG(joint, 1); }
                break;
            }
            if (!GET_MOTION_TELEOP_FLAG()) {
                command_joint_jog(joint, joint_num, kind);
                break;
            }
            if (kind != 2 && GET_MOTION_ERROR_FLAG()) break;
            int axis = emcmotCommand->axis;
            if (kind == 1) axis_jog_incr(axis, emcmotCommand->offset, emcmotCommand->vel, servo_period);
            if (kind == 2) axis_jog_abs(axis, emcmotCommand->offset, emcmotCommand->vel);
            for (int j = 0; j < ALL_JOINTS; ++j) joints[j].free_tp.enable = 0;
            if (kind == 0) axis_jog_cont(axis, emcmotCommand->vel, servo_period);
            if (kind == 2) return 0;
            break;
        }

	case EMCMOT_SET_TERM_COND:
	    /* sets termination condition for motion emcmotInternal->coord_tp */
	    rtapi_print_msg(RTAPI_MSG_DBG, "SET_TERM_COND");
	    tpSetTermCond(&emcmotInternal->coord_tp, emcmotCommand->termCond, emcmotCommand->tolerance);
	    break;

	case EMCMOT_SET_SPINDLESYNC:
		tpSetSpindleSync(&emcmotInternal->coord_tp, emcmotCommand->spindle, emcmotCommand->spindlesync, emcmotCommand->flags);
		break;

	case EMCMOT_SET_LINE:
            command_admit_move(MOVE_LINE);
	    break;

	case EMCMOT_SET_CIRCLE:
            command_admit_move(MOVE_CIRCLE);
	    break;

	case EMCMOT_SET_VEL:
	    /* set the velocity for subsequent moves */
	    /* can do it at any time */
	    rtapi_print_msg(RTAPI_MSG_DBG, "SET_VEL");
	    emcmotStatus->vel = emcmotCommand->vel;
	    tpSetVmax(&emcmotInternal->coord_tp, emcmotStatus->vel, emcmotCommand->ini_maxvel);
	    break;

	case EMCMOT_SET_VEL_LIMIT:
	    rtapi_print_msg(RTAPI_MSG_DBG, "SET_VEL_LIMIT");
	    emcmot_config_change();
	    /* set the absolute max velocity for all subsequent moves */
	    /* can do it at any time */
	    emcmotConfig->limitVel = emcmotCommand->vel;
	    tpSetVlimit(&emcmotInternal->coord_tp, emcmotConfig->limitVel);
	    break;

	case EMCMOT_SET_JOINT_VEL_LIMIT:
	    /* set joint max velocity */
	    /* can do it at any time */
	    rtapi_print_msg(RTAPI_MSG_DBG, "SET_JOINT_VEL_LIMIT");
	    rtapi_print_msg(RTAPI_MSG_DBG, " %d", joint_num);
	    emcmot_config_change();
	    /* check joint range */
	    if (joint == 0) {
		break;
	    }
	    joint->vel_limit = emcmotCommand->vel;
	    break;

	case EMCMOT_SET_JOINT_ACC_LIMIT:
	    /* set joint max acceleration */
	    /* can do it at any time */
	    rtapi_print_msg(RTAPI_MSG_DBG, "SET_JOINT_ACC_LIMIT");
	    rtapi_print_msg(RTAPI_MSG_DBG, " %d", joint_num);
	    emcmot_config_change();
	    /* check joint range */
	    if (joint == 0) {
		break;
	    }
	    joint->acc_limit = emcmotCommand->acc;
	    break;

	case EMCMOT_SET_ACC:
	    /* set the max acceleration */
	    /* can do it at any time */
	    rtapi_print_msg(RTAPI_MSG_DBG, "SET_ACCEL");
	    emcmotStatus->acc = emcmotCommand->acc;
	    tpSetAmax(&emcmotInternal->coord_tp, emcmotStatus->acc);
	    break;

	case EMCMOT_PAUSE:
            command_run(emcmotCommand->command);
	    break;

	case EMCMOT_REVERSE:
            command_run(emcmotCommand->command);
	    break;

	case EMCMOT_FORWARD:
            command_run(emcmotCommand->command);
	    break;

	case EMCMOT_RESUME:
            command_run(emcmotCommand->command);
	    break;

	case EMCMOT_STEP:
            command_run(emcmotCommand->command);
	    break;

	case EMCMOT_FEED_SCALE:
	    /* override speed */
	    /* can happen at any time */
	    rtapi_print_msg(RTAPI_MSG_DBG, "FEED SCALE");
            emcmotStatus->feed_scale = motion_config_override(emcmotCommand->scale);
	    break;

	case EMCMOT_RAPID_SCALE:
	    /* override rapids */
	    /* can happen at any time */
	    rtapi_print_msg(RTAPI_MSG_DBG, "RAPID SCALE");
            emcmotStatus->rapid_scale = motion_config_override(emcmotCommand->scale);
	    break;

	case EMCMOT_FS_ENABLE:
	    /* enable/disable overriding speed */
	    /* can happen at any time */
            emcmotStatus->enables_new = motion_config_enable(
                    emcmotStatus->enables_new, FS_ENABLED, emcmotCommand->mode);
	    break;

	case EMCMOT_FH_ENABLE:
	    /* enable/disable feed hold */
	    /* can happen at any time */
            emcmotStatus->enables_new = motion_config_enable(
                    emcmotStatus->enables_new, FH_ENABLED, emcmotCommand->mode);
	    break;

	case EMCMOT_SPINDLE_SCALE:
            command_spindle(SPINDLE_OVERRIDE);
	    break;

	case EMCMOT_SS_ENABLE:
	    /* enable/disable overriding spindle speed */
	    /* can happen at any time */
            emcmotStatus->enables_new = motion_config_enable(
                    emcmotStatus->enables_new, SS_ENABLED, emcmotCommand->mode);
	    break;

	case EMCMOT_AF_ENABLE:
	    /* enable/disable adaptive feedrate override from HAL pin */
	    /* can happen at any time */
            emcmotStatus->enables_new = motion_config_enable(
                    emcmotStatus->enables_new, AF_ENABLED, emcmotCommand->flags);
	    break;

	case EMCMOT_DISABLE:
            command_request_mode(emcmotCommand->command);
	    break;

	case EMCMOT_ENABLE:
            command_request_mode(emcmotCommand->command);
	    break;

	case EMCMOT_JOINT_ACTIVATE:
	    /* make joint active, so that amps will be enabled when system is
	       enabled or disabled */
	    /* can be done at any time */
	    rtapi_print_msg(RTAPI_MSG_DBG, "JOINT_ACTIVATE");
	    rtapi_print_msg(RTAPI_MSG_DBG, " %d", joint_num);
	    if (joint == 0) {
		break;
	    }
	    SET_JOINT_ACTIVE_FLAG(joint, 1);
	    break;

	case EMCMOT_JOINT_DEACTIVATE:
	    /* make joint inactive, so that amps won't be affected when system
	       is enabled or disabled */
	    /* can be done at any time */
	    rtapi_print_msg(RTAPI_MSG_DBG, "JOINT_DEACTIVATE");
	    rtapi_print_msg(RTAPI_MSG_DBG, " %d", joint_num);
	    if (joint == 0) {
		break;
	    }
	    SET_JOINT_ACTIVE_FLAG(joint, 0);
	    break;
	case EMCMOT_JOINT_ENABLE_AMPLIFIER:
	    /* enable the amplifier directly, but don't enable calculations */
	    /* can be done at any time */
	    rtapi_print_msg(RTAPI_MSG_DBG, "JOINT_ENABLE_AMP");
	    rtapi_print_msg(RTAPI_MSG_DBG, " %d", joint_num);
	    if (joint == 0) {
		break;
	    }
	    break;

	case EMCMOT_JOINT_DISABLE_AMPLIFIER:
	    /* disable the joint calculations and amplifier, but don't disable
	       calculations */
	    /* can be done at any time */
	    rtapi_print_msg(RTAPI_MSG_DBG, "JOINT_DISABLE_AMP");
	    rtapi_print_msg(RTAPI_MSG_DBG, " %d", joint_num);
	    if (joint == 0) {
		break;
	    }
	    break;

	case EMCMOT_JOINT_HOME:
	    /* home the specified joint */
	    /* need to be in free mode, enable on */
	    /* this just sets the initial state, then the state machine in
	       homing.c does the rest */
	    rtapi_print_msg(RTAPI_MSG_DBG, "JOINT_HOME");
	    rtapi_print_msg(RTAPI_MSG_DBG, " %d", joint_num);

	    if (emcmotStatus->motion_state != EMCMOT_MOTION_FREE) {
		/* can't home unless in free mode */
		reportError(_("must be in joint mode to home"));
		return 0;
	    }
	    if (*(emcmot_hal_data->homing_inhibit)) {
	        reportError(_("Homing denied by motion.homing-inhibit joint=%d\n"),
	                   joint_num);
                return 0;
	    }

	    if (!GET_MOTION_ENABLE_FLAG()) {
		break;
	    }

	    // Negative joint_num specifies homeall
	    do_home_joint(joint_num);
	    break;

	case EMCMOT_JOINT_UNHOME:
            /* unhome the specified joint, or all joints if -1 */
            rtapi_print_msg(RTAPI_MSG_DBG, "JOINT_UNHOME");
            rtapi_print_msg(RTAPI_MSG_DBG, " %d", joint_num);

            if (   (emcmotStatus->motion_state != EMCMOT_MOTION_FREE)
                && (emcmotStatus->motion_state != EMCMOT_MOTION_DISABLED)) {
                reportError(_("must be in joint mode or disabled to unhome"));
                return 0;
            }

            //Negative joint_num specifies unhome_method (-1,-2)
            set_unhomed(joint_num,emcmotStatus->motion_state);
            break;

	case EMCMOT_CLEAR_PROBE_FLAGS:
	    rtapi_print_msg(RTAPI_MSG_DBG, "CLEAR_PROBE_FLAGS");
	    emcmotStatus->probing = 0;
            emcmotStatus->probeTripped = 0;
	    break;

	case EMCMOT_PROBE:
            command_admit_move(MOVE_PROBE);
	    break;

	case EMCMOT_RIGID_TAP:
            command_admit_move(MOVE_RIGID_TAP);
	    break;

	case EMCMOT_SET_DEBUG:
	    rtapi_print_msg(RTAPI_MSG_DBG, "SET_DEBUG");
	    emcmotConfig->debug = emcmotCommand->debug;
	    emcmot_config_change();
	    break;

	/* needed for synchronous I/O */
	case EMCMOT_SET_AOUT:
	    rtapi_print_msg(RTAPI_MSG_DBG, "SET_AOUT");
	    if (emcmotCommand->now) { //we set it right away
		emcmotAioWrite(emcmotCommand->out, emcmotCommand->minLimit);
	    } else { // we put it on the TP queue, warning: only room for one in there, any new ones will overwrite
		tpSetAout(&emcmotInternal->coord_tp, emcmotCommand->out,
		    emcmotCommand->minLimit, emcmotCommand->maxLimit);
	    }
	    break;

	case EMCMOT_SET_DOUT:
	    rtapi_print_msg(RTAPI_MSG_DBG, "SET_DOUT");
	    if (emcmotCommand->now) { //we set it right away
		emcmotDioWrite(emcmotCommand->out, emcmotCommand->start);
	    } else { // we put it on the TP queue, warning: only room for one in there, any new ones will overwrite
		tpSetDout(&emcmotInternal->coord_tp, emcmotCommand->out,
		    emcmotCommand->start, emcmotCommand->end);
	    }
	    break;

        case EMCMOT_SET_SPINDLE_PARAMS: command_spindle(SPINDLE_CONFIG); break;
        case EMCMOT_SPINDLE_ON: command_spindle(SPINDLE_START); break;
        case EMCMOT_SPINDLE_OFF: command_spindle(SPINDLE_STOP); break;
        case EMCMOT_SPINDLE_ORIENT: command_spindle(SPINDLE_ORIENT); break;
        case EMCMOT_SPINDLE_INCREASE: command_spindle(SPINDLE_INCREASE); break;
        case EMCMOT_SPINDLE_DECREASE: command_spindle(SPINDLE_DECREASE); break;
        case EMCMOT_SPINDLE_BRAKE_ENGAGE: command_spindle(SPINDLE_BRAKE_ON); break;
        case EMCMOT_SPINDLE_BRAKE_RELEASE: command_spindle(SPINDLE_BRAKE_OFF); break;
	case EMCMOT_SET_JOINT_COMP:
	    rtapi_print_msg(RTAPI_MSG_DBG, "SET_JOINT_COMP for joint %d", joint_num);
            if (joint) {
                int result = motion_comp_append(&joint->comp, emcmotCommand->comp_nominal,
                        emcmotCommand->comp_forward, emcmotCommand->comp_reverse);
                if (result == 1) {
                    reportError(_("joint %d: too many compensation entries"), joint_num);
                } else if (result == 2) {
                    reportError(_("joint %d: invalid compensation entry"), joint_num);
                }
            }
	    break;

        case EMCMOT_SET_OFFSET:
            emcmotStatus->tool_offset = emcmotCommand->tool_offset;
            break;

	case EMCMOT_SET_AXIS_POSITION_LIMITS:
	    /* set the position limits for axis */
	    /* can be done at any time */
	    rtapi_print_msg(RTAPI_MSG_DBG, "SET_AXIS_POSITION_LIMITS");
	    rtapi_print_msg(RTAPI_MSG_DBG, " %d", emcmotCommand->axis);
	    emcmot_config_change();
            if ((emcmotCommand->axis < 0) || (emcmotCommand->axis >= EMCMOT_MAX_AXIS)) {
                break;
            }
            axis_set_min_pos_limit(emcmotCommand->axis, emcmotCommand->minLimit);
            axis_set_max_pos_limit(emcmotCommand->axis, emcmotCommand->maxLimit);
	    break;

        case EMCMOT_SET_AXIS_VEL_LIMIT:
	    /* set the max axis vel */
	    /* can be done at any time */
	    rtapi_print_msg(RTAPI_MSG_DBG, "SET_AXIS_VEL_LIMITS");
	    rtapi_print_msg(RTAPI_MSG_DBG, " %d", emcmotCommand->axis);
	    emcmot_config_change();
            if ((emcmotCommand->axis < 0) || (emcmotCommand->axis >= EMCMOT_MAX_AXIS)) {
                break;
            }
            axis_set_vel_limit(emcmotCommand->axis, emcmotCommand->vel);
            axis_set_ext_offset_vel_limit(emcmotCommand->axis, emcmotCommand->ext_offset_vel);
            break;

        case EMCMOT_SET_AXIS_ACC_LIMIT:
 	    /* set the max axis acc */
	    /* can be done at any time */
	    rtapi_print_msg(RTAPI_MSG_DBG, "SET_AXIS_ACC_LIMITS");
	    rtapi_print_msg(RTAPI_MSG_DBG, " %d", emcmotCommand->axis);
	    emcmot_config_change();
            if ((emcmotCommand->axis < 0) || (emcmotCommand->axis >= EMCMOT_MAX_AXIS)) {
                break;
            }
            axis_set_acc_limit(emcmotCommand->axis, emcmotCommand->acc);
            axis_set_ext_offset_acc_limit(emcmotCommand->axis, emcmotCommand->ext_offset_acc);
            break;

        case EMCMOT_SET_AXIS_LOCKING_JOINT:
	    rtapi_print_msg(RTAPI_MSG_DBG, "SET_AXIS_ACC_LOCKING_JOINT");
	    rtapi_print_msg(RTAPI_MSG_DBG, " %d", emcmotCommand->axis);
	    emcmot_config_change();
            if ((emcmotCommand->axis < 0) || (emcmotCommand->axis >= EMCMOT_MAX_AXIS)) {
                break;
            }
            axis_set_locking_joint(emcmotCommand->axis, joint_num);
            break;

	default:
	    rtapi_print_msg(RTAPI_MSG_DBG, "UNKNOWN");
	    reportError(_("unrecognized command %d"), emcmotCommand->command);
	    emcmotStatus->commandStatus = EMCMOT_COMMAND_UNKNOWN_COMMAND;
	    break;
        case EMCMOT_SET_MAX_FEED_OVERRIDE:
            emcmotConfig->maxFeedScale = emcmotCommand->maxFeedScale;
            break;
        case EMCMOT_SETUP_ARC_BLENDS:
            emcmotConfig->arcBlendEnable = emcmotCommand->arcBlendEnable;
            emcmotConfig->arcBlendFallbackEnable = emcmotCommand->arcBlendFallbackEnable;
            emcmotConfig->arcBlendOptDepth = emcmotCommand->arcBlendOptDepth;
            emcmotConfig->arcBlendGapCycles = emcmotCommand->arcBlendGapCycles;
            emcmotConfig->arcBlendRampFreq = emcmotCommand->arcBlendRampFreq;
            emcmotConfig->arcBlendTangentKinkRatio = emcmotCommand->arcBlendTangentKinkRatio;
            break;
        case EMCMOT_SET_PROBE_ERR_INHIBIT:
            emcmotConfig->inhibit_probe_jog_error = emcmotCommand->probe_jog_err_inhibit;
            emcmotConfig->inhibit_probe_home_error = emcmotCommand->probe_home_err_inhibit;
            break;

	}			/* end of: command switch */
	if (emcmotStatus->commandStatus != EMCMOT_COMMAND_OK) {
	    rtapi_print_msg(RTAPI_MSG_DBG, "ERROR: %d",
		emcmotStatus->commandStatus);
	}
	rtapi_print_msg(RTAPI_MSG_DBG, "\n");
    }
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
