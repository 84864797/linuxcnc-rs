/********************************************************************
* Description: control.c
*   emcmotController() is the main loop running at the servo cycle
*   rate. All state logic and trajectory calcs are called from here.
*
*   Derived from a work by Fred Proctor & Will Shackleford
*
* Author:
* License: GPL Version 2
* Created on:
* System: Linux
*
* Copyright (c) 2004 All rights reserved.
********************************************************************/

#define SWITCHKINS_DEBUG
#undef  SWITCHKINS_DEBUG

#ifdef SWITCHKINS_DEBUG
#include <stdio.h>  // rtpreempt only, consolidate to stderr
#endif

#include "posemath.h"
#include "rtapi.h"
#include "hal.h"
#include "motion.h"
#include "mot_priv.h"
#include "rtapi_math.h"
#include "tp.h"
#include "simple_tp.h"
#include "config.h"
#include "motion_types.h"
#include "homing.h"
#include "axis.h"
#include "kinematics.h"  //for kinematicsSwitchable()

#include "spindle_rust.h"

#include "joint_io.h"
typedef struct {
    size_t width, acceleration_limit, free_planner, cubic, position, coarse_position;
    size_t velocity, acceleration, feedback, flags, keyboard_jog, wheel_jog, minimum, maximum;
    size_t wheel_count, velocity_limit, minimum_jog, maximum_jog;
} RustJointFields;

_Static_assert(sizeof(EMCMOT_JOINT_FLAG) == 2 && EMCMOT_JOINT_INPOS_BIT == 0x0004,
        "Rust joint status flag layout");

static const RustJointFields rust_joint = {
    .width = sizeof(emcmot_joint_t),
    .acceleration_limit = offsetof(emcmot_joint_t, acc_limit),
    .free_planner = offsetof(emcmot_joint_t, free_tp),
    .cubic = offsetof(emcmot_joint_t, cubic),
    .position = offsetof(emcmot_joint_t, pos_cmd),
    .coarse_position = offsetof(emcmot_joint_t, coarse_pos),
    .velocity = offsetof(emcmot_joint_t, vel_cmd),
    .acceleration = offsetof(emcmot_joint_t, acc_cmd),
    .feedback = offsetof(emcmot_joint_t, pos_fb),
    .flags = offsetof(emcmot_joint_t, flag),
    .keyboard_jog = offsetof(emcmot_joint_t, kb_jjog_active),
    .wheel_jog = offsetof(emcmot_joint_t, wheel_jjog_active),
    .minimum = offsetof(emcmot_joint_t, min_pos_limit),
    .maximum = offsetof(emcmot_joint_t, max_pos_limit),
    .wheel_count = offsetof(emcmot_joint_t, old_jjog_counts),
    .velocity_limit = offsetof(emcmot_joint_t, vel_limit),
    .minimum_jog = offsetof(emcmot_joint_t, min_jog_limit),
    .maximum_jog = offsetof(emcmot_joint_t, max_jog_limit),
};

extern int motion_joint_free(emcmot_joint_t *, double, double, double, const RustJointFields *);
extern int motion_joint_queue_point(emcmot_joint_t *, const double *, size_t, int, const RustJointFields *);
extern void motion_joint_interpolate(emcmot_joint_t *, size_t, const RustJointFields *);
extern void motion_joint_hold_feedback(emcmot_joint_t *, size_t, const RustJointFields *);
extern int motion_joint_soft_limit(const emcmot_joint_t *, const RustJointFields *);
typedef struct {
    EMCMOT_MOTION_FLAG *flags;
    motion_state_t *mode;
    int *enabling, *coordinating, *teleoperating, *overriding, *override_mask;
    bool *coord_cubic_active;
} RustModeState;

typedef struct {
    void (*clear_trajectory)(void);
    void (*abort_axis_jogs)(void);
    void (*cancel_homing)(int);
    void (*prepare_enable)(void);
    void (*set_trajectory_position)(void);
    void (*sync_teleop_position)(int);
    void (*remove_external_offsets)(void);
    int (*external_offsets_active)(void);
    void (*finish_entering_teleop)(const double *);
} RustModeOps;

_Static_assert(sizeof(motion_state_t) == sizeof(int) && EMCMOT_MOTION_DISABLED == 0
        && EMCMOT_MOTION_FREE == 1 && EMCMOT_MOTION_TELEOP == 2 && EMCMOT_MOTION_COORD == 3,
        "Rust servo mode layout");
_Static_assert(sizeof(EMCMOT_MOTION_FLAG) == 2
        && EMCMOT_MOTION_ENABLE_BIT == 1 && EMCMOT_MOTION_INPOS_BIT == 2
        && EMCMOT_MOTION_COORD_BIT == 4 && EMCMOT_MOTION_ERROR_BIT == 8
        && EMCMOT_MOTION_TELEOP_BIT == 16, "Rust motion flags");
_Static_assert(EMCMOT_JOINT_ENABLE_BIT == 1 && EMCMOT_JOINT_ACTIVE_BIT == 2
        && EMCMOT_JOINT_ERROR_BIT == 8 && EMCMOT_JOINT_MAX_HARD_LIMIT_BIT == 16
        && EMCMOT_JOINT_MIN_HARD_LIMIT_BIT == 32 && EMCMOT_JOINT_FAULT_BIT == 128,
        "Rust joint fault flags");

extern void motion_update_mode(const RustModeState *, emcmot_joint_t *, size_t, size_t,
        double *, size_t, const RustJointFields *, const RustModeOps *);

// Mark strings for translation, but defer translation to userspace
#define _(s) (s)

static int    ext_offset_teleop_limit = 0;
static int    ext_offset_coord_limit  = 0;
static bool   coord_cubic_active = 0;
static int    switchkins_type = 0;
/* kinematics flags */
KINEMATICS_FORWARD_FLAGS fflags = 0;
KINEMATICS_INVERSE_FLAGS iflags = 0;

/*! \todo FIXME - debugging - uncomment the following line to log changes in
   JOINT_FLAG and MOTION_FLAG */
// #define WATCH_FLAGS 1


/***********************************************************************
*                  LOCAL VARIABLE DECLARATIONS                         *
************************************************************************/

/* the (nominal) period the last time the motion handler was invoked */
static unsigned long last_period = 0;

/* servo cycle time */
static double servo_period;

extern struct emcmot_status_t *emcmotStatus;

// *pcmd_p[0] is shorthand for emcmotStatus->carte_pos_cmd.tran.x
// *pcmd_p[1] is shorthand for emcmotStatus->carte_pos_cmd.tran.y
//  etc.
static double *pcmd_p[EMCMOT_MAX_AXIS];

/***********************************************************************
*                      LOCAL FUNCTION PROTOTYPES                       *
************************************************************************/

/* the following functions are called (in this order) by the main
   controller function.  They are an attempt to break the huge
   function (originally 1600 lines) into something a little easier
   to understand.
*/

/* 'process_inputs()' is responsible for reading hardware input
   signals (from the HAL) and doing basic processing on them.  In
   the case of position feedback, that means removing backlash or
   screw error comp and calculating the following error.  For
   switches, it means debouncing them and setting flags in the
   emcmotStatus structure.
*/
static void process_inputs(void);

/* 'joint_jog_abort_all()' if either jog-stop or jog-stop-immediate
   become True while jogging then the jog will abort.
   jog-stop will stop the active jog following the associated
   acceleration values.
   jog-stop-immediate will immediately stop jogging (potentially
   causing joint following errors).
*/
static void joint_jog_abort_all(bool immediate);

/* 'do forward kins()' takes the position feedback in joint coords
   and applies the forward kinematics to it to generate feedback
   in Cartesean coordinates.  It has code to handle machines that
   don't have forward kins, and other special cases, such as when
   the joints have not been homed.
*/
static void do_forward_kins(void);

/* probe inputs need to be handled after forward kins are run, since
   cartesian feedback position is latched when the probe fires, and it
   should be based on the feedback read in on this servo cycle.
*/
static void process_probe_inputs(void);

/* 'check_for_faults()' is responsible for detecting fault conditions
   such as limit switches, amp faults, following error, etc.  It only
   checks active axes.  It is also responsible for generating an error
   message.  (Later, once I understand the cmd/status/error interface
   better, it will probably generate error codes that can be passed
   up the architecture toward the GUI - printing error messages
   directly seems a little messy)
*/
static void check_for_faults(void);

/* 'set_operating_mode()' handles transitions between the operating
   modes, which are free, coordinated, and teleop.  This stuff needs
   to be better documented.  It is basically a state machine, with
   a current state, a desired state, and rules determining when the
   state can change.  It should be rewritten as such, but for now
   it consists of code copied exactly from emc1.
*/
static void set_operating_mode(void);

/* 'handle_jjogwheels()' reads jogwheels, decides if they should be
   enabled, and if so, changes the free mode planner's target position
   when the jogwheel(s) turn.
*/
static void handle_jjogwheels(void);

/* 'do_homing_sequence()' decides what, if anything, needs to be done
    related to multi-joint homing.

   no prototype here, implemented in homing.c, proto in mot_priv.h
*/

/* 'do_homing()' looks at the home_state field of each joint struct
    to decide what, if anything, needs to be done related to homing
    the joint.  Homing is implemented as a state machine, the exact
    sequence of states depends on the machine configuration.  It
    can be as simple as immediately setting the current position to
    zero, or a it can be a multi-step process (find switch, set
    approximate zero, back off switch, find index, set final zero,
    rapid to home position), or anywhere in between.

   no prototype here, implemented in homing.c, proto in mot_priv.h
*/

/* 'get_pos_cmds()' generates the position setpoints.  This includes
   calling the trajectory planner and interpolating its outputs.
*/
static void get_pos_cmds(long period);

/* 'compute_screw_comp()' is responsible for calculating backlash and
   lead screw error compensation.  (Leadscrew error compensation is
   a more sophisticated version that includes backlash comp.)  It uses
   the velocity in emcmotStatus->joint_vel_cmd to determine which way
   each joint is moving, and the position in emcmotStatus->joint_pos_cmd
   to determine where the joint is at.  That information is used to
   create the compensation value that is added to the joint_pos_cmd
   to create motor_pos_cmd, and is subtracted from motor_pos_fb to
   get joint_pos_fb.  (This function does not add or subtract the
   compensation value, it only computes it.)  The basic compensation
   value is in backlash_corr, however has makes step changes when
   the direction reverses.  backlash_filt is a ramped version, and
   that is the one that is later added/subtracted from the position.
*/
static void compute_screw_comp(void);

/* 'output_to_hal()' writes the handles the final stages of the
   control function.  It applies screw comp and writes the
   final motor position to the HAL (which routes it to the PID
   loop).  It also drives other HAL outputs, and it writes a
   number of internal variables to HAL parameters so they can
   be observed with halscope and halmeter.
*/
static void output_to_hal(void);

/* 'update_status()' copies assorted status information to shared
   memory (the emcmotStatus structure) so that it is available to
   higher level code.
*/
static void update_status(void);

static void handle_kinematicsSwitch(void);

/***********************************************************************
*                        PUBLIC FUNCTION CODE                          *
************************************************************************/

typedef struct {
    unsigned char *head, *tail;
    unsigned int *heartbeat;
    const int *on_soft_limit;
    const motion_state_t *mode;
} RustServoState;

typedef struct {
    void (*read_homing_pins)(void);
    void (*switch_kinematics)(void);
    void (*process_inputs)(void);
    void (*read_cartesian_feedback)(void);
    void (*process_probe)(void);
    void (*check_faults)(void);
    void (*update_mode)(void);
    int (*jog_inhibited)(void);
    void (*joint_wheels)(void);
    void (*axis_wheels)(void);
    int (*home)(void);
    void (*request_teleop)(void);
    void (*generate_commands)(long);
    void (*compensation)(void);
    void (*external_offsets)(void);
    void (*publish_hal)(void);
    void (*write_homing_pins)(void);
    void (*publish_status)(void);
} RustServoOps;

_Static_assert(sizeof(unsigned int) == 4, "Rust servo heartbeat layout");
extern void motion_servo_cycle(const RustServoState *, const RustServoOps *, long);

static void servo_read_homing(void) { read_homing_in_pins(ALL_JOINTS); }
static void servo_write_homing(void) { write_homing_out_pins(ALL_JOINTS); }
static int servo_jog_inhibited(void) { return *emcmot_hal_data->jog_inhibit; }
static int servo_home(void) { return do_homing(); }

static void servo_axis_wheels(void)
{
    axis_handle_jogwheels(GET_MOTION_TELEOP_FLAG(), GET_MOTION_ENABLE_FLAG(), get_homing_is_active());
}

static void servo_external_offsets(void)
{
    *emcmot_hal_data->eoffset_active = axis_plan_external_offsets(servo_period,
            GET_MOTION_ENABLE_FLAG(), get_allhomed());
}

static const RustServoOps rust_servo_ops = {
    .read_homing_pins = servo_read_homing,
    .switch_kinematics = handle_kinematicsSwitch,
    .process_inputs = process_inputs,
    .read_cartesian_feedback = do_forward_kins,
    .process_probe = process_probe_inputs,
    .check_faults = check_for_faults,
    .update_mode = set_operating_mode,
    .jog_inhibited = servo_jog_inhibited,
    .joint_wheels = handle_jjogwheels,
    .axis_wheels = servo_axis_wheels,
    .home = servo_home,
    .request_teleop = switch_to_teleop_mode,
    .generate_commands = get_pos_cmds,
    .compensation = compute_screw_comp,
    .external_offsets = servo_external_offsets,
    .publish_hal = output_to_hal,
    .write_homing_pins = servo_write_homing,
    .publish_status = update_status,
};

/*
  emcmotController() runs the trajectory and interpolation calculations
  each control cycle

  This function gets called at regular intervals - therefore it does NOT
  have a loop within it!

  Inactive axes are still calculated, but the PIDs are inhibited and
  the amp enable/disable are inhibited
  */
void emcmotController(void *arg, long period)
{
    static int do_once = 1;
    if (do_once) {
        pcmd_p[0] = &(emcmotStatus->carte_pos_cmd.tran.x);
        pcmd_p[1] = &(emcmotStatus->carte_pos_cmd.tran.y);
        pcmd_p[2] = &(emcmotStatus->carte_pos_cmd.tran.z);
        pcmd_p[3] = &(emcmotStatus->carte_pos_cmd.a);
        pcmd_p[4] = &(emcmotStatus->carte_pos_cmd.b);
        pcmd_p[5] = &(emcmotStatus->carte_pos_cmd.c);
        pcmd_p[6] = &(emcmotStatus->carte_pos_cmd.u);
        pcmd_p[7] = &(emcmotStatus->carte_pos_cmd.v);
        pcmd_p[8] = &(emcmotStatus->carte_pos_cmd.w);
        do_once = 0;
    }

    static long long int last = 0;

    long long int now = rtapi_get_clocks();
    long int this_run = (long int)(now - last);
    *(emcmot_hal_data->last_period) = this_run;
#ifdef HAVE_CPU_KHZ
    *(emcmot_hal_data->last_period_ns) = this_run * 1e6 / cpu_khz;
#endif

    // we need this for next time
    last = now;


    /* calculate servo period as a double - period is in integer nsec */
    servo_period = period * 0.000000001;

    if(period != last_period) {
        emcmotSetCycleTime(period);
        last_period = period;
    }

    const RustServoState state = {
        .head = &emcmotStatus->head,
        .tail = &emcmotStatus->tail,
        .heartbeat = &emcmotStatus->heartbeat,
        .on_soft_limit = &emcmotStatus->on_soft_limit,
        .mode = &emcmotStatus->motion_state,
    };
    motion_servo_cycle(&state, &rust_servo_ops, period);
/* end of controller function */
}

/***********************************************************************
*                         LOCAL FUNCTION CODE                          *
************************************************************************/
/* The prototypes and documentation for these functions are located
   at the top of the file in the section called "local function
   prototypes"
*/

static bool joint_jog_is_active(void) {
    int jno;
    for (jno = 0; jno < EMCMOT_MAX_JOINTS; jno++) {
        if ( (&joints[jno])->kb_jjog_active || (&joints[jno])->wheel_jjog_active) {
            return 1;
        }
    }
    return 0;
}

static void handle_kinematicsSwitch(void) {
    int joint_num;
    int hal_switchkins_type = 0;

    if (!kinematicsSwitchable()) return;
    hal_switchkins_type = (int)*emcmot_hal_data->switchkins_type;
    if (switchkins_type == hal_switchkins_type) return;

    switchkins_type = hal_switchkins_type;

    emcmot_joint_t *jointKinsSwitch;
    double joint_posKinsSwitch[EMCMOT_MAX_JOINTS] = {0,};
    /* copy joint position feedback to local array */
    for (joint_num = 0; joint_num < emcmotConfig->numJoints; joint_num++) {
        /* point to joint struct */
        jointKinsSwitch = &joints[joint_num];
        /* copy feedback */
        joint_posKinsSwitch[joint_num] = jointKinsSwitch->pos_cmd;
    }

    if (kinematicsSwitch(switchkins_type)) {
        rtapi_print_msg(RTAPI_MSG_ERR,"kinematicsSwitch() FAIL<%f>\n",
                        *emcmot_hal_data->switchkins_type);
        SET_MOTION_ERROR_FLAG(1);  // abort
        return; // no updates for abort
    }

    KINEMATICS_FORWARD_FLAGS tmpFFlags = fflags;
    KINEMATICS_INVERSE_FLAGS tmpIFlags = iflags;
#ifdef SWITCHKINS_DEBUG
    double beforePose[EMCMOT_MAX_AXIS];
    int anum;
    for (anum = 0; anum < EMCMOT_MAX_AXIS; anum++) {
        beforePose[anum] = *pcmd_p[anum];
    }
#endif
    kinematicsForward(joint_posKinsSwitch,
                      &emcmotStatus->carte_pos_cmd,
                      &tmpFFlags, &tmpIFlags);
#ifdef SWITCHKINS_DEBUG
    fprintf(stderr,"kswitch type=%d (%s:%d)\n",switchkins_type,__FUNCTION__,__LINE__);
    for (anum = 0; anum < EMCMOT_MAX_AXIS; anum++) {
        fprintf(stderr,"anum=%d before:%8.3g after:%8.3g delta=%8.3g\n"
               ,anum,beforePose[anum],*pcmd_p[anum],*pcmd_p[anum]-beforePose[anum]);
    }
#endif
    tpSetPos(&emcmotInternal->coord_tp, &emcmotStatus->carte_pos_cmd);
} //handle_kinematicsSwitch()


typedef struct {
    double feed, rapid, adaptive;
    int coordinated, free, traverse, reverse;
    unsigned char feed_hold, feed_inhibit, queued_enables, current_enables;
} RustFeedInputs;

typedef struct {
    double scale;
    unsigned char enables;
} RustFeedResult;

_Static_assert(SS_ENABLED == 1 && FS_ENABLED == 2 && AF_ENABLED == 4 && FH_ENABLED == 8,
        "Rust feed enable flags");

extern void motion_feed_scale(const RustFeedInputs *, int (*)(int), RustFeedResult *);
extern double motion_spindle_scale(unsigned char, double, unsigned char);

static int set_adaptive_direction(int reverse)
{
    return tpSetRunDir(&emcmotInternal->coord_tp, reverse ? TC_DIR_REVERSE : TC_DIR_FORWARD);
}

static void process_inputs(void)
{
    int joint_num, spindle_num;
    joint_hal_t *joint_data;
    emcmot_joint_t *joint;
    unsigned char enables;
    /* read spindle angle (for threading, etc) */
    for (spindle_num = 0; spindle_num < emcmotConfig->numSpindles; spindle_num++){
		emcmotStatus->spindle_status[spindle_num].spindleRevs =
				*emcmot_hal_data->spindle[spindle_num].spindle_revs;
		emcmotStatus->spindle_status[spindle_num].spindleSpeedIn =
				*emcmot_hal_data->spindle[spindle_num].spindle_speed_in;
		emcmotStatus->spindle_status[spindle_num].at_speed =
				*emcmot_hal_data->spindle[spindle_num].spindle_is_atspeed;
    }
    const RustFeedInputs input = {
        .feed = emcmotStatus->feed_scale,
        .rapid = emcmotStatus->rapid_scale,
        .adaptive = *emcmot_hal_data->adaptive_feed,
        .coordinated = emcmotStatus->motion_state == EMCMOT_MOTION_COORD,
        .free = emcmotStatus->motion_state == EMCMOT_MOTION_FREE,
        .traverse = emcmotStatus->motionType == EMC_MOTION_TYPE_TRAVERSE,
        .reverse = emcmotInternal->coord_tp.reverse_run,
        .feed_hold = *emcmot_hal_data->feed_hold,
        .feed_inhibit = *emcmot_hal_data->feed_inhibit,
        .queued_enables = emcmotStatus->enables_queued,
        .current_enables = emcmotStatus->enables_new,
    };
    RustFeedResult feed;
    motion_feed_scale(&input, set_adaptive_direction, &feed);
    emcmotStatus->net_feed_scale = feed.scale;
    enables = feed.enables;
    for (spindle_num = 0; spindle_num < emcmotConfig->numSpindles; spindle_num++) {
        spindle_status_t *spindle = &emcmotStatus->spindle_status[spindle_num];
        spindle->net_scale = motion_spindle_scale(enables, spindle->scale,
                *emcmot_hal_data->spindle[spindle_num].spindle_inhibit);
    }

    /* read and process per-joint inputs */
    for (joint_num = 0; joint_num < ALL_JOINTS ; joint_num++) {
	/* point to joint HAL data */
	joint_data = &(emcmot_hal_data->joint[joint_num]);
	/* point to joint data */
	joint = &joints[joint_num];
	if (!GET_JOINT_ACTIVE_FLAG(joint)) {
	    /* if joint is not active, skip it */
	    continue;
	}
        double motor_feedback = *joint_data->motor_pos_fb;
        int index_seen = get_homing_at_index_search_wait(joint_num) && !get_index_enable(joint_num);
        int homed_extra_joint = IS_EXTRA_JOINT(joint_num) && get_homed(joint_num);
        motion_joint_feedback(joint, motor_feedback, index_seen,
                homed_extra_joint, &rust_joint_io);

	/* read limit switches */
	if (*(joint_data->pos_lim_sw)) {
	    SET_JOINT_PHL_FLAG(joint, 1);
	} else {
	    SET_JOINT_PHL_FLAG(joint, 0);
	}
	if (*(joint_data->neg_lim_sw)) {
	    SET_JOINT_NHL_FLAG(joint, 1);
	} else {
	    SET_JOINT_NHL_FLAG(joint, 0);
	}
	joint->on_pos_limit = GET_JOINT_PHL_FLAG(joint);
	joint->on_neg_limit = GET_JOINT_NHL_FLAG(joint);
	/* read amp fault input */
	if (*(joint_data->amp_fault)) {
	    SET_JOINT_FAULT_FLAG(joint, 1);
	} else {
	    SET_JOINT_FAULT_FLAG(joint, 0);
	}
    }

    // a fault was signalled during a spindle-orient in progress
    // signal error, and cancel the orient
    for (spindle_num = 0; spindle_num < emcmotConfig->numSpindles; spindle_num++){
        spindle_status_t *spindle = &emcmotStatus->spindle_status[spindle_num];
        int orient = motion_spindle_orient_feedback(spindle,
                *emcmot_hal_data->spindle[spindle_num].spindle_amp_fault,
                *emcmot_hal_data->spindle[spindle_num].spindle_orient,
                *emcmot_hal_data->spindle[spindle_num].spindle_orient_fault,
                *emcmot_hal_data->spindle[spindle_num].spindle_is_oriented);
        if (orient != 0) {
            *emcmot_hal_data->spindle[spindle_num].spindle_orient = 0;
        }
        if (orient == 1) {
            reportError(_("fault %d during orient in progress"), spindle->orient_fault);
            emcmotStatus->commandStatus = EMCMOT_COMMAND_INVALID_COMMAND;
            tpAbort(&emcmotInternal->coord_tp);
            SET_MOTION_ERROR_FLAG(1);
        } else if (orient == 2) {
            *emcmot_hal_data->spindle[spindle_num].spindle_locked = 1;
        }
    }
    // if jog in progress stop the jog if requested
    if (enables & *(emcmot_hal_data->jog_is_active) && (*(emcmot_hal_data->jog_stop) || *(emcmot_hal_data->jog_stop_immediate))) {
        joint_jog_abort_all(*(emcmot_hal_data->jog_stop_immediate));
        axis_jog_abort_all(*(emcmot_hal_data->jog_stop_immediate));
        if (*(emcmot_hal_data->jog_stop_immediate)) {
          reportError("Jog aborted by jog-stop-immediate");
        } else {
          reportError("Jog aborted by jog-stop");
        }
    }
}

static void joint_jog_abort_all(bool immediate)
{
    int jNum;
    emcmot_joint_t *joint;
    for (jNum = 0; jNum < NO_OF_KINS_JOINTS; jNum++) {
        joint = &joints[jNum];
        joint->free_tp.enable = 0;
        joint->kb_jjog_active = 0;
        joint->wheel_jjog_active = 0;
        if (immediate) {
          joint->free_tp.curr_vel = 0.0;
        }
    }
}

typedef struct {
    EmcPose *command, *feedback;
    const EmcPose *home;
    int *command_ok, *feedback_ok;
    int kinematics, all_homed;
} RustCartesianState;

typedef struct {
    RustCartesianState cartesian;
    emcmot_joint_t *joints;
    size_t count, kinematics_count;
    EMCMOT_MOTION_FLAG *flags;
    int *enabling, teleoperating, state;
    int *on_soft_limit, *overriding, *override_mask;
    bool *coord_cubic_active;
    int *coord_offset_limit, *teleop_offset_limit;
    hal_bit_t *offset_limited;
    double acceleration, servo_period;
} RustPositionState;

typedef struct {
    int (*forward)(const double *, EmcPose *);
    int (*inverse)(const EmcPose *, double *);
    int (*homed)(int);
    double (*wheel_fraction)(int);
    void (*abort_axis_jog)(void);
    int (*axis_jog_active)(void);
    int (*run_coord)(long);
    int (*coord_done)(void);
    int (*run_teleop)(void);
    void (*report_kinematics)(int);
    void (*report_limit)(int, int);
} RustPositionOps;

_Static_assert(EMCMOT_MAX_JOINTS == 16 && sizeof(EmcPose) == 9 * sizeof(double)
        && offsetof(EmcPose, w) == 8 * sizeof(double)
        && KINEMATICS_IDENTITY == 1 && KINEMATICS_INVERSE_ONLY == 3 && KINEMATICS_BOTH == 4,
        "Rust Cartesian position and kinematics layout");
extern void motion_cartesian_feedback(const RustCartesianState *, const emcmot_joint_t *,
        size_t, EMCMOT_MOTION_FLAG, const RustJointFields *, int (*)(const double *, EmcPose *));
extern void motion_position_cycle(const RustPositionState *, const RustPositionOps *,
        const RustJointFields *, long);

static RustCartesianState cartesian_state(void)
{
    return (RustCartesianState){
        .command = &emcmotStatus->carte_pos_cmd,
        .feedback = &emcmotStatus->carte_pos_fb,
        .home = &emcmotStatus->world_home,
        .command_ok = &emcmotStatus->carte_pos_cmd_ok,
        .feedback_ok = &emcmotStatus->carte_pos_fb_ok,
        .kinematics = emcmotConfig->kinType,
        .all_homed = get_allhomed(),
    };
}

static int position_forward(const double *joints, EmcPose *pose)
{
    return kinematicsForward(joints, pose, &fflags, &iflags);
}

static int position_inverse(const EmcPose *pose, double *joints)
{
    return kinematicsInverse(pose, joints, &iflags, &fflags);
}

static int position_homed(int joint) { return get_homed(joint); }
static int position_coord_done(void) { return tpIsDone(&emcmotInternal->coord_tp); }
static int position_axis_jog_active(void) { return axis_jog_is_active(); }
static void position_abort_axis_jog(void) { axis_jog_abort_all(1); }

static double position_wheel_fraction(int joint)
{
    return *emcmot_hal_data->joint[joint].jjog_accel_fraction;
}

static int position_run_coord(long period)
{
    tpRunCycle(&emcmotInternal->coord_tp, period);
    tpGetPos(&emcmotInternal->coord_tp, &emcmotStatus->carte_pos_cmd);
    return axis_update_coord_with_bound(pcmd_p, servo_period) != 0;
}

static int position_run_teleop(void)
{
    int limited = axis_calc_motion(servo_period);
    axis_sync_carte_pos_to_teleop_tp(+1, pcmd_p);
    return limited;
}

static void position_report_kinematics(int invalid_joint)
{
    if (invalid_joint < 0) {
        reportError(_("kinematicsInverse failed"));
    } else {
        reportError(_("kinematicsInverse gave non-finite joint location on joint %d"), invalid_joint);
    }
}

static void position_report_limit(int joint, int direction)
{
    if (direction < 0) {
        reportError(_("Exceeded NEGATIVE soft limit (%.5f) on joint %d\n"), joints[joint].min_pos_limit, joint);
    } else {
        reportError(_("Exceeded POSITIVE soft limit (%.5f) on joint %d\n"), joints[joint].max_pos_limit, joint);
    }
    if (emcmotConfig->kinType == KINEMATICS_IDENTITY) {
        reportError(_("Joint must be unhomed, jogged into limits, rehomed"));
    } else {
        reportError(_("Hint: switch to joint mode to jog off soft limit"));
    }
}

static const RustPositionOps rust_position_ops = {
    .forward = position_forward,
    .inverse = position_inverse,
    .homed = position_homed,
    .wheel_fraction = position_wheel_fraction,
    .abort_axis_jog = position_abort_axis_jog,
    .axis_jog_active = position_axis_jog_active,
    .run_coord = position_run_coord,
    .coord_done = position_coord_done,
    .run_teleop = position_run_teleop,
    .report_kinematics = position_report_kinematics,
    .report_limit = position_report_limit,
};

static void do_forward_kins(void)
{
    RustCartesianState state = cartesian_state();
    motion_cartesian_feedback(&state, joints, NO_OF_KINS_JOINTS, emcmotStatus->motionFlag,
            &rust_joint, position_forward);
}

typedef struct {
    int *previous, *value, *probing, *tripped;
    EMCMOT_MOTION_FLAG *flags;
    EmcPose *position;
    const EmcPose *feedback;
} RustProbeState;

typedef struct {
    int pin, probe_type, queue_depth, probe_move, inhibit_home_error, inhibit_jog_error;
} RustProbeInputs;

typedef struct {
    void (*abort_trajectory)(void);
    int (*homing)(int);
    void (*cancel_homing)(int);
    int (*abort_axis_jogs)(void);
} RustProbeOps;

_Static_assert(sizeof(EmcPose) == 9 * sizeof(double) && offsetof(EmcPose, u) == 6 * sizeof(double),
        "Rust probe position layout");
extern int motion_probe_cycle(const RustProbeState *, const RustProbeInputs *, emcmot_joint_t *,
        size_t, const RustJointFields *, const RustProbeOps *);

static void probe_abort_trajectory(void)
{
    tpAbort(&emcmotInternal->coord_tp);
}

static int probe_homing(int joint_num)
{
    return get_homing(joint_num);
}

static void probe_cancel_homing(int joint_num)
{
    do_cancel_homing(joint_num);
}

static int probe_abort_axis_jogs(void)
{
    return axis_jog_abort_all(1);
}

static void process_probe_inputs(void)
{
    static int old_probeVal = 0;
    static const RustProbeOps ops = {
        .abort_trajectory = probe_abort_trajectory,
        .homing = probe_homing,
        .cancel_homing = probe_cancel_homing,
        .abort_axis_jogs = probe_abort_axis_jogs,
    };
    const RustProbeState state = {
        .previous = &old_probeVal,
        .value = &emcmotStatus->probeVal,
        .probing = &emcmotStatus->probing,
        .tripped = &emcmotStatus->probeTripped,
        .flags = &emcmotStatus->motionFlag,
        .position = &emcmotStatus->probedPos,
        .feedback = &emcmotStatus->carte_pos_fb,
    };
    const RustProbeInputs inputs = {
        .pin = *emcmot_hal_data->probe_input,
        .probe_type = emcmotStatus->probe_type,
        .queue_depth = tpQueueDepth(&emcmotInternal->coord_tp),
        .probe_move = emcmotStatus->motionType == EMC_MOTION_TYPE_PROBING,
        .inhibit_home_error = emcmotConfig->inhibit_probe_home_error,
        .inhibit_jog_error = emcmotConfig->inhibit_probe_jog_error,
    };
    switch (motion_probe_cycle(&state, &inputs, joints, NO_OF_KINS_JOINTS, &rust_joint, &ops)) {
    case 1: reportError(_("G38.2 move finished without making contact.")); break;
    case 2: reportError(_("G38.4 move finished without breaking contact.")); break;
    case 3: reportError(_("Probe tripped during non-probe move.")); break;
    case 4: reportError(_("Probe tripped during homing motion.")); break;
    case 5: reportError(_("Probe tripped during a joint jog.")); break;
    case 6: reportError(_("Probe tripped during a coordinate jog.")); break;
    }
}

typedef struct {
    size_t joint_count, spindle_count, misc_count;
    int enabled, enable_input;
    unsigned int override_mask;
} RustFaultInputs;

typedef struct {
    int (*homing)(int);
    int (*spindle_fault)(int);
    int (*misc_fault)(int);
    void (*report)(int, int);
} RustFaultOps;

extern void motion_check_faults(emcmot_joint_t *, int *, const RustFaultInputs *,
        const RustJointFields *, const RustFaultOps *);

static int read_spindle_fault(int index)
{
    return emcmotStatus->spindle_status[index].fault;
}

static int read_misc_fault(int index)
{
    return emcmotStatus->misc_error[index];
}

static void report_servo_fault(int kind, int index)
{
    switch (kind) {
    case 0: reportError(_("motion stopped by enable input")); break;
    case 1: reportError(_("spindle %d amplifier fault"), index); break;
    case 2: reportError(_("joint %d on limit switch error"), index); break;
    case 3: reportError(_("joint %d amplifier fault"), index); break;
    case 4: reportError(_("joint %d following error"), index); break;
    case 5: reportError(_("Motion Stopped by misc error %d"), index); break;
    }
}

static void check_for_faults(void)
{
    static const RustFaultOps ops = {
        .homing = probe_homing,
        .spindle_fault = read_spindle_fault,
        .misc_fault = read_misc_fault,
        .report = report_servo_fault,
    };
    const RustFaultInputs input = {
        .joint_count = ALL_JOINTS,
        .spindle_count = emcmotConfig->numSpindles,
        .misc_count = emcmotConfig->numMiscError > 0 ? emcmotConfig->numMiscError : 0,
        .enabled = GET_MOTION_ENABLE_FLAG(),
        .enable_input = *emcmot_hal_data->enable,
        .override_mask = emcmotStatus->overrideLimitMask,
    };
    motion_check_faults(joints, &emcmotInternal->enabling, &input, &rust_joint, &ops);
}

static void mode_clear_trajectory(void)
{
    tpClear(&emcmotInternal->coord_tp);
}

static void mode_abort_axis_jogs(void)
{
    axis_jog_abort_all(1);
}

static void mode_cancel_homing(int joint_num)
{
    do_cancel_homing(joint_num);
}

static void mode_set_trajectory_position(void)
{
    tpSetPos(&emcmotInternal->coord_tp, &emcmotStatus->carte_pos_cmd);
}

static void mode_prepare_enable(void)
{
    if (*emcmot_hal_data->eoffset_limited) {
        reportError("Note: Motion enabled after reaching a coordinate soft limit with active external offsets");
        *emcmot_hal_data->eoffset_limited = 0;
    }
    axis_initialize_external_offsets();
    mode_set_trajectory_position();
}

static void mode_sync_teleop_position(int offset)
{
    axis_sync_teleop_tp_to_carte_pos(offset, pcmd_p);
}

static void mode_remove_external_offsets(void)
{
    axis_apply_ext_offsets_to_carte_pos(-1, pcmd_p);
}

static int mode_external_offsets_active(void)
{
    return *emcmot_hal_data->eoffset_active;
}

static void mode_finish_entering_teleop(const double *positions)
{
    kinematicsForward(positions, &emcmotStatus->carte_pos_cmd, &fflags, &iflags);
    mode_sync_teleop_position(-1);
}

static void set_operating_mode(void)
{
    static const RustModeOps ops = {
        .clear_trajectory = mode_clear_trajectory,
        .abort_axis_jogs = mode_abort_axis_jogs,
        .cancel_homing = mode_cancel_homing,
        .prepare_enable = mode_prepare_enable,
        .set_trajectory_position = mode_set_trajectory_position,
        .sync_teleop_position = mode_sync_teleop_position,
        .remove_external_offsets = mode_remove_external_offsets,
        .external_offsets_active = mode_external_offsets_active,
        .finish_entering_teleop = mode_finish_entering_teleop,
    };
    const RustModeState state = {
        .flags = &emcmotStatus->motionFlag,
        .mode = &emcmotStatus->motion_state,
        .enabling = &emcmotInternal->enabling,
        .coordinating = &emcmotInternal->coordinating,
        .teleoperating = &emcmotInternal->teleoperating,
        .overriding = &emcmotInternal->overriding,
        .override_mask = &emcmotStatus->overrideLimitMask,
        .coord_cubic_active = &coord_cubic_active,
    };
    double positions[EMCMOT_MAX_JOINTS];
    motion_update_mode(&state, joints, ALL_JOINTS, NO_OF_KINS_JOINTS,
            positions, EMCMOT_MAX_JOINTS, &rust_joint, &ops);
} //set_operating_mode

typedef struct {
    double feed_scale, scale, acceleration_fraction;
    int joint, count;
    EMCMOT_MOTION_FLAG flags;
    int first_pass, enable, velocity_mode;
} RustWheelInputs;

typedef struct {
    int (*homing_active)(void);
    int (*requires_unlock)(int);
    int (*synchronized_home)(int);
    void (*refresh_limits)(emcmot_joint_t *, int);
    void (*clear_home)(int);
} RustWheelOps;

extern int motion_joint_wheel(emcmot_joint_t *, const RustWheelInputs *,
        const RustJointFields *, const RustWheelOps *);

static int wheel_homing_active(void) { return get_homing_is_active(); }
static int wheel_requires_unlock(int joint) { return get_home_needs_unlock_first(joint); }
static int wheel_synchronized_home(int joint) { return get_home_is_synchronized(joint); }

static void handle_jjogwheels(void)
{
    static int first_pass = 1;
    static const RustWheelOps ops = {
        .homing_active = wheel_homing_active,
        .requires_unlock = wheel_requires_unlock,
        .synchronized_home = wheel_synchronized_home,
        .refresh_limits = refresh_jog_limits,
        .clear_home = clearHomes,
    };
    for (int joint = 0; joint < ALL_JOINTS; joint++) {
        const joint_hal_t *hal = &emcmot_hal_data->joint[joint];
        const RustWheelInputs inputs = {
            .feed_scale = emcmotStatus->net_feed_scale,
            .scale = *hal->jjog_scale,
            .acceleration_fraction = *hal->jjog_accel_fraction,
            .joint = joint,
            .count = *hal->jjog_counts,
            .flags = emcmotStatus->motionFlag,
            .first_pass = first_pass,
            .enable = *hal->jjog_enable,
            .velocity_mode = *hal->jjog_vel_mode,
        };
        int result = motion_joint_wheel(&joints[joint], &inputs, &rust_joint, &ops);
        if (result == 1) {
            break;
        }
        if (result == 2) {
            reportError("Can't wheel jog locking joint_num=%d", joint);
        } else if (result == 3) {
            int sequence = get_home_sequence(joint);
            if (emcmotConfig->kinType == KINEMATICS_IDENTITY) {
                rtapi_print_msg(RTAPI_MSG_ERR,
                    "Homing is REQUIRED to wheel jog requested coordinate\n"
                    "because joint (%d) home_sequence is synchronized (%d)\n", joint, sequence);
            } else {
                rtapi_print_msg(RTAPI_MSG_ERR,
                    "Cannot wheel jog joint %d because home_sequence synchronized (%d)\n", joint, sequence);
            }
        }
    }
    first_pass = 0;
}

static void get_pos_cmds(long period)
{
    const RustPositionState state = {
        .cartesian = cartesian_state(),
        .joints = joints,
        .count = ALL_JOINTS,
        .kinematics_count = NO_OF_KINS_JOINTS,
        .flags = &emcmotStatus->motionFlag,
        .enabling = &emcmotInternal->enabling,
        .teleoperating = emcmotInternal->teleoperating,
        .state = emcmotStatus->motion_state,
        .on_soft_limit = &emcmotStatus->on_soft_limit,
        .overriding = &emcmotInternal->overriding,
        .override_mask = &emcmotStatus->overrideLimitMask,
        .coord_cubic_active = &coord_cubic_active,
        .coord_offset_limit = &ext_offset_coord_limit,
        .teleop_offset_limit = &ext_offset_teleop_limit,
        .offset_limited = emcmot_hal_data->eoffset_limited,
        .acceleration = emcmotStatus->acc,
        .servo_period = servo_period,
    };
    motion_position_cycle(&state, &rust_position_ops, &rust_joint, period);
} // get_pos_cmds()

/* NOTES:  These notes are just my understanding of how things work.

There are seven sets of position information.

1) emcmotStatus->carte_pos_cmd
2) emcmotStatus->joints[n].coarse_pos
3) emcmotStatus->joints[n].pos_cmd
4) emcmotStatus->joints[n].motor_pos_cmd
5) emcmotStatus->joints[n].motor_pos_fb
6) emcmotStatus->joints[n].pos_fb
7) emcmotStatus->carte_pos_fb

Their exact contents and meaning are as follows:

1) This is the desired position, in Cartesean coordinates.  It is
   updated at the traj rate, not the servo rate.
   In coord mode, it is determined by the traj planner
   In teleop mode, it is determined by the traj planner?
   In free mode, it is not used, since free mode motion takes
     place in joint space, not cartesean space.  It may be
     displayed by the GUI however, so it is updated by
     applying forward kins to (2), unless forward kins are
     not available, in which case it is copied from (7).

2) This is the desired position, in joint coordinates, but
   before interpolation.  It is updated at the traj rate, not
   the servo rate..
   In coord mode, it is generated by applying inverse kins to (1)
   In teleop mode, it is generated by applying inverse kins to (1)
   In free mode, it is not used, since the free mode planner generates
     a new (3) position every servo period without interpolation.
     However, it is used indirectly by GUIs, so it is copied from (3).

3) This is the desired position, in joint coords, after interpolation.
   A new set of these coords is generated every servo period.
   In coord mode, it is generated from (2) by the interpolator.
   In teleop mode, it is generated from (2) by the interpolator.
   In free mode, it is generated by the simple free mode traj planner.

4) This is the desired position, in motor coords.  Motor coords are
   generated by adding backlash compensation, lead screw error
   compensation, and offset (for homing) to (3).
   It is generated the same way regardless of the mode, and is the
   output to the PID loop or other position loop.

5) This is the actual position, in motor coords.  It is the input from
   encoders or other feedback device (or from virtual encoders on open
   loop machines).  It is "generated" by reading the feedback device.

6) This is the actual position, in joint coordinates.  It is generated
   by subtracting offset, lead screw error compensation, and backlash
   compensation from (5).  It is generated the same way regardless of
   the operating mode.

7) This is the actual position, in Cartesean coordinates.  It is updated
   at the traj rate, not the servo rate.
   OLD VERSION:
   In the old version, there are four sets of code to generate actualPos.
   One for each operating mode, and one for when motion is disabled.
   The code for coord and teleop modes is identical.  The code for free
   mode is somewhat different, in particular to deal with the case where
   one or more axes are not homed.  The disabled code is quite similar,
   but not identical, to the coord mode code.  In general, the code
   calculates actualPos by applying the forward kins to (6).  However,
   where forward kins are not available, actualPos is either copied
   from (1) (assumes no following error), or simply left alone.
   These special cases are handled differently for each operating mode.
   NEW VERSION:
   I would like to both simplify and relocate this.  As far as I can
   tell, actualPos should _always_ be the best estimate of the actual
   machine position in Cartesean coordinates.  So it should always be
   calculated the same way.
   In addition to always using the same code to calculate actualPos,
   I want to move that code.  It is really a feedback calculation, and
   as such it belongs with the rest of the feedback calculations early
   in control.c, not as part of the output generation code as it is now.
   Ideally, actualPos would always be calculated by applying forward
   kinematics to (6).  However, forward kinematics may not be available,
   or they may be unusable because one or more axes aren't homed.  In
   that case, the options are: A) fake it by copying (1), or B) admit
   that we don't really know the Cartesean coordinates, and simply
   don't update actualPos.  Whatever approach is used, I can see no
   reason not to do it the same way regardless of the operating mode.
   I would propose the following:  If there are forward kins, use them,
   unless they don't work because of unhomed axes or other problems,
   in which case do (B).  If no forward kins, do (A), since otherwise
   actualPos would _never_ get updated.

*/


static void compute_screw_comp(void)
{
    for (int joint_num = 0; joint_num < ALL_JOINTS; joint_num++) {
        emcmot_joint_t *joint = &joints[joint_num];
        if (!GET_JOINT_ACTIVE_FLAG(joint)) {
            continue;
        }
        motion_joint_compensate(joint, &joint->comp, servo_period,
                emcmotStatus->net_feed_scale, &rust_joint_io);
    }
}

/*! \todo FIXME - once the HAL refactor is done so that metadata isn't stored
   in shared memory, I want to seriously consider moving some of the
   structures into the HAL memory block.  This will eliminate most of
   this useless copying, and make nearly everything accessible to
   halscope and halmeter for debugging.
*/

typedef struct {
    double upm, ipm, ips, mmpm, mmps;
} RustFeedOutput;

extern RustFeedOutput motion_feed_output(int, int, double, double);
extern double motion_motor_command(double, double, double);
extern double motion_free_velocity(const emcmot_joint_t *, size_t, const RustJointFields *);
extern void motion_publish_joint(const emcmot_joint_t *, emcmot_joint_status_t *, bool, bool,
        const RustJointFields *, const RustJointIoFields *);
extern void motion_publish_step(int *, int *, int, int, void (*)(void));

_Static_assert(EMC_MOTION_TYPE_FEED == 2 && EMC_MOTION_TYPE_ARC == 3, "Rust feed output types");
_Static_assert(offsetof(emcmot_joint_status_t, homed) == 2
        && offsetof(emcmot_joint_status_t, homing) == 3
        && offsetof(emcmot_joint_status_t, max_ferror) ==
            offsetof(emcmot_joint_status_t, pos_cmd) + 10 * sizeof(double),
        "Rust joint status layout");

static void status_pause_trajectory(void)
{
    tpPause(&emcmotInternal->coord_tp);
}

static void output_to_hal(void)
{
    int joint_num, spindle_num;
    emcmot_joint_t *joint;
    joint_hal_t *joint_data;
    static int old_motion_index[EMCMOT_MAX_SPINDLES] = {0};
    static int old_hal_index[EMCMOT_MAX_SPINDLES] = {0};

    /* output machine info to HAL for scoping, etc */
    *(emcmot_hal_data->motion_enabled) = GET_MOTION_ENABLE_FLAG();
    *(emcmot_hal_data->in_position) = GET_MOTION_INPOS_FLAG();
    *(emcmot_hal_data->coord_mode) = GET_MOTION_COORD_FLAG();
    *(emcmot_hal_data->teleop_mode) = GET_MOTION_TELEOP_FLAG();
    *(emcmot_hal_data->coord_error) = GET_MOTION_ERROR_FLAG();
    *(emcmot_hal_data->on_soft_limit) = emcmotStatus->on_soft_limit;

    RustFeedOutput feed = motion_feed_output(emcmotStatus->motionType,
            !!(emcmotStatus->tag.packed_flags & (1 << GM_FLAG_UNITS)),
            emcmotStatus->tag.fields_float[GM_FIELD_FLOAT_FEED], emcmotStatus->net_feed_scale);
    *emcmot_hal_data->feed_upm = feed.upm;
    *emcmot_hal_data->feed_inches_per_minute = feed.ipm;
    *emcmot_hal_data->feed_inches_per_second = feed.ips;
    *emcmot_hal_data->feed_mm_per_minute = feed.mmpm;
    *emcmot_hal_data->feed_mm_per_second = feed.mmps;

    for (spindle_num = 0; spindle_num < emcmotConfig->numSpindles; spindle_num++){
        double speed = motion_spindle_output(&emcmotStatus->spindle_status[spindle_num],
                emcmotStatus->carte_pos_cmd.tran.x);

	*(emcmot_hal_data->spindle[spindle_num].spindle_speed_out) = speed;
	*(emcmot_hal_data->spindle[spindle_num].spindle_speed_out_rps) = speed/60.;
	*(emcmot_hal_data->spindle[spindle_num].spindle_speed_out_abs) = fabs(speed);
	*(emcmot_hal_data->spindle[spindle_num].spindle_speed_out_rps_abs) = fabs(speed / 60);
	*(emcmot_hal_data->spindle[spindle_num].spindle_on) = 
        ((emcmotStatus->spindle_status[spindle_num].state) !=0) ? 1 : 0;
	*(emcmot_hal_data->spindle[spindle_num].spindle_forward) = (speed > 0) ? 1 : 0;
	*(emcmot_hal_data->spindle[spindle_num].spindle_reverse) = (speed < 0) ? 1 : 0;
	*(emcmot_hal_data->spindle[spindle_num].spindle_brake) =
		    (emcmotStatus->spindle_status[spindle_num].brake != 0) ? 1 : 0;
        // What is this for? Docs don't say
        *(emcmot_hal_data->spindle[spindle_num].spindle_speed_cmd_rps) =
				emcmotStatus->spindle_status[spindle_num].speed / 60.;
    }

    *(emcmot_hal_data->program_line) = emcmotStatus->id;
    *(emcmot_hal_data->tp_reverse) = emcmotStatus->reverse_run;
    *(emcmot_hal_data->motion_type) = emcmotStatus->motionType;
    *(emcmot_hal_data->distance_to_go) = emcmotStatus->distance_to_go;
    if(GET_MOTION_COORD_FLAG()) {
        *(emcmot_hal_data->current_vel) = emcmotStatus->current_vel;
        *(emcmot_hal_data->requested_vel) = emcmotStatus->requested_vel;
    } else if (GET_MOTION_TELEOP_FLAG()) {
        emcmotStatus->current_vel = (*emcmot_hal_data->current_vel) = axis_get_compound_velocity();
        *(emcmot_hal_data->requested_vel) = 0.0;
    } else {
        emcmotStatus->current_vel = motion_free_velocity(joints, ALL_JOINTS, &rust_joint);
        *emcmot_hal_data->current_vel = emcmotStatus->current_vel;
        *(emcmot_hal_data->requested_vel) = 0.0;
    }

    /* These params can be used to examine any internal variable. */
    /* Change the following lines to assign the variable you want to observe
       to one of the debug parameters.  You can also comment out these lines
       and copy elsewhere if you want to observe an automatic variable that
       isn't in scope here. */
    emcmot_hal_data->debug_bit_0 = joints[1].free_tp.active;
    emcmot_hal_data->debug_bit_1 = emcmotStatus->enables_new & AF_ENABLED;
    emcmot_hal_data->debug_float_0 = emcmotStatus->spindle_status[0].speed;
    emcmot_hal_data->debug_float_1 = emcmotStatus->spindleSync;
    emcmot_hal_data->debug_float_2 = emcmotStatus->vel;
    emcmot_hal_data->debug_float_3 = emcmotStatus->spindle_status[0].net_scale;
    emcmot_hal_data->debug_s32_0 = emcmotStatus->overrideLimitMask;
    emcmot_hal_data->debug_s32_1 = emcmotStatus->tcqlen;

    /* two way handshaking for the spindle encoder */
    for (spindle_num = 0; spindle_num < emcmotConfig->numSpindles; spindle_num++){
        unsigned int index = motion_spindle_index(
                emcmotStatus->spindle_status[spindle_num].spindle_index_enable,
                *emcmot_hal_data->spindle[spindle_num].spindle_index_enable,
                old_motion_index[spindle_num], old_hal_index[spindle_num]);
        if (index & 1) *emcmot_hal_data->spindle[spindle_num].spindle_index_enable = 1;
        if (index & 2) emcmotStatus->spindle_status[spindle_num].spindle_index_enable = 0;

		old_motion_index[spindle_num] =
				emcmotStatus->spindle_status[spindle_num].spindle_index_enable;
		old_hal_index[spindle_num] =
				*emcmot_hal_data->spindle[spindle_num].spindle_index_enable;
    }

    *(emcmot_hal_data->tooloffset_x) = emcmotStatus->tool_offset.tran.x;
    *(emcmot_hal_data->tooloffset_y) = emcmotStatus->tool_offset.tran.y;
    *(emcmot_hal_data->tooloffset_z) = emcmotStatus->tool_offset.tran.z;
    *(emcmot_hal_data->tooloffset_a) = emcmotStatus->tool_offset.a;
    *(emcmot_hal_data->tooloffset_b) = emcmotStatus->tool_offset.b;
    *(emcmot_hal_data->tooloffset_c) = emcmotStatus->tool_offset.c;
    *(emcmot_hal_data->tooloffset_u) = emcmotStatus->tool_offset.u;
    *(emcmot_hal_data->tooloffset_v) = emcmotStatus->tool_offset.v;
    *(emcmot_hal_data->tooloffset_w) = emcmotStatus->tool_offset.w;

    /* output joint info to HAL for scoping, etc */
    for (joint_num = 0; joint_num < ALL_JOINTS; joint_num++) {
	/* point to joint struct */
	joint = &joints[joint_num];
	joint_data = &(emcmot_hal_data->joint[joint_num]);

	/* apply backlash and motor offset to output */
        joint->motor_pos_cmd = motion_motor_command(joint->pos_cmd, joint->backlash_filt, joint->motor_offset);
	/* point to HAL data */
	/* write to HAL pins */
	*(joint_data->motor_offset) = joint->motor_offset;
	*(joint_data->motor_pos_cmd) = joint->motor_pos_cmd;
	*(joint_data->joint_pos_cmd) = joint->pos_cmd;
	*(joint_data->joint_pos_fb) = joint->pos_fb;
	*(joint_data->amp_enable) = GET_JOINT_ENABLE_FLAG(joint);

	*(joint_data->coarse_pos_cmd) = joint->coarse_pos;
	*(joint_data->joint_vel_cmd) = joint->vel_cmd;
	*(joint_data->joint_acc_cmd) = joint->acc_cmd;
	*(joint_data->backlash_corr) = joint->backlash_corr;
	*(joint_data->backlash_filt) = joint->backlash_filt;
	*(joint_data->backlash_vel) = joint->backlash_vel;
	*(joint_data->f_error) = joint->ferror;
	*(joint_data->f_error_lim) = joint->ferror_limit;

	*(joint_data->free_pos_cmd) = joint->free_tp.pos_cmd;
	*(joint_data->free_vel_lim) = joint->free_tp.max_vel;
	*(joint_data->free_tp_enable) = joint->free_tp.enable;
	*(joint_data->kb_jjog_active) = joint->kb_jjog_active;
	*(joint_data->wheel_jjog_active) = joint->wheel_jjog_active;

	*(joint_data->active) = GET_JOINT_ACTIVE_FLAG(joint);
	*(joint_data->in_position) = GET_JOINT_INPOS_FLAG(joint);
	*(joint_data->error) = GET_JOINT_ERROR_FLAG(joint);
	*(joint_data->phl) = GET_JOINT_PHL_FLAG(joint);
	*(joint_data->nhl) = GET_JOINT_NHL_FLAG(joint);
	*(joint_data->f_errored) = GET_JOINT_FERROR_FLAG(joint);
	*(joint_data->faulted) = GET_JOINT_FAULT_FLAG(joint);

        // conditionally remove outstanding requests to unlock rotaries:
        if  ( !GET_MOTION_ENABLE_FLAG() && (joint_is_lockable(joint_num))) {
             *(joint_data->unlock) = 0;
        }

	if (IS_EXTRA_JOINT(joint_num) && get_homed(joint_num)) {
	    // passthru posthome_cmd with motor_offset
	    // to hal pin: joint.N.motor-pos-cmd
	    extrajoint_hal_t *ejoint_data;
	    int e = joint_num - NO_OF_KINS_JOINTS;
	    ejoint_data = &(emcmot_hal_data->ejoint[e]);
	    *(joint_data->motor_pos_cmd) = *(ejoint_data->posthome_cmd)
	                                 + joint->motor_offset;
	    continue;
	}
    } // for joint_num

    axis_output_to_hal(pcmd_p);

    *(emcmot_hal_data->jog_is_active) = axis_jog_is_active() || joint_jog_is_active();

}

static void update_status(void)
{
    int joint_num, axis_num, dio, aio, misc_error;
    emcmot_joint_t *joint;
    emcmot_joint_status_t *joint_status;
    emcmot_axis_status_t *axis_status;
#ifdef WATCH_FLAGS
    static int old_joint_flags[8];
    static int old_motion_flag;
#endif

    /* copy status info from private joint structure to status
       struct in shared memory */
    for (joint_num = 0; joint_num < ALL_JOINTS; joint_num++) {
	/* point to joint data */
	joint = &joints[joint_num];
	/* point to joint status */
	joint_status = &(emcmotStatus->joint_status[joint_num]);
	/* copy stuff */
#ifdef WATCH_FLAGS
	/*! \todo FIXME - this is for debugging */
	if ( old_joint_flags[joint_num] != joint->flag ) {
	    rtapi_print ( "Joint %d flag %04X -> %04X\n", joint_num, old_joint_flags[joint_num], joint->flag );
	    old_joint_flags[joint_num] = joint->flag;
	}
#endif
        motion_publish_joint(joint, joint_status, get_homed(joint_num), get_homing(joint_num),
                &rust_joint, &rust_joint_io);
    }
    if (get_allhomed()) {
        *emcmot_hal_data->is_all_homed = 1;
    } else {
        *emcmot_hal_data->is_all_homed = 0;
    }


    for (axis_num = 0; axis_num < EMCMOT_MAX_AXIS; axis_num++) {
        /* point to axis status */
        axis_status = &(emcmotStatus->axis_status[axis_num]);

        axis_status->teleop_vel_cmd = axis_get_teleop_vel_cmd(axis_num);
        axis_status->max_pos_limit = axis_get_max_pos_limit(axis_num);
        axis_status->min_pos_limit = axis_get_min_pos_limit(axis_num);
    }
    emcmotStatus->eoffset_pose.tran.x = axis_get_ext_offset_curr_pos(0);
    emcmotStatus->eoffset_pose.tran.y = axis_get_ext_offset_curr_pos(1);
    emcmotStatus->eoffset_pose.tran.z = axis_get_ext_offset_curr_pos(2);
    emcmotStatus->eoffset_pose.a      = axis_get_ext_offset_curr_pos(3);
    emcmotStatus->eoffset_pose.b      = axis_get_ext_offset_curr_pos(4);
    emcmotStatus->eoffset_pose.c      = axis_get_ext_offset_curr_pos(5);
    emcmotStatus->eoffset_pose.u      = axis_get_ext_offset_curr_pos(6);
    emcmotStatus->eoffset_pose.v      = axis_get_ext_offset_curr_pos(7);
    emcmotStatus->eoffset_pose.w      = axis_get_ext_offset_curr_pos(8);

    emcmotStatus->external_offsets_applied = *(emcmot_hal_data->eoffset_active);

    for (dio = 0; dio < emcmotConfig->numDIO; dio++) {
	emcmotStatus->synch_di[dio] = *(emcmot_hal_data->synch_di[dio]);
	emcmotStatus->synch_do[dio] = *(emcmot_hal_data->synch_do[dio]);
    }

    for (aio = 0; aio < emcmotConfig->numAIO; aio++) {
	emcmotStatus->analog_input[aio] = *(emcmot_hal_data->analog_input[aio]);
	emcmotStatus->analog_output[aio] = *(emcmot_hal_data->analog_output[aio]);
    }

    for (misc_error=0; misc_error < emcmotConfig->numMiscError; misc_error++){
      emcmotStatus->misc_error[misc_error] = *(emcmot_hal_data->misc_error[misc_error]);
    }

    emcmotStatus->jogging_active = *(emcmot_hal_data->jog_is_active);

    /*! \todo FIXME - the rest of this function is stuff that was apparently
       dropped in the initial move from emcmot.c to control.c.  I
       don't know how much is still needed, and how much is baggage.
    */

    /* motion emcmotInternal->coord_tp status */
    emcmotStatus->depth = tpQueueDepth(&emcmotInternal->coord_tp);
    emcmotStatus->activeDepth = tpActiveDepth(&emcmotInternal->coord_tp);
    emcmotStatus->id = tpGetExecId(&emcmotInternal->coord_tp);
    //KLUDGE add an API call for this
    emcmotStatus->reverse_run = emcmotInternal->coord_tp.reverse_run;
    emcmotStatus->tag = tpGetExecTag(&emcmotInternal->coord_tp);
    emcmotStatus->motionType = tpGetMotionType(&emcmotInternal->coord_tp);
    emcmotStatus->queueFull = tcqFull(&emcmotInternal->coord_tp.queue);

    /* check to see if we should pause in order to implement
       single emcmotStatus->stepping */

    motion_publish_step(&emcmotStatus->stepping, &emcmotStatus->paused, emcmotInternal->idForStep,
            emcmotStatus->id, status_pause_trajectory);
#ifdef WATCH_FLAGS
    /*! \todo FIXME - this is for debugging */
    if ( old_motion_flag != emcmotStatus->motionFlag ) {
	rtapi_print ( "Motion flag %04X -> %04X\n", old_motion_flag, emcmotStatus->motionFlag );
	old_motion_flag = emcmotStatus->motionFlag;
    }
#endif
}