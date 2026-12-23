/********************************************************************
* Description: tp.c
*   Trajectory planner based on TC elements
*
*   Derived from a work by Fred Proctor & Will Shackleford
*
* Author:
* License: GPL Version 2
* System: Linux
*
* Copyright (c) 2004 All rights reserved.
********************************************************************/
#include "rtapi.h"              /* rtapi_print_msg */
#include "posemath.h"           /* Geometry types & functions */
#include "emcpose.h"
#include "rtapi_math.h"
#include "motion.h"
#include "tp.h"
#include "tc.h"
#include "motion_types.h"
#include "spherical_arc.h"
#include "blendmath.h"
#include "axis.h"
#include <stddef.h>
//KLUDGE Don't include all of emc.hh here, just hand-copy the TERM COND
//definitions until we can break the emc constants out into a separate file.
//#include "emc.hh"
#define EMC_TRAJ_TERM_COND_STOP  0
#define EMC_TRAJ_TERM_COND_EXACT 1
#define EMC_TRAJ_TERM_COND_BLEND 2

/**
 * @section tpdebugflags TP debugging flags
 * Enable / disable various debugging functions here.
 * These flags control debug printing from RTAPI. These functions are
 * admittedly kludged on top of the existing rtapi_print framework. As written,
 * though, it's an easy way to selectively compile functions as static or not,
 * and selectively compile in assertions and debug printing.
 */

#include "tp_debug.h"

_Static_assert(EMCMOT_MAX_DIO == 64 && EMCMOT_MAX_AIO == 64, "Rust syncdio_t layout");
typedef struct PlannerControlFields PlannerControlFields;
static const PlannerControlFields rust_control;
extern int planner_clear_live(TP_STRUCT *, TC_QUEUE_STRUCT *, emcmot_status_t *,
        const PlannerControlFields *);
extern int planner_init_live(TP_STRUCT *, TC_QUEUE_STRUCT *, emcmot_status_t *,
        const PmCartesian *, const PmCartesian *, const PlannerControlFields *);
extern int planner_pause_live(TP_STRUCT *, int, const PlannerControlFields *);
extern int planner_abort_live(TP_STRUCT *, const PlannerControlFields *);
extern int planner_set_direction_live(TP_STRUCT *, const emcmot_status_t *, int,
        const PlannerControlFields *);
extern int planner_set_termination_live(TP_STRUCT *, int, double, const PlannerControlFields *);
extern int planner_set_spindle_sync_live(TP_STRUCT *, int, double, int, const PlannerControlFields *);
extern void planner_io_clear(syncdio_t *);
extern int planner_io_set_digital(syncdio_t *, int, unsigned char);
extern int planner_io_set_analog(syncdio_t *, int, double);
extern void planner_io_emit(syncdio_t *, int, int, void (*)(int, char), void (*)(int, double));
extern int planner_tap_layout(size_t, size_t);
typedef struct {
    EmcPose end;
    PmCartesian center, normal;
    double velocity, maximum_velocity, acceleration, reversal_scale;
    int kind, canon, turns, indexer, at_speed;
    unsigned char enables;
} PlannerMoveRequest;
static int tpEnqueueRust(TP_STRUCT *, TC_STRUCT *, const PlannerMoveRequest *);


// FIXME: turn off this feature, which causes blends between rapids to
// use the feed override instead of the rapid override
#undef TP_SHOW_BLENDS

#define TP_OPTIMIZATION_LAZY

#define MAKE_TP_HAL_PINS
#undef  MAKE_TP_HAL_PINS

// api for tpCreate() inherits a component id  provision to include hal pins:
// (not used by the this default tp implementation but may
//  be used in alternate user-built implementations)
#ifdef  MAKE_TP_HAL_PINS // {
#include "hal.h"
#endif // }

static emcmot_status_t *emcmotStatus;
static emcmot_config_t *emcmotConfig;

//==========================================================
// tp module interface
// motmod function ptrs for functions called by tp:
static void(  *_DioWrite)(int,char);
static void(  *_AioWrite)(int,double);
static void(  *_SetRotaryUnlock)(int,int);
static int (  *_GetRotaryIsUnlocked)(int);
static double(*_axis_get_vel_limit)(int);
static double(*_axis_get_acc_limit)(int);

void tpMotFunctions(void(  *pDioWrite)(int,char)
                   ,void(  *pAioWrite)(int,double)
                   ,void(  *pSetRotaryUnlock)(int,int)
                   ,int (  *pGetRotaryIsUnlocked)(int)
                   ,double(*paxis_get_vel_limit)(int)
                   ,double(*paxis_get_acc_limit)(int)
                   )
{
    _DioWrite            = *pDioWrite;
    _AioWrite            = *pAioWrite;
    _SetRotaryUnlock     = *pSetRotaryUnlock;
    _GetRotaryIsUnlocked = *pGetRotaryIsUnlocked;
    _axis_get_vel_limit  = *paxis_get_vel_limit;
    _axis_get_acc_limit  = *paxis_get_acc_limit;
}

void tpMotData(emcmot_status_t *pstatus
              ,emcmot_config_t *pconfig
              )
{
    emcmotStatus = pstatus;
    emcmotConfig = pconfig;
}
//=========================================================

/** static function primitives (ugly but less of a pain than moving code around)*/

#ifdef TC_DEBUG
STATIC inline double tpGetMaxTargetVel(TP_STRUCT const * const tp, TC_STRUCT const * const tc);
#endif

/**
 * @section tpcheck Internal state check functions.
 * These functions compartmentalize some of the messy state checks.
 * Hopefully this makes changes easier to track as much of the churn will be on small functions.
 */


/**
 * @section tpgetset Internal Get/Set functions
 * @brief Calculation / status functions for commonly used values.
 * These functions return the "actual" values of things like a trajectory
 * segment's feed override, while taking into account the status of tp itself.
 */




STATIC int tpGetMachineAccelBounds(PmCartesian  * const acc_bound) {
    if (!acc_bound) {
        return TP_ERR_FAIL;
    }

    acc_bound->x = _axis_get_acc_limit(0); //0==>x
    acc_bound->y = _axis_get_acc_limit(1); //1==>y
    acc_bound->z = _axis_get_acc_limit(2); //2==>z
    return TP_ERR_OK;
}


STATIC int tpGetMachineVelBounds(PmCartesian  * const vel_bound) {
    if (!vel_bound) {
        return TP_ERR_FAIL;
    }

    vel_bound->x = _axis_get_vel_limit(0); //0==>x
    vel_bound->y = _axis_get_vel_limit(1); //1==>y
    vel_bound->z = _axis_get_vel_limit(2); //2==>z
    return TP_ERR_OK;
}


#ifdef TC_DEBUG
/**
 * Get a segment's feed scale based on the current planner state and emcmotStatus.
 * @note depends on emcmotStatus for system information.
 */
STATIC double tpGetFeedScale(TP_STRUCT const * const tp,
        TC_STRUCT const * const tc) {
    if (!tc) {
        return 0.0;
    }
    //All reasons to disable feed override go here
    bool pausing = tp->pausing && (tc->synchronized == TC_SYNC_NONE || tc->synchronized == TC_SYNC_VELOCITY);
    bool aborting = tp->aborting;
    if (pausing)  {
        tc_debug_print("pausing\n");
        return 0.0;
    } else if (aborting) {
        tc_debug_print("aborting\n");
        return 0.0;
    } else if (tc->synchronized == TC_SYNC_POSITION ) {
        return 1.0;
    } else if (tc->is_blending) {
        //KLUDGE: Don't allow feed override to keep blending from overruning max velocity
        return fmin(emcmotStatus->net_feed_scale, 1.0);
    } else {
        return emcmotStatus->net_feed_scale;
    }
}


/**
 * Get target velocity for a tc based on the trajectory planner state.
 * This gives the requested velocity, capped by the segments maximum velocity.
 */
STATIC inline double tpGetRealTargetVel(TP_STRUCT const * const tp,
        TC_STRUCT const * const tc) {

    if (!tc) {
        return 0.0;
    }
    // Start with the scaled target velocity based on the current feed scale
    double v_target = tc->synchronized ? tc->target_vel : tc->reqvel;

    // Get the maximum allowed target velocity, and make sure we're below it
    return fmin(v_target * tpGetFeedScale(tp,tc), tpGetMaxTargetVel(tp, tc));
}


STATIC inline double getMaxFeedScale(TC_STRUCT const * tc)
{
    //All reasons to disable feed override go here
    if (tc && tc->synchronized == TC_SYNC_POSITION ) {
        return 1.0;
    } else {
        return emcmotConfig->maxFeedScale;
    }
}


/**
 * Get the worst-case target velocity for a segment based on the trajectory planner state.
 * Note that this factors in the user-specified velocity limit.
 */
STATIC inline double tpGetMaxTargetVel(TP_STRUCT const * const tp, TC_STRUCT const * const tc)
{
    double max_scale = emcmotConfig->maxFeedScale;
    if (tc->is_blending) {
        //KLUDGE: Don't allow feed override to keep blending from overruning max velocity
        max_scale = fmin(max_scale, 1.0);
    }
    double v_max_target = tcGetMaxTargetVel(tc, max_scale);

    /* Check if the cartesian velocity limit applies and clip the maximum
     * velocity. The vLimit is from the max velocity slider, and should
     * restrict the maximum velocity during non-synced moves and velocity
     * synchronization. However, position-synced moves have the target velocity
     * computed in the TP, so it would disrupt position tracking to apply this
     * limit here.
     */
    if (!tcPureRotaryCheck(tc) && (tc->synchronized != TC_SYNC_POSITION)){
        /*tc_debug_print("Cartesian velocity limit active\n");*/
        v_max_target = fmin(v_max_target, tp->vLimit);
    }

    return v_max_target;
}


/**
 * Get final velocity for a tc based on the trajectory planner state.
 * This function factors in the feed override and TC limits. It clamps the
 * final velocity to the maximum velocity and the next segment's target velocity
 */
STATIC inline double tpGetRealFinalVel(TP_STRUCT const * const tp,
        TC_STRUCT const * const tc, TC_STRUCT const * const nexttc) {
    /* If we're stepping, then it doesn't matter what the optimization says, we want to end at a stop.
     * If the term_cond gets changed out from under us, detect this and force final velocity to zero
     */

    if (emcmotStatus->stepping || tc->term_cond != TC_TERM_COND_TANGENT || tp->reverse_run) {
        return 0.0;
    }

    // Get target velocities for this segment and next segment
    double v_target_this = tpGetRealTargetVel(tp, tc);
    double v_target_next = 0.0;
    if (nexttc) {
        v_target_next = tpGetRealTargetVel(tp, nexttc);
    }

    tc_debug_print("v_target_next = %f\n",v_target_next);
    // Limit final velocity to minimum of this and next target velocities
    double v_target = fmin(v_target_this, v_target_next);
    return fmin(tc->finalvel, v_target);
}


#endif

/**
 * Convert the 2-part spindle position and sign to a signed double.
 */

/**
 * @section tpaccess tp class-like API
 */

/* space for trajectory planner queues, plus 10 more for safety */
/*! \todo FIXME-- default is used; dynamic is not honored */
	TC_STRUCT queueTcSpace[DEFAULT_TC_QUEUE_SIZE + 10];

/**
 * Create the trajectory planner structure with an empty queue.
 */

#ifdef MAKE_TP_HAL_PINS // {
static struct  tp_haldata {
  // Example pin pointers
  hal_u32_t *in;
  hal_u32_t *out;
  // Example parameters
  hal_float_t param_rw;
  hal_float_t param_ro;
} *tp_haldata;

static int makepins(int id) {
#define HAL_PREFIX "tp"
    int res=0;
    if (id < 0) goto error;
    tp_haldata = hal_malloc(sizeof(struct tp_haldata));
    if (!tp_haldata) goto error;

    // hal pin examples:
    res += hal_pin_u32_newf(HAL_IN ,&(tp_haldata->in) ,id,"%s.in" ,HAL_PREFIX);
    res += hal_pin_u32_newf(HAL_OUT,&(tp_haldata->out),id,"%s.out",HAL_PREFIX);

    // hal parameter examples:
    res += hal_param_float_newf(HAL_RW, &tp_haldata->param_rw,id,"%s.param-rw",HAL_PREFIX);
    res += hal_param_float_newf(HAL_RO, &tp_haldata->param_ro,id,"%s.param-ro",HAL_PREFIX);

    if (res) goto error;
    rtapi_print("@@@ %s:%s: ok\n",__FILE__,__FUNCTION__);
    return 0;  // caller issues hal_ready()
error:
    rtapi_print("\n!!! %s:%s: failed res=%d\n\n",__FILE__,__FUNCTION__,res);
    return -1;
#undef HAL_PREFIX
}
#endif // }

int tpCreate(TP_STRUCT * const tp, int _queueSize,int id)
{
    if (0 == tp) {
        return TP_ERR_FAIL;
    }
    if (!planner_tap_layout(sizeof(PmRigidTap), offsetof(PmRigidTap, previous_spindlepos))) {
        rtapi_print_msg(RTAPI_MSG_ERR, "Rust PmRigidTap layout does not match the C build\n");
        return TP_ERR_FAIL;
    }

    if (_queueSize <= 0) {
        tp->queueSize = TP_DEFAULT_QUEUE_SIZE;
    } else {
        tp->queueSize = _queueSize;
    }
    TC_STRUCT * const tcSpace = queueTcSpace;

    /* create the queue */
    if (-1 == tcqCreate(&tp->queue, tp->queueSize, tcSpace)) {
        return TP_ERR_FAIL;
    }

#ifdef MAKE_TP_HAL_PINS // {
    if (-1 == makepins(id)) {
        return TP_ERR_FAIL;
    }
#endif // }

    /* init the rest of our data */
    return tpInit(tp);
}

/**
 * Clears any potential DIO toggles and anychanged.
 * If any DIOs need to be changed: dios[i] = 1, DIO needs to get turned on, -1
 * = off
 */
int tpClearDIOs(TP_STRUCT * const tp) {
    planner_io_clear(&tp->syncdio);
    return TP_ERR_OK;
}

/**
 *    "Soft initialize" the trajectory planner tp.
 *    This is a "soft" initialization in that TP_STRUCT configuration
 *    parameters (cycleTime, vMax, and aMax) are left alone, but the queue is
 *    cleared, and the flags are set to an empty, ready queue. The currentPos
 *    is left alone, and goalPos is set to this position.  This function is
 *    intended to put the motion queue in the state it would be if all queued
 *    motions finished at the current position.
 */
int tpClear(TP_STRUCT * const tp)
{
    return planner_clear_live(tp, &tp->queue, emcmotStatus, &rust_control);
}

/**
 * Fully initialize the tp structure.
 * Sets tp configuration to default values and calls tpClear to create a fresh,
 * empty queue.
 */
int tpInit(TP_STRUCT * const tp)
{
    if (!emcmotStatus) {
        rtapi_print("!!!tpInit: NULL emcmotStatus, bye\n\n");
        return TP_ERR_FAIL;
    }
    PmCartesian acceleration, velocity;
    tpGetMachineAccelBounds(&acceleration);
    tpGetMachineVelBounds(&velocity);
    return planner_init_live(tp, &tp->queue, emcmotStatus, &acceleration, &velocity, &rust_control);
}

/**
 * Set the cycle time for the trajectory planner.
 */
int tpSetCycleTime(TP_STRUCT * const tp, double secs)
{
    if (0 == tp || secs <= 0.0) {
        return TP_ERR_FAIL;
    }

    tp->cycleTime = secs;

    return TP_ERR_OK;
}

/**
 * Set requested velocity and absolute maximum velocity (bounded by machine).
 * This is called before adding lines or circles, specifying vMax (the velocity
 * requested by the F word) and ini_maxvel, the max velocity possible before
 * meeting a machine constraint caused by an AXIS's max velocity.  (the TP is
 * allowed to go up to this high when feed override >100% is requested)  These
 * settings apply to subsequent moves until changed.
 */
int tpSetVmax(TP_STRUCT * const tp, double vMax, double ini_maxvel)
{
    if (0 == tp || vMax <= 0.0 || ini_maxvel <= 0.0) {
        return TP_ERR_FAIL;
    }

    tp->vMax = vMax;
    tp->ini_maxvel = ini_maxvel;

    return TP_ERR_OK;
}

/**
 * Set the tool tip maximum velocity.
 * This is the [TRAJ]MAX_LINEAR_VELOCITY. This should be the max velocity of
 * const the TOOL TIP, not necessarily any particular axis. This applies to
 * subsequent moves until changed.
 */
int tpSetVlimit(TP_STRUCT * const tp, double vLimit)
{
    if (!tp) return TP_ERR_FAIL;

    if (vLimit < 0.)
        tp->vLimit = 0.;
    else
        tp->vLimit = vLimit;

    return TP_ERR_OK;
}

/** Sets the max acceleration for the trajectory planner. */
int tpSetAmax(TP_STRUCT * const tp, double aMax)
{
    if (0 == tp || aMax <= 0.0) {
        return TP_ERR_FAIL;
    }

    tp->aMax = aMax;

    return TP_ERR_OK;
}

/**
 * Sets the id that will be used for the next appended motions.
 * nextId is incremented so that the next time a motion is appended its id will
 * be one more than the previous one, modulo a signed int. If you want your own
 * ids for each motion, call this before each motion you append and stick what
 * you want in here.
 */
int tpSetId(TP_STRUCT * const tp, int id)
{

    if (!MOTION_ID_VALID(id)) {
        rtapi_print_msg(RTAPI_MSG_ERR, "tpSetId: invalid motion id %d\n", id);
        return TP_ERR_FAIL;
    }

    if (0 == tp) {
        return TP_ERR_FAIL;
    }

    tp->nextId = id;

    return TP_ERR_OK;
}

/** Returns the id of the last motion that is currently
  executing.*/
int tpGetExecId(TP_STRUCT * const tp)
{
    if (0 == tp) {
        return TP_ERR_FAIL;
    }

    return tp->execId;
}

struct state_tag_t tpGetExecTag(TP_STRUCT * const tp)
{
    if (0 == tp) {
        struct state_tag_t empty = {{0}};
        return empty;
    }

    return tp->execTag;
}


/**
 * Sets the termination condition for all subsequent queued moves.
 * If cond is TC_TERM_COND_STOP, motion comes to a stop before a subsequent move
 * begins. If cond is TC_TERM_COND_PARABOLIC, the following move is begun when the
 * current move slows below a calculated blend velocity.
 */
int tpSetTermCond(TP_STRUCT * const tp, int cond, double tolerance)
{
    return planner_set_termination_live(tp, cond, tolerance, &rust_control);
}

/**
 * Used to tell the tp the initial position.
 * It sets the current position AND the goal position to be the same.  Used
 * only at TP initialization and when switching modes.
 */
int tpSetPos(TP_STRUCT * const tp, EmcPose const * const pos)
{
    if (0 == tp) {
        return TP_ERR_FAIL;
    }

    int res_invalid = tpSetCurrentPos(tp, pos);
    if (res_invalid) {
        return TP_ERR_FAIL;
    }

    tp->goalPos = *pos;
    return TP_ERR_OK;
}


/**
 * Set current position.
 * It sets the current position AND the goal position to be the same.  Used
 * only at TP initialization and when switching modes.
 */
int tpSetCurrentPos(TP_STRUCT * const tp, EmcPose const * const pos)
{
    if (0 == tp) {
        return TP_ERR_FAIL;
    }

    if (emcPoseValid(pos)) {
        tp->currentPos = *pos;
        return TP_ERR_OK;
    } else {
        rtapi_print_msg(RTAPI_MSG_ERR, "Tried to set invalid pose in tpSetCurrentPos on id %d!"
                "pos is %.12g, %.12g, %.12g\n",
                tp->execId,
                pos->tran.x,
                pos->tran.y,
                pos->tran.z);
        return TP_ERR_INVALID;
    }
}


int tpAddCurrentPos(TP_STRUCT * const tp, EmcPose const * const disp)
{
    if (!tp || !disp) {
        return TP_ERR_MISSING_INPUT;
    }

    if (emcPoseValid(disp)) {
        emcPoseSelfAdd(&tp->currentPos, disp);
        return TP_ERR_OK;
    } else {
        rtapi_print_msg(RTAPI_MSG_ERR, "Tried to set invalid pose in tpAddCurrentPos on id %d!"
                "disp is %.12g, %.12g, %.12g\n",
                tp->execId,
                disp->tran.x,
                disp->tran.y,
                disp->tran.z);
        return TP_ERR_INVALID;
    }
}


/**
 * Check for valid tp before queueing additional moves.
 */
int tpErrorCheck(TP_STRUCT const * const tp) {

    if (!tp) {
        rtapi_print_msg(RTAPI_MSG_ERR, "TP is null\n");
        return TP_ERR_FAIL;
    }
    if (tp->aborting) {
        rtapi_print_msg(RTAPI_MSG_ERR, "TP is aborting\n");
        return TP_ERR_FAIL;
    }
    return TP_ERR_OK;
}


/**
 * Find the "peak" velocity a segment can achieve if its velocity profile is triangular.
 * This is used to estimate blend velocity, though by itself is not enough
 * (since requested velocity and max velocity could be lower).
 */




/**
 * Adds a rigid tap cycle to the motion queue.
 */
int tpAddRigidTap(TP_STRUCT * const tp,
        EmcPose end,
        double vel,
        double ini_maxvel,
        double acc,
        unsigned char enables,
        double scale,
        struct state_tag_t tag) {

    if (tpErrorCheck(tp)) {
        return TP_ERR_FAIL;
    }

    TC_STRUCT tc = {.tag = tag};
    const PlannerMoveRequest request = {
        .end = end, .velocity = vel, .maximum_velocity = ini_maxvel,
        .acceleration = acc, .reversal_scale = scale, .kind = TC_RIGIDTAP,
        .enables = enables,
    };
    return tpEnqueueRust(tp, &tc, &request);
}


/**
 * Based on the nth and (n-1)th segment, find a safe final velocity for the (n-1)th segment.
 * This function also caps the target velocity if velocity ramping is enabled. If we
 * don't do this, then the linear segments (with higher tangential
 * acceleration) will speed up and slow down to reach their target velocity,
 * creating "humps" in the velocity profile.
 */





//TODO final setup steps as separate functions
//
/**
 * Add a straight line to the tc queue.
 * end of the previous move to the new end specified here at the
 * currently-active accel and vel settings from the tp struct.
 */

int tpAddLine(TP_STRUCT * const tp, EmcPose end, int canon_motion_type,
            double vel, double ini_maxvel, double acc, unsigned char enables,
            char atspeed, int indexer_jnum, struct state_tag_t tag)
{
    if (tpErrorCheck(tp) < 0) {
        return TP_ERR_FAIL;
    }
    TC_STRUCT tc = {.tag = tag};
    const PlannerMoveRequest request = {
        .end = end, .velocity = vel, .maximum_velocity = ini_maxvel,
        .acceleration = acc, .kind = TC_LINEAR, .canon = canon_motion_type,
        .indexer = indexer_jnum, .at_speed = atspeed, .enables = enables,
    };
    return tpEnqueueRust(tp, &tc, &request);
}


/**
 * Adds a circular (circle, arc, helix) move from the end of the
 * last move to this new position.
 *
 * @param end is the xyz/abc point of the destination.
 *
 * see pmCircleInit for further details on how arcs are specified. Note that
 * degenerate arcs/circles are not allowed. We are guaranteed to have a move in
 * xyz so the target is always the circle/arc/helical length.
 */
int tpAddCircle(TP_STRUCT * const tp,
        EmcPose end,
        PmCartesian center,
        PmCartesian normal,
        int turn,
        int canon_motion_type,
        double vel,
        double ini_maxvel,
        double acc,
        unsigned char enables,
        char atspeed,
        struct state_tag_t tag)
{
    if (tpErrorCheck(tp)<0) {
        return TP_ERR_FAIL;
    }

    TC_STRUCT tc = {.tag = tag};
    const PlannerMoveRequest request = {
        .end = end, .center = center, .normal = normal, .velocity = vel,
        .maximum_velocity = ini_maxvel, .acceleration = acc, .kind = TC_CIRCULAR,
        .canon = canon_motion_type, .turns = turn, .at_speed = atspeed, .enables = enables,
    };
    return tpEnqueueRust(tp, &tc, &request);
}



#ifdef TC_DEBUG
STATIC void tpDebugCycleInfo(TP_STRUCT const * const tp, TC_STRUCT const * const tc, TC_STRUCT const * const nexttc, double acc) {
#ifdef TC_DEBUG
    // Find maximum allowed velocity from feed and machine limits
    double tc_target_vel = tpGetRealTargetVel(tp, tc);
    // Store a copy of final velocity
    double tc_finalvel = tpGetRealFinalVel(tp, tc, nexttc);

    /* Debug Output */
    tc_debug_print("tc state: vr = %f, vf = %f, maxvel = %f\n",
            tc_target_vel, tc_finalvel, tc->maxvel);
    tc_debug_print("          currentvel = %f, fs = %f, tc = %f, term = %d\n",
            tc->currentvel, tpGetFeedScale(tp,tc), tc->cycle_time, tc->term_cond);
    tc_debug_print("          acc = %f, T = %f, DTG = %.12g\n", acc,
            tcGetTarget(tc,tp->reverse_run), tcGetDistanceToGo(tc,tp->reverse_run));
    tc_debug_print("          reverse_run = %d\n", tp->reverse_run);
    tc_debug_print("          motion type %d\n", tc->motion_type);

    if (tc->on_final_decel) {
        rtapi_print(" on final decel\n");
    }
#endif
}
#endif


void tpToggleDIOs(TC_STRUCT * const tc) {
    planner_io_emit(&tc->syncdio, emcmotConfig->numDIO, emcmotConfig->numAIO, _DioWrite, _AioWrite);
}









/** Wrapper function to unlock rotary axes */
STATIC void tpSetRotaryUnlock(int axis, int unlock) {
    _SetRotaryUnlock(axis, unlock);
}

/** Wrapper function to check rotary axis lock */
STATIC int tpGetRotaryIsUnlocked(int axis) {
    return _GetRotaryIsUnlocked(axis);
}




STATIC int tpAllSpindlesAtSpeed(void)
{
    for (int s = 0; s < emcmotConfig->numSpindles; ++s) {
        if (!emcmotStatus->spindle_status[s].at_speed) {
            return 0;
        }
    }
    return 1;
}














// Rust receives the offsets from this build instead of duplicating TC_STRUCT.
typedef struct {
    size_t motion, sync, splitting, remove, progress, target;
    size_t termination, period, velocity, exit;
    size_t id, active, canon, acceleration_mode, final_velocity, at_speed;
    size_t indexer, blending_next, final_decel, is_blending, sync_accel, pitch;
    size_t active_depth, enables, requested_velocity, tag;
    size_t target_velocity, blend_start, blend_velocity;
    size_t maximum_velocity, geometry;
    size_t acceleration, tangential_ratio, kink_accel_prev, kink_accel_next;
    size_t blend_prev, tolerance, finalized, optimization_state;
} PlannerCycleFields;

typedef struct {
    size_t position, goal, done, depth, active_depth, aborting, pausing, exec_id;
    size_t motion, sync, reverse, spindle_offset, spindle_revs, waiting_index, waiting_speed;
    size_t exec_tag, tag_size, velocity_limit;
} PlannerFields;

typedef struct {
    size_t queue_length, requested_velocity, velocity, spindle_sync;
    size_t distance_to_go, distance, enables_new, enables_queued, net_feed_scale, stepping;
} PlannerMotionFields;

typedef struct {
    size_t index_enable, revolutions, direction, feedback_speed, command_speed;
} PlannerSpindleFields;

typedef struct {
    PlannerCycleFields fields;
    PlannerFields planner_fields;
    PlannerMotionFields motion_fields;
    PlannerSpindleFields spindle_fields;
    int (*all_spindles_ready)(void);
    spindle_status_t *(*selected_spindle)(TP_STRUCT *);
    void (*set_rotary_unlock)(int, int);
    int (*rotary_unlocked)(int);
    void (*stale_wait)(int, int, int);
    void (*pop_error)(int);
    void (*split_error)(const TC_STRUCT *, double);
    void (*debug_step)(const TP_STRUCT *, const TC_STRUCT *, const TC_STRUCT *, double);
    void (*write_io)(TC_STRUCT *);
    int (*get_pose)(const TC_STRUCT *, int, EmcPose *);
    void (*invalid_displacement)(const TP_STRUCT *, const EmcPose *);
    void (*invalid_termination)(const TC_STRUCT *);
} PlannerCycleOps;

extern int planner_run_cycle(TP_STRUCT *, TC_QUEUE_STRUCT *, size_t, double, int,
        emcmot_status_t *, double, double, const PlannerCycleOps *);
_Static_assert(sizeof(EmcPose) == 9 * sizeof(double), "Rust EmcPose layout");
_Static_assert(offsetof(EmcPose, a) == 3 * sizeof(double) &&
               offsetof(EmcPose, u) == 6 * sizeof(double), "Rust EmcPose offsets");

static spindle_status_t *tpSelectedSpindle(TP_STRUCT *tp)
{
    return &emcmotStatus->spindle_status[tp->spindle.spindle_num];
}

static void tpReportStaleWait(int previous, int current, int index_wait)
{
    rtapi_print_msg(RTAPI_MSG_ERR, "Was waiting for %s on motion id %d, but reached id %d\n",
            index_wait ? "index" : "atspeed", previous, current);
}

static void tpReportPopError(int result)
{
    rtapi_print_msg(RTAPI_MSG_ERR, "Got error %d from tcqPop!\n", result);
}

static void tpReportSplitError(const TC_STRUCT *tc, double time)
{
    rtapi_print_msg(RTAPI_MSG_ERR,
            "already splitting on id %d with cycle time %.16g, dx = %.16g, split time %.12g\n",
            tc->id, tc->cycle_time, tc->target - tc->progress, time);
}

static void tpReportInvalidTermination(const TC_STRUCT *tc)
{
    rtapi_print_msg(RTAPI_MSG_ERR, "unknown term cond %d in segment %d\n", tc->term_cond, tc->id);
}

static void tpReportInvalidDisplacement(const TP_STRUCT *tp, const EmcPose *disp)
{
    rtapi_print_msg(RTAPI_MSG_ERR, "Invalid displacement on id %d: (%.12g, %.12g, %.12g)\n",
            tp->execId, disp->tran.x, disp->tran.y, disp->tran.z);
}

static const PlannerCycleOps rust_cycle = {
    .fields = {
        .motion = offsetof(TC_STRUCT, motion_type),
        .sync = offsetof(TC_STRUCT, synchronized),
        .splitting = offsetof(TC_STRUCT, splitting),
        .remove = offsetof(TC_STRUCT, remove),
        .progress = offsetof(TC_STRUCT, progress),
        .target = offsetof(TC_STRUCT, target),
        .termination = offsetof(TC_STRUCT, term_cond),
        .period = offsetof(TC_STRUCT, cycle_time),
        .velocity = offsetof(TC_STRUCT, currentvel),
        .exit = offsetof(TC_STRUCT, term_vel),
        .id = offsetof(TC_STRUCT, id),
        .active = offsetof(TC_STRUCT, active),
        .canon = offsetof(TC_STRUCT, canon_motion_type),
        .acceleration_mode = offsetof(TC_STRUCT, accel_mode),
        .final_velocity = offsetof(TC_STRUCT, finalvel),
        .at_speed = offsetof(TC_STRUCT, atspeed),
        .indexer = offsetof(TC_STRUCT, indexer_jnum),
        .blending_next = offsetof(TC_STRUCT, blending_next),
        .final_decel = offsetof(TC_STRUCT, on_final_decel),
        .is_blending = offsetof(TC_STRUCT, is_blending),
        .sync_accel = offsetof(TC_STRUCT, sync_accel),
        .pitch = offsetof(TC_STRUCT, uu_per_rev),
        .active_depth = offsetof(TC_STRUCT, active_depth),
        .enables = offsetof(TC_STRUCT, enables),
        .requested_velocity = offsetof(TC_STRUCT, reqvel),
        .tag = offsetof(TC_STRUCT, tag),
        .target_velocity = offsetof(TC_STRUCT, target_vel),
        .blend_start = offsetof(TC_STRUCT, vel_at_blend_start),
        .blend_velocity = offsetof(TC_STRUCT, blend_vel),
        .maximum_velocity = offsetof(TC_STRUCT, maxvel),
        .geometry = offsetof(TC_STRUCT, coords),
        .acceleration = offsetof(TC_STRUCT, maxaccel),
        .tangential_ratio = offsetof(TC_STRUCT, acc_ratio_tan),
        .kink_accel_prev = offsetof(TC_STRUCT, kink_accel_reduce_prev),
        .kink_accel_next = offsetof(TC_STRUCT, kink_accel_reduce),
        .blend_prev = offsetof(TC_STRUCT, blend_prev),
        .tolerance = offsetof(TC_STRUCT, tolerance),
        .finalized = offsetof(TC_STRUCT, finalized),
        .optimization_state = offsetof(TC_STRUCT, optimization_state),
    },
    .planner_fields = {
        .position = offsetof(TP_STRUCT, currentPos),
        .goal = offsetof(TP_STRUCT, goalPos),
        .done = offsetof(TP_STRUCT, done),
        .depth = offsetof(TP_STRUCT, depth),
        .active_depth = offsetof(TP_STRUCT, activeDepth),
        .aborting = offsetof(TP_STRUCT, aborting),
        .pausing = offsetof(TP_STRUCT, pausing),
        .exec_id = offsetof(TP_STRUCT, execId),
        .motion = offsetof(TP_STRUCT, motionType),
        .sync = offsetof(TP_STRUCT, synchronized),
        .reverse = offsetof(TP_STRUCT, reverse_run),
        .spindle_offset = offsetof(TP_STRUCT, spindle.offset),
        .spindle_revs = offsetof(TP_STRUCT, spindle.revs),
        .waiting_index = offsetof(TP_STRUCT, spindle.waiting_for_index),
        .waiting_speed = offsetof(TP_STRUCT, spindle.waiting_for_atspeed),
        .exec_tag = offsetof(TP_STRUCT, execTag),
        .tag_size = sizeof(struct state_tag_t),
        .velocity_limit = offsetof(TP_STRUCT, vLimit),
    },
    .motion_fields = {
        .queue_length = offsetof(emcmot_status_t, tcqlen),
        .requested_velocity = offsetof(emcmot_status_t, requested_vel),
        .velocity = offsetof(emcmot_status_t, current_vel),
        .spindle_sync = offsetof(emcmot_status_t, spindleSync),
        .distance_to_go = offsetof(emcmot_status_t, distance_to_go),
        .distance = offsetof(emcmot_status_t, dtg),
        .enables_new = offsetof(emcmot_status_t, enables_new),
        .enables_queued = offsetof(emcmot_status_t, enables_queued),
        .net_feed_scale = offsetof(emcmot_status_t, net_feed_scale),
        .stepping = offsetof(emcmot_status_t, stepping),
    },
    .spindle_fields = {
        .index_enable = offsetof(spindle_status_t, spindle_index_enable),
        .revolutions = offsetof(spindle_status_t, spindleRevs),
        .direction = offsetof(spindle_status_t, direction),
        .feedback_speed = offsetof(spindle_status_t, spindleSpeedIn),
        .command_speed = offsetof(spindle_status_t, speed),
    },
    .all_spindles_ready = tpAllSpindlesAtSpeed,
    .selected_spindle = tpSelectedSpindle,
    .set_rotary_unlock = tpSetRotaryUnlock,
    .rotary_unlocked = tpGetRotaryIsUnlocked,
    .stale_wait = tpReportStaleWait,
    .pop_error = tpReportPopError,
    .split_error = tpReportSplitError,
#ifdef TC_DEBUG
    .debug_step = tpDebugCycleInfo,
#endif
    .write_io = tpToggleDIOs,
    .get_pose = tcGetPosReal,
    .invalid_displacement = tpReportInvalidDisplacement,
    .invalid_termination = tpReportInvalidTermination,
};

struct PlannerControlFields {
    const PlannerFields *planner;
    const PlannerMotionFields *status;
    size_t queue_size, next_id, pending_io, cycle_time;
    size_t initial_velocity, maximum_velocity, acceleration_limit, maximum_acceleration;
    size_t maximum_rotation_velocity, maximum_rotation_acceleration;
    size_t termination, tolerance, pitch, spindle_number, motion_flag;
};

_Static_assert(sizeof(EMCMOT_MOTION_FLAG) == 2 && EMCMOT_MOTION_INPOS_BIT == 2,
        "Rust planner motion flag layout");

static const PlannerControlFields rust_control = {
    .planner = &rust_cycle.planner_fields,
    .status = &rust_cycle.motion_fields,
    .queue_size = offsetof(TP_STRUCT, queueSize),
    .next_id = offsetof(TP_STRUCT, nextId),
    .pending_io = offsetof(TP_STRUCT, syncdio),
    .cycle_time = offsetof(TP_STRUCT, cycleTime),
    .initial_velocity = offsetof(TP_STRUCT, ini_maxvel),
    .maximum_velocity = offsetof(TP_STRUCT, vMax),
    .acceleration_limit = offsetof(TP_STRUCT, aLimit),
    .maximum_acceleration = offsetof(TP_STRUCT, aMax),
    .maximum_rotation_velocity = offsetof(TP_STRUCT, wMax),
    .maximum_rotation_acceleration = offsetof(TP_STRUCT, wDotMax),
    .termination = offsetof(TP_STRUCT, termCond),
    .tolerance = offsetof(TP_STRUCT, tolerance),
    .pitch = offsetof(TP_STRUCT, uu_per_rev),
    .spindle_number = offsetof(TP_STRUCT, spindle.spindle_num),
    .motion_flag = offsetof(emcmot_status_t, motionFlag),
};

typedef struct {
    PmCartesian accel, velocity;
    double max_feed_scale, kink_ratio;
    int depth, enabled, gap_cycles;
} PlannerBlendConfig;

typedef struct {
    const PlannerCycleFields *record;
    const PlannerFields *planner;
    size_t nominal_length, kink_velocity;
    size_t segment_io, pending_io, next_id, cycle_time, termination, planner_tolerance, pitch;
} PlannerEnqueueOps;

extern int planner_enqueue_live(TP_STRUCT *, TC_QUEUE_STRUCT *, TC_STRUCT *, TC_STRUCT *,
        size_t, const PlannerMoveRequest *, const PlannerBlendConfig *, const PlannerEnqueueOps *);

static const PlannerEnqueueOps rust_enqueue = {
    .record = &rust_cycle.fields,
    .planner = &rust_cycle.planner_fields,
    .nominal_length = offsetof(TC_STRUCT, nominal_length),
    .kink_velocity = offsetof(TC_STRUCT, kink_vel),
    .segment_io = offsetof(TC_STRUCT, syncdio),
    .pending_io = offsetof(TP_STRUCT, syncdio),
    .next_id = offsetof(TP_STRUCT, nextId),
    .cycle_time = offsetof(TP_STRUCT, cycleTime),
    .termination = offsetof(TP_STRUCT, termCond),
    .planner_tolerance = offsetof(TP_STRUCT, tolerance),
    .pitch = offsetof(TP_STRUCT, uu_per_rev),
};

static int tpEnqueueRust(TP_STRUCT *tp, TC_STRUCT *tc, const PlannerMoveRequest *request)
{
    TC_STRUCT arc = {0};
    PlannerBlendConfig config = {
        .max_feed_scale = emcmotConfig->maxFeedScale,
        .kink_ratio = emcmotConfig->arcBlendTangentKinkRatio,
        .depth = emcmotConfig->arcBlendOptDepth,
        .enabled = emcmotConfig->arcBlendEnable,
        .gap_cycles = emcmotConfig->arcBlendGapCycles,
    };
    if (config.enabled) {
        tpGetMachineAccelBounds(&config.accel);
        tpGetMachineVelBounds(&config.velocity);
    }
    return planner_enqueue_live(tp, &tp->queue, tc, &arc, sizeof(*tc), request,
            &config, &rust_enqueue);
}


/**
 * Calculate an updated goal position for the next timestep.
 * This is the brains of the operation. It's called every TRAJ period and is
 * expected to set tp->currentPos to the new machine position. Lots of other
 * const tp fields (depth, done, etc) have to be twiddled to communicate the
 * status; I think those are spelled out here correctly and I can't clean it up
 * without breaking the API that the TP presents to motion.
 */
int tpRunCycle(TP_STRUCT * const tp, long period)
{
    return planner_run_cycle(tp, &tp->queue, sizeof(TC_STRUCT), tp->cycleTime,
            tp->reverse_run, emcmotStatus, emcmotConfig->arcBlendRampFreq,
            emcmotConfig->maxFeedScale, &rust_cycle);
}

int tpSetSpindleSync(TP_STRUCT * const tp, int spindle, double sync, int mode) {
    return planner_set_spindle_sync_live(tp, spindle, sync, mode, &rust_control);
}

int tpPause(TP_STRUCT * const tp)
{
    return planner_pause_live(tp, 1, &rust_control);
}

int tpResume(TP_STRUCT * const tp)
{
    return planner_pause_live(tp, 0, &rust_control);
}

int tpAbort(TP_STRUCT * const tp)
{
    return planner_abort_live(tp, &rust_control);
}

int tpGetMotionType(TP_STRUCT * const tp)
{
    return tp->motionType;
}

int tpGetPos(TP_STRUCT const * const tp, EmcPose * const pos)
{

    if (0 == tp) {
        ZERO_EMC_POSE((*pos));
        return TP_ERR_FAIL;
    } else {
        *pos = tp->currentPos;
    }

    return TP_ERR_OK;
}

int tpIsDone(TP_STRUCT * const tp)
{
    if (0 == tp) {
        return TP_ERR_OK;
    }

    return tp->done;
}

int tpQueueDepth(TP_STRUCT * const tp)
{
    if (0 == tp) {
        return TP_ERR_OK;
    }

    return tp->depth;
}

int tpActiveDepth(TP_STRUCT * const tp)
{
    if (0 == tp) {
        return TP_ERR_OK;
    }

    return tp->activeDepth;
}

int tpSetAout(TP_STRUCT * const tp, unsigned char index, double start, double end) {
    if (0 == tp || index >= EMCMOT_MAX_AIO) {
        return TP_ERR_FAIL;
    }
    return planner_io_set_analog(&tp->syncdio, index, start);
}

int tpSetDout(TP_STRUCT * const tp, int index, unsigned char start, unsigned char end) {
    if (0 == tp || (unsigned)index >= EMCMOT_MAX_DIO) {
        return TP_ERR_FAIL;
    }
    return planner_io_set_digital(&tp->syncdio, index, start);
}

int tpSetRunDir(TP_STRUCT * const tp, tc_direction_t dir)
{
    int result = planner_set_direction_live(tp, emcmotStatus, dir, &rust_control);
    if (result == TP_ERR_INVALID) {
        rtapi_print_msg(RTAPI_MSG_ERR, "Invalid direction flag in SetRunDir");
        return TP_ERR_FAIL;
    }
    return result;
}

int tpIsMoving(TP_STRUCT const * const tp)
{

    //TODO may be better to explicitly check velocities on the first 2 segments, but this is messy
    if (emcmotStatus->current_vel >= TP_VEL_EPSILON ) {
        tp_debug_print("TP moving, current_vel = %.16g\n", emcmotStatus->current_vel);
        return true;
    } else if (tp->spindle.waiting_for_index != MOTION_INVALID_ID || tp->spindle.waiting_for_atspeed != MOTION_INVALID_ID) {
        tp_debug_print("TP moving, waiting for index or atspeed\n");
        return true;
    }
    return false;
}

// api: functions called by motion:
EXPORT_SYMBOL(tpMotFunctions);
EXPORT_SYMBOL(tpMotData);

EXPORT_SYMBOL(tpAbort);
EXPORT_SYMBOL(tpActiveDepth);
EXPORT_SYMBOL(tpAddCircle);
EXPORT_SYMBOL(tpAddLine);
EXPORT_SYMBOL(tpAddRigidTap);
EXPORT_SYMBOL(tpClear);
EXPORT_SYMBOL(tpCreate);
EXPORT_SYMBOL(tpGetExecId);
EXPORT_SYMBOL(tpGetExecTag);
EXPORT_SYMBOL(tpGetMotionType);
EXPORT_SYMBOL(tpGetPos);
EXPORT_SYMBOL(tpIsDone);
EXPORT_SYMBOL(tpPause);
EXPORT_SYMBOL(tpQueueDepth);
EXPORT_SYMBOL(tpResume);
EXPORT_SYMBOL(tpRunCycle);
EXPORT_SYMBOL(tpSetAmax);
EXPORT_SYMBOL(tpSetAout);
EXPORT_SYMBOL(tpSetCycleTime);
EXPORT_SYMBOL(tpSetDout);
EXPORT_SYMBOL(tpSetId);
EXPORT_SYMBOL(tpSetPos);
EXPORT_SYMBOL(tpSetRunDir);
EXPORT_SYMBOL(tpSetSpindleSync);
EXPORT_SYMBOL(tpSetTermCond);
EXPORT_SYMBOL(tpSetVlimit);
EXPORT_SYMBOL(tpSetVmax);

EXPORT_SYMBOL(tcqFull);

#undef MAKE_TP_HAL_PINS
