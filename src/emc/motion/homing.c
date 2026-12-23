/********************************************************************
* Description: homing.c
*   code to handle homing - originally in control.c, but moved out
*   to improve modularity and keep control.c from bloating
*
* Author: jmkasunich
* License: GPL Version 2
* Created on:
* System: Linux
*
* Copyright (c) 2004 All rights reserved.
********************************************************************/

#include <stddef.h>
#include "rtapi.h"
#include "rtapi_math.h"
#include "motion.h"
#include "homing.h"
#include "hal.h"

static double servo_freq;
static emcmot_joint_t  * joints;
static int all_joints;     // motmod num_joints (typ ini file: [KINS]JOINTS)
static int extra_joints;   // motmod num_extrajoints
// Mark strings for translation, but defer translation to userspace
#define _(s) (s)

//========================================================
// Module interface
// motmod provided ptrs for functions called by homing:
static void(*SetRotaryUnlock)(int,int);
static int (*GetRotaryIsUnlocked)(int);

void homeMotFunctions(void(*pSetRotaryUnlock)(int,int)
                     ,int (*pGetRotaryIsUnlocked)(int)
                     )
{
    SetRotaryUnlock     = *pSetRotaryUnlock;
    GetRotaryIsUnlocked = *pGetRotaryIsUnlocked;
}

// internal SEQUENCE states
typedef enum {
  HOME_SEQUENCE_IDLE = 0,        // valid start state
  HOME_SEQUENCE_START,           // valid start state
  HOME_SEQUENCE_DO_ONE_JOINT,    // valid start state
  HOME_SEQUENCE_DO_ONE_SEQUENCE, // valid start state
  HOME_SEQUENCE_START_JOINTS,    // internal usage
  HOME_SEQUENCE_WAIT_JOINTS,     // internal usage
} home_sequence_state_t;


typedef struct {
    home_sequence_state_t phase;
    unsigned number;
    bool active, ready;
} home_sequence;
static home_sequence sequence;
#define homing_active sequence.active
#define sequence_state sequence.phase
/* internal states for homing */
typedef enum {
  HOME_IDLE = 0,
  HOME_START,// 1
  HOME_UNLOCK,// 2
  HOME_UNLOCK_WAIT,// 3
  HOME_INITIAL_BACKOFF_START,// 4
  HOME_INITIAL_BACKOFF_WAIT,// 5
  HOME_INITIAL_SEARCH_START,// 6
  HOME_INITIAL_SEARCH_WAIT,// 7
  HOME_SET_COARSE_POSITION,// 8
  HOME_FINAL_BACKOFF_START,// 9
  HOME_FINAL_BACKOFF_WAIT,// 10
  HOME_RISE_SEARCH_START,// 11
  HOME_RISE_SEARCH_WAIT,// 12
  HOME_FALL_SEARCH_START,// 13
  HOME_FALL_SEARCH_WAIT,// 14
  HOME_SET_SWITCH_POSITION,// 15
  HOME_INDEX_ONLY_START,// 16
  HOME_INDEX_SEARCH_START,// 17
  HOME_INDEX_SEARCH_WAIT,// 18
  HOME_SET_INDEX_POSITION,// 19
  HOME_FINAL_MOVE_START,// 20
  HOME_FINAL_MOVE_WAIT,// 21
  HOME_LOCK,// 22
  HOME_LOCK_WAIT,// 23
  HOME_FINISHED,// 24
  HOME_ABORT// 25
} home_state_t;

// local per-joint data (includes hal pin data)
typedef struct {
  home_state_t home_state;           // OUT pin
  bool         homing;               // OUT pin
  bool         homed;                // OUT pin
  bool         home_sw;              // IN  pin
  bool         index_enable;         // IO  pin
  bool         joint_in_sequence;
  int          pause_timer;
  double       home_offset;          // intfc, updateable
  double       home;                 // intfc, updateable
  double       home_final_vel;       // intfc
  double       home_search_vel;      // intfc
  double       home_latch_vel;       // intfc
  int          home_flags;           // intfc
  int          home_sequence;        // intfc, updateable
  bool         volatile_home;        // intfc
  bool         home_is_synchronized;
} home_local_data;

static  home_local_data H[EMCMOT_MAX_JOINTS];

// data for per-joint homing-specific hal pins:
typedef struct {
    hal_bit_t *home_sw;      // home switch input
    hal_bit_t *homing;       // joint is homing
    hal_bit_t *homed;        // joint was homed
    hal_bit_t *index_enable; // motmod sets: request reset on index
                             //        encoder clears: index arrived
    hal_s32_t *home_state;   // homing state machine state
} one_joint_home_data_t;

typedef struct {
    one_joint_home_data_t jhd[EMCMOT_MAX_JOINTS];
} all_joints_home_data_t;

static all_joints_home_data_t *joint_home_data = 0;

// Mirror only the fields needed by the Rust state machine. Never expose the
// layout of emcmot_joint_t or volatile HAL memory to Rust.
typedef struct {
    double min, max, limit, cmd, fb, motor, backlash, motor_offset;
    double goal, position, velocity;
    bool enable, moving, at_limit, active, in_position;
} home_joint;
static home_joint inputs[EMCMOT_MAX_JOINTS];
typedef struct {
    void (*unlock)(int,int);
    int (*unlocked)(int);
    void (*error)(int,int,int);
} home_ops;

_Static_assert(sizeof(home_state_t)==sizeof(int) && sizeof(home_sequence_state_t)==sizeof(int)
    && HOME_ABORT==25 && HOME_INDEX_SEARCH_WAIT==18, "homing state ABI");
_Static_assert(HOME_IGNORE_LIMITS==1 && HOME_USE_INDEX==2 && HOME_IS_SHARED==4
    && HOME_UNLOCK_FIRST==8 && HOME_ABSOLUTE_ENCODER==16 && HOME_NO_REHOME==32
    && HOME_NO_FINAL_MOVE==64 && HOME_INDEX_NO_ENCODER_RESET==128, "homing flags ABI");

extern void home_sync_flags(home_local_data *, size_t);
extern void home_request(home_sequence *, home_local_data *, size_t, int, bool);
extern void home_unset(home_local_data *, const home_joint *, size_t, size_t, int, bool, const home_ops *);
extern bool home_cycle(home_sequence *, home_local_data *, home_joint *, size_t, double, const home_ops *);
extern bool home_layout(size_t,size_t,size_t,size_t,size_t,size_t);

static void home_error(int code, int j, int state)
{
    switch(code) {
    case 1: rtapi_print_msg(RTAPI_MSG_ERR,_("j%d hit limit in home state %d"),j,state); break;
    case 2: rtapi_print_msg(RTAPI_MSG_ERR,_("j%d end of move in home state %d"),j,state); break;
    case 3: rtapi_print_msg(RTAPI_MSG_ERR,_("Cannot home while shared home switch is closed j=%d"),j); break;
    case 4: rtapi_print_msg(RTAPI_MSG_ERR,_("invalid homing config: non-zero LATCH_VEL needs either SEARCH_VEL or USE_INDEX")); break;
    case 5: rtapi_print_msg(RTAPI_MSG_ERR,_("invalid homing config: non-zero SEARCH_VEL needs LATCH_VEL")); break;
    case 6: rtapi_print_msg(RTAPI_MSG_ERR,_("Home switch inactive before start of backoff move j=%d"),j); break;
    case 7: rtapi_print_msg(RTAPI_MSG_ERR,_("Home switch active before start of latch move j=%d"),j); break;
    case 8: rtapi_print_msg(RTAPI_MSG_ERR,_("Home switch inactive before start of latch move j=%d"),j); break;
    case 9: rtapi_print_msg(RTAPI_MSG_ERR,_("hit limit in home state j=%d"),j); break;
    case 10: rtapi_print_msg(RTAPI_MSG_ERR,_("unknown state '%d' during homing j=%d"),state,j); break;
    case 11: rtapi_print_msg(RTAPI_MSG_ERR,_("Cannot unhome invalid joint %d (max %d)"),j,state); break;
    case 12: rtapi_print_msg(RTAPI_MSG_ERR,_("Cannot unhome extrajoint <%d> with motion enabled"),j); break;
    case 13: rtapi_print_msg(RTAPI_MSG_ERR,_("Cannot unhome while homing, joint %d"),j); break;
    case 14: rtapi_print_msg(RTAPI_MSG_ERR,_("Cannot unhome while moving, joint %d"),j); break;
    case 15: rtapi_print_msg(RTAPI_MSG_ERR,_("Cannot unhome inactive joint %d"),j); break;
    case 16: rtapi_print_msg(RTAPI_MSG_ERR,_("Unexpected joint=%d jseq=%d"),j,state); break;
    default: rtapi_print_msg(RTAPI_MSG_ERR,_("unknown state '%d' during homing sequence"),state);
    }
}
static void unlock_joint(int id,int value) { SetRotaryUnlock(id,value); }
static int unlocked_joint(int id) { return GetRotaryIsUnlocked(id); }
static const home_ops ops = { unlock_joint, unlocked_joint, home_error };

static void snapshot(int i)
{
    const emcmot_joint_t *j = &joints[i];
    inputs[i] = (home_joint){
        j->min_pos_limit, j->max_pos_limit, j->vel_limit, j->pos_cmd, j->pos_fb,
        j->motor_pos_fb, j->backlash_filt, j->motor_offset, j->free_tp.pos_cmd,
        j->free_tp.curr_pos, j->free_tp.max_vel, j->free_tp.enable, j->free_tp.active,
        j->on_pos_limit || j->on_neg_limit, GET_JOINT_ACTIVE_FLAG(j), GET_JOINT_INPOS_FLAG(j)
    };
}
static void publish(int i)
{
    emcmot_joint_t *j = &joints[i];
    const home_joint *v = &inputs[i];
    j->pos_cmd = v->cmd;
    j->pos_fb = v->fb;
    j->motor_offset = v->motor_offset;
    j->free_tp.pos_cmd = v->goal;
    j->free_tp.curr_pos = v->position;
    j->free_tp.max_vel = v->velocity;
    j->free_tp.enable = v->enable;
}

static int base_make_joint_home_pins(int id,int njoints)
{
//NOTE: motmod supplies the component id
    int jno,retval;
    one_joint_home_data_t *addr;

    joint_home_data = hal_malloc(sizeof(all_joints_home_data_t));
    if (joint_home_data == 0) {
        rtapi_print_msg(RTAPI_MSG_ERR, _("HOMING: all_joints_home_data_t malloc failed\n"));
        return -1;
    }

    retval = 0;
    for (jno = 0; jno < njoints; jno++) {
        addr = &(joint_home_data->jhd[jno]);

        retval += hal_pin_bit_newf(HAL_IN, &(addr->home_sw), id,
                                  "joint.%d.home-sw-in", jno);
        retval += hal_pin_bit_newf(HAL_OUT, &(addr->homing), id,
                                  "joint.%d.homing", jno);
        retval += hal_pin_bit_newf(HAL_OUT, &(addr->homed), id,
                                  "joint.%d.homed", jno);
        retval += hal_pin_s32_newf(HAL_OUT, &(addr->home_state), id,
                                  "joint.%d.home-state", jno);
        retval += hal_pin_bit_newf(HAL_IO, &(addr->index_enable), id,
                                  "joint.%d.index-enable", jno);
    }
    return retval;
} // base_make_joint_home_pins()

static int base_homing_init(int id,
                            double servo_period,
                            int njoints,
                            int nextrajoints,
                            emcmot_joint_t* pjoints)
{
    int i;

    if (!pjoints || njoints < 1 || njoints > EMCMOT_MAX_JOINTS ||
        nextrajoints < 0 || nextrajoints > njoints ||
        !home_layout(sizeof(home_local_data),offsetof(home_local_data,home_offset),
                     offsetof(home_local_data,home_sequence),sizeof(home_joint),
                     sizeof(home_sequence),sizeof(home_ops))) {
        rtapi_print_msg(RTAPI_MSG_ERR, "Invalid joint count or Rust homing layout");
        return -1;
    }
    sequence = (home_sequence){0};
    all_joints   = njoints;
    extra_joints = nextrajoints;
    joints       = pjoints;

    if (servo_period < 1e-9) {
        rtapi_print_msg(RTAPI_MSG_ERR,"%s: bad servo_period:%g\n",
                        __FUNCTION__,
                        servo_period);
        return -1;
    }
    if (base_make_joint_home_pins(id,all_joints)) {
        rtapi_print_msg(RTAPI_MSG_ERR,"%s: base_make_joint_home_pins fail\n",
                        __FUNCTION__);
        return -1;
    }

    servo_freq = 1/servo_period;
    homing_active = 0;
    for (i=0; i < all_joints; i++) {
        H[i].home_state      =  HOME_IDLE;
        H[i].home_search_vel =  0;
        H[i].home_latch_vel  =  0;
        H[i].home_final_vel  =  0;
        H[i].home_offset     =  0;
        H[i].home            =  0;
        H[i].home_flags      =  0;
        H[i].home_sequence   = 1000; //startup: unrealizable, positive seq no.
        H[i].volatile_home   =  0;
    }
    return 0;
}

static void base_read_homing_in_pins(int njoints)
{
    int jno;
    one_joint_home_data_t *addr;
    for (jno = 0; jno < njoints; jno++) {
        addr = &(joint_home_data->jhd[jno]);
        H[jno].home_sw      = *(addr->home_sw);      // IN
        H[jno].index_enable = *(addr->index_enable); // IO
    }
}

static void base_write_homing_out_pins(int njoints)
{
    int jno;
    one_joint_home_data_t *addr;
    for (jno = 0; jno < njoints; jno++) {
        addr = &(joint_home_data->jhd[jno]);
        *(addr->homing)       = H[jno].homing;       // OUT
        *(addr->homed)        = H[jno].homed;        // OUT
        *(addr->home_state)   = H[jno].home_state;   // OUT
        *(addr->index_enable) = H[jno].index_enable; // IO
    }
}


static void base_do_home_joint(int jno) { home_request(&sequence,H,all_joints,jno,false); }
static void base_do_cancel_homing(int jno) { home_request(&sequence,H,all_joints,jno,true); }
static void base_set_unhomed(int jno, motion_state_t state)
{
    for (int i=0; i<all_joints; ++i) snapshot(i);
    home_unset(H,inputs,all_joints,all_joints-extra_joints,jno,state==EMCMOT_MOTION_DISABLED,&ops);
}

static void base_set_joint_homing_params(int    jno,
                                         double offset,
                                         double home,
                                         double home_final_vel,
                                         double home_search_vel,
                                         double home_latch_vel,
                                         int    home_flags,
                                         int    home_sequence,
                                         bool   volatile_home
                                         )
{
    H[jno].home_offset     = offset;
    H[jno].home            = home;
    H[jno].home_final_vel  = home_final_vel;
    H[jno].home_search_vel = home_search_vel;
    H[jno].home_latch_vel  = home_latch_vel;
    H[jno].home_flags      = home_flags;
    H[jno].home_sequence   = home_sequence;
    H[jno].volatile_home   = volatile_home;
    home_sync_flags(H,all_joints);
}

static void base_update_joint_homing_params (int    jno,
                                             double offset,
                                             double home,
                                             int    home_sequence
                                            )
{
    H[jno].home_offset   = offset;
    H[jno].home          = home;
    H[jno].home_sequence = home_sequence;
    home_sync_flags(H,all_joints);
}

static bool base_get_allhomed(void) {
    int joint_num;
    emcmot_joint_t *joint;

    for (joint_num = 0; joint_num < all_joints; joint_num++) {
        joint = &joints[joint_num];
        if (!GET_JOINT_ACTIVE_FLAG(joint)) {
            /* if joint is not active, don't even look at its limits */
            continue;
        }
        if (!get_homed(joint_num) ) {
            /* if any of the joints is not homed return false */
            return 0;
        }
    }
    /* return true if all active joints are homed*/
    return 1;
} // base_get_allhomed()

static bool base_get_homing_is_active(void) {
    return homing_active;
}

static int base_get_home_sequence(int jno) {
    return H[jno].home_sequence;
}

static bool base_get_homing(int jno) {
    return H[jno].homing;
}

static bool base_get_homed(int jno) {
    return H[jno].homed;
}

static bool base_get_index_enable(int jno) {
     return H[jno].index_enable;
}

static bool base_get_home_needs_unlock_first(int jno) {
    return (H[jno].home_flags & HOME_UNLOCK_FIRST) ? 1 : 0;
}

static bool base_get_home_is_idle(int jno) {
    return H[jno].home_state == HOME_IDLE ? 1 : 0;
}

static bool base_get_home_is_synchronized(int jno) {
    return H[jno].home_is_synchronized;
}

static bool base_get_homing_at_index_search_wait(int jno) {
    return H[jno].home_state == HOME_INDEX_SEARCH_WAIT ? 1 : 0;
}


#ifdef CUSTOM_HOMEMODULE
extern void home_advance(home_sequence *,home_local_data *,home_joint *,size_t,const home_ops *);
extern bool home_step(home_sequence *,home_local_data *,home_joint *,size_t,size_t,double,const home_ops *);
static void do_homing_sequence(void)
{
    for (int i=0;i<all_joints;++i) snapshot(i);
    home_advance(&sequence,H,inputs,all_joints,&ops);
    for (int i=0;i<all_joints;++i) publish(i);
}
static int base_1joint_state_machine(int i)
{
    snapshot(i);
    int result = home_step(&sequence,H,&inputs[i],all_joints,i,servo_freq,&ops);
    publish(i);
    return result;
}
#endif
static bool base_do_homing(void)
{
    for (int i=0;i<all_joints;++i) snapshot(i);
    bool complete = home_cycle(&sequence,H,inputs,all_joints,servo_freq,&ops);
    for (int i=0;i<all_joints;++i) publish(i);
    return complete;
}
/***********************************************************************
*                      PUBLIC FUNCTIONS                                *
************************************************************************/

//========================================================
#ifndef CUSTOM_HOMEMODULE // {
/*
** Default homing module (homemod) uses base_* functions
** A user-built homing module can set CUSTOM_HOMEMODULE
** and source this file (homing.c) to selectively use or
** override any of the base_* functions
*/
int homing_init(int id,
                double servo_period,
                int njoints,
                int nextrajoints,
                emcmot_joint_t* pjoints)
{
    return base_homing_init(id,
                            servo_period,
                            njoints,
                            nextrajoints,
                            pjoints);
}

bool do_homing(void)                      { return base_do_homing(); }
bool get_allhomed(void)                   { return base_get_allhomed(); }
bool get_homed(int jno)                   { return base_get_homed(jno); }
bool get_home_is_idle(int jno)            { return base_get_home_is_idle(jno); }
bool get_home_is_synchronized(int jno)    { return base_get_home_is_synchronized(jno); }
bool get_home_needs_unlock_first(int jno) { return base_get_home_needs_unlock_first(jno); }
int  get_home_sequence(int jno)           { return base_get_home_sequence(jno); }
bool get_homing(int jno)                  { return base_get_homing(jno); }
bool get_homing_at_index_search_wait(int jno) { return base_get_homing_at_index_search_wait(jno); }
bool get_homing_is_active(void)               { return base_get_homing_is_active(); }
bool get_index_enable(int jno)                { return base_get_index_enable(jno); }

void read_homing_in_pins(int njoints)              { base_read_homing_in_pins(njoints); }
void do_home_joint(int jno)                        { base_do_home_joint(jno); }
void do_cancel_homing(int jno)                     { base_do_cancel_homing(jno); }
void set_unhomed(int jno, motion_state_t motstate) { base_set_unhomed(jno,motstate); }
void set_joint_homing_params(int    jno,
                             double offset,
                             double home,
                             double home_final_vel,
                             double home_search_vel,
                             double home_latch_vel,
                             int    home_flags,
                             int    home_sequence,
                             bool   volatile_home
                             )
{     base_set_joint_homing_params(jno,
                                   offset,
                                   home,
                                   home_final_vel,
                                   home_search_vel,
                                   home_latch_vel,
                                   home_flags,
                                   home_sequence,
                                   volatile_home);
}
void update_joint_homing_params(int    jno,
                                double offset,
                                double home,
                                int    home_sequence
                                )
{
     base_update_joint_homing_params (jno,
                                      offset,
                                      home,
                                      home_sequence
                                      );
}
void write_homing_out_pins(int njoints) {base_write_homing_out_pins(njoints); }

// all home functions for homing api follow:
EXPORT_SYMBOL(homeMotFunctions);

EXPORT_SYMBOL(homing_init);
EXPORT_SYMBOL(do_homing);
EXPORT_SYMBOL(get_allhomed);
EXPORT_SYMBOL(get_homed);
EXPORT_SYMBOL(get_home_is_idle);
EXPORT_SYMBOL(get_home_is_synchronized);
EXPORT_SYMBOL(get_home_needs_unlock_first);
EXPORT_SYMBOL(get_home_sequence);
EXPORT_SYMBOL(get_homing);
EXPORT_SYMBOL(get_homing_at_index_search_wait);
EXPORT_SYMBOL(get_homing_is_active);
EXPORT_SYMBOL(get_index_enable);
EXPORT_SYMBOL(read_homing_in_pins);
EXPORT_SYMBOL(do_home_joint);
EXPORT_SYMBOL(do_cancel_homing);
EXPORT_SYMBOL(set_unhomed);
EXPORT_SYMBOL(set_joint_homing_params);
EXPORT_SYMBOL(update_joint_homing_params);
EXPORT_SYMBOL(write_homing_out_pins);
#endif // }
