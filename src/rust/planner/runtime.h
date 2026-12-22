// SPDX-License-Identifier: GPL-2.0-only
// Experimental single-owner interface. Use only with simulated motion.
#ifndef PLANNER_RUNTIME_H
#define PLANNER_RUNTIME_H
#include "tp_types.h"
#include <limits.h>
#include <stdint.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
typedef struct {
    double period,pitch,feedback,measured,speed,offset,revs,previous;
    int direction,sync_accel;
} Spindle;
typedef struct { double scale, maximum, limit; int pausing, aborting; } Feed;
typedef struct {
    double velocity[3], acceleration[3];
    int gap_cycles, depth;
} PlannerLimits;
typedef struct {
    Spindle spindle;
    Feed feed;
    EmcPose position,dtg;
    double frequency,velocity,requested,remaining;
    int waiting_speed,waiting_index,synced,index_enable,unlocked,unlock_request;
    int spindle_count,at_speed[EMCMOT_MAX_SPINDLES];
    int exec_id,motion_type,depth,done,queue_action,tag_changed;
    int digital_count,analog_count;
    void (*digital)(int,int);
    void (*analog)(int,double);
    PlannerLimits limits;
} Runtime;
typedef struct {
    int id,active,indexer,canon;
    void *geometry;
    syncdio_t *io;
} Meta;
int runtime_tick(TP_STRUCT *,Runtime *);
#define PLANNER_ABI_VERSION 2u
// Caller supplies an initialized TP and preallocated queue. No concurrent ticks.
int runtime_init(TP_STRUCT *,Runtime *,size_t,unsigned);
// Optional, empty queue only. Positive XYZ limits, gap >= 0, depth 1..256.
int runtime_configure(TP_STRUCT *,Runtime *,const PlannerLimits *);
// Input is an initialized line/circle. mode receives the selected tc_blend_type_t.
int runtime_enqueue(TP_STRUCT *,Runtime *,const TC_STRUCT *,int *mode);
int runtime_direction(TP_STRUCT *,Runtime *,int);
enum PlannerCommand { PLANNER_PAUSE, PLANNER_RESUME, PLANNER_ABORT };
typedef struct {
    EmcPose position, distance;
    double velocity, requested, remaining;
    int exec_id, motion_type, queued, active_depth, done, paused, aborting;
    int waiting_speed, waiting_index, index_enable, synced, unlock_request;
} PlannerStatus;
int runtime_command(TP_STRUCT *,enum PlannerCommand);
// period_ns is the configured servo period, not wall-clock jitter.
int runtime_cycle(TP_STRUCT *,Runtime *,long period_ns,PlannerStatus *);
int planner_fillet(const PmCartLine *,const PmCartLine *,double,double,double,int,SphericalArc *);
#ifdef __cplusplus
}
#endif
#endif
