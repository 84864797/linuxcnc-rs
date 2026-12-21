// SPDX-License-Identifier: GPL-2.0-only
// Offline snapshots shared by the two comparison executables.
#ifndef PLANNER_RUNTIME_H
#define PLANNER_RUNTIME_H
#include "tp_types.h"
#include <limits.h>
#include <stdint.h>
typedef struct {
    double period,pitch,feedback,measured,speed,offset,revs,previous;
    int direction,sync_accel;
} Spindle;
typedef struct { double scale, maximum, limit; int pausing, aborting; } Feed;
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
} Runtime;
typedef struct {
    int id,active,indexer,canon;
    void *geometry;
    syncdio_t *io;
} Meta;
int runtime_tick(TP_STRUCT *,Runtime *);
int runtime_direction(TP_STRUCT *,Runtime *,int);
int planner_fillet(const PmCartLine *,const PmCartLine *,double,double,double,int,SphericalArc *);
#endif
