// SPDX-License-Identifier: GPL-2.0-only
// Offline C adapter. TC_STRUCT remains opaque to Rust.
#include <stddef.h>
#include "tp_types.h"
#include "blendmath.h"
#include "runtime.h"

extern int planner_pose(int, int, double, double, const void *, EmcPose *);
int tcGetPosReal(const TC_STRUCT *tc, int which, EmcPose *out) {
    return planner_pose(tc->motion_type,which,tc->progress,tc->target,&tc->coords,out);
}

extern void planner_tolerance(double,double,double,double,double *,double *);
extern int planner_consume(int,int,int,int,double,double,double,double,int,double *);
typedef struct {
    double tolerance,l1,l2,requested,acceleration,theta,phi,normal_accel,goal;
    double radius,trim,speed,actual,arc_length;
} Blend;
extern int planner_blend(Blend *);

int tcFindBlendTolerance(const TC_STRUCT *a, const TC_STRUCT *b, double *limit, double *nominal) {
    planner_tolerance(a->tolerance,a->nominal_length,b->tolerance,b->nominal_length,limit,nominal);
    return 0;
}

int blendComputeParameters(BlendParameters *p) {
    Blend b = {p->tolerance,p->L1,p->L2,p->v_req,p->a_max,p->theta,p->phi,
               p->a_n_max,p->v_goal,0.,0.,0.,0.,0.};
    int result = planner_blend(&b);
    p->R_plan=b.radius;
    p->d_plan=b.trim;
    p->v_plan=b.speed;
    p->v_actual=b.actual;
    p->s_arc=b.arc_length;
    return result;
}

int blendCheckConsume(BlendParameters *p, const BlendPoints3 *points,
                      const TC_STRUCT *prev, int gap) {
    p->consume=0;
    p->line_length=0.;
    if (!prev) return -1;
    if (prev->motion_type!=TC_LINEAR) return 0;
    p->consume=planner_consume(1,prev->syncdio.anychanged,prev->blend_prev,
        prev->atspeed,prev->target,points->trim1,p->v_plan,prev->cycle_time,gap,&p->line_length);
    return 0;
}

extern int planner_put(TC_QUEUE_STRUCT *, const TC_STRUCT *, size_t);
extern TC_STRUCT *planner_item(const TC_QUEUE_STRUCT *, int, size_t);
extern TC_STRUCT *planner_last(const TC_QUEUE_STRUCT *, size_t);

int tcqPut(TC_QUEUE_STRUCT *q, const TC_STRUCT *t) {
    return planner_put(q, t, sizeof(*t));
}
TC_STRUCT *tcqItem(const TC_QUEUE_STRUCT *q, int n) {
    return planner_item(q, n, sizeof(TC_STRUCT));
}
TC_STRUCT *tcqLast(const TC_QUEUE_STRUCT *q) {
    return planner_last(q, sizeof(TC_STRUCT));
}

typedef struct {
    double period, length, progress, velocity, target, next_target, final_velocity;
    double max_accel, ratio, kink, previous_kink, blend_start;
    int motion, termination, blend_prev, blending, ramp, reverse, stepping, final_decel;
    double accel, desired;
} Cycle;
extern void planner_step(Cycle *);

static Cycle cycle_input(TP_STRUCT *tp, TC_STRUCT *tc, const TC_STRUCT *next, int stepping) {
    // The offline caller supplies the already feed-scaled velocities.
    Cycle c = {
        tc->cycle_time, tc->target, tc->progress, tc->currentvel, tc->target_vel,
        next ? next->target_vel : 0., tc->finalvel, tc->maxaccel, tc->acc_ratio_tan,
        tc->kink_accel_reduce, tc->kink_accel_reduce_prev, tc->vel_at_blend_start,
        tc->motion_type, tc->term_cond, tc->blend_prev, tc->blending_next,
        tc->accel_mode, tp->reverse_run, stepping, 0, 0., 0.
    };
    c.final_decel = tc->on_final_decel;
    return c;
}

void profile_step(TP_STRUCT *tp, TC_STRUCT *tc, const TC_STRUCT *next,
                  int stepping, double *acc, double *desired) {
    Cycle c = cycle_input(tp, tc, next, stepping);
    planner_step(&c);
    tc->progress = c.progress;
    tc->currentvel = c.velocity;
    tc->vel_at_blend_start = c.blend_start;
    tc->on_final_decel = c.final_decel;
    *acc = c.accel;
    *desired = c.desired;
}

// Fixed-size test adapter. The Rust entry points accept any contiguous window.
typedef struct {
    Cycle c;
    double maximum, requested, kink_speed, end_speed;
    int finalized, at_speed, sync, rotary, in_blend, peak, depth, splitting, remove;
    double tolerance, blend_speed, junction_dot;
} Segment;
extern void planner_optimize(Segment *,size_t,double,double,double,int);
extern int planner_tick(Segment *,size_t,double,Feed);

static void window(TP_STRUCT *tp, Segment *s, int n, int stepping, int stride) {
    for (int i=0;i<n;i++) {
        TC_STRUCT *t=tcqItem(&tp->queue,stride*i);
        int rotary=t->motion_type==TC_LINEAR && t->coords.line.xyz.tmag_zero &&
                   t->coords.line.uvw.tmag_zero;
        s[i]=(Segment){cycle_input(tp,t,NULL,stepping),t->maxvel,t->reqvel,
            t->kink_vel,t->term_vel,t->finalized,t->atspeed,t->synchronized,rotary,
            t->is_blending,t->optimization_state,t->active_depth,t->splitting,t->remove,
            t->tolerance,t->blend_vel,0.};
    }
}

extern void planner_sync(Spindle *,Segment *,Segment *,PmRigidTap *);

void sync_tick(TP_STRUCT *tp,double feedback,double measured,int dir,double *speed,double *history) {
    Segment s[2];
    TC_STRUCT *t=tcqItem(&tp->queue,0), *n=tcqItem(&tp->queue,1);
    window(tp,s,n?2:1,0,1);
    Spindle sp={tp->cycleTime,t->uu_per_rev,feedback,measured,*speed,tp->spindle.offset,
                tp->spindle.revs,*history,dir,t->sync_accel};
    planner_sync(&sp,s,n?s+1:NULL,t->motion_type==TC_RIGIDTAP?&t->coords.rigidtap:NULL);
    tp->spindle.offset=sp.offset;
    tp->spindle.revs=sp.revs;
    *speed=sp.speed;
    *history=sp.previous;
    t->sync_accel=sp.sync_accel;
    t->synchronized=s->sync;
    t->progress=s->c.progress;
    t->target=s->c.length;
    t->target_vel=s->c.target;
    if(n) n->target_vel=s[1].c.target;
}

int optimize_path(TP_STRUCT *tp, int depth, double scale) {
    Segment s[64];
    int n=tcqLen(&tp->queue);
    if(n<0 || n>64) return -1;
    window(tp,s,n,0,1);
    planner_optimize(s,n,tp->cycleTime,scale,tp->vLimit,depth);
    for(int i=0;i<n;i++) {
        TC_STRUCT *t=tcqItem(&tp->queue,i);
        t->maxvel=s[i].maximum;
        t->finalvel=s[i].c.final_velocity;
        t->active_depth=s[i].depth;
        t->optimization_state=s[i].peak;
    }
    return 0;
}

static void copy_result(TC_STRUCT *t,const Segment *s) {
    t->cycle_time=s->c.period;
    t->progress=s->c.progress;
    t->currentvel=s->c.velocity;
    t->vel_at_blend_start=s->c.blend_start;
    t->on_final_decel=s->c.final_decel;
    t->term_vel=s->end_speed;
    t->splitting=s->splitting;
    t->remove=s->remove;
    t->blend_vel=s->blend_speed;
    t->blending_next=s->c.blending;
    t->is_blending=s->in_blend;
    t->target_vel=s->c.target;
    t->target=s->c.length;
    t->synchronized=s->sync;
    t->accel_mode=s->c.ramp;
}

extern int planner_cycle(Runtime *,Segment *,Meta *,size_t);
extern int planner_set_direction(int *,int,double,int,int);
int runtime_direction(TP_STRUCT *tp,Runtime *r,int dir) {
    int reverse=tp->reverse_run;
    int rc=planner_set_direction(&reverse,dir,r->velocity,tp->spindle.waiting_for_index,
                                 tp->spindle.waiting_for_atspeed);
    tp->reverse_run=reverse;
    return rc;
}
int runtime_tick(TP_STRUCT *tp,Runtime *r) {
    Segment s[3];
    Meta m[3];
    TC_STRUCT *t[3];
    int n=0;
    for(;n<3;n++) {
        t[n]=tcqItem(&tp->queue,tp->reverse_run?-n:n);
        if(!t[n]) break;
        TC_STRUCT *tc=t[n];
        m[n]=(Meta){tc->id,tc->active,tc->indexer_jnum,tc->canon_motion_type,
                   &tc->coords,&tc->syncdio};
    }
    window(tp,s,n,0,tp->reverse_run?-1:1);
    r->spindle.period=tp->cycleTime;
    r->spindle.offset=tp->spindle.offset;
    r->spindle.revs=tp->spindle.revs;
    r->waiting_index=tp->spindle.waiting_for_index;
    r->waiting_speed=tp->spindle.waiting_for_atspeed;
    r->position=tp->currentPos;
    r->feed.limit=tp->vLimit;
    r->feed.aborting=tp->aborting;
    r->feed.pausing=tp->pausing;
    if(n) {
        r->spindle.pitch=t[0]->uu_per_rev;
        r->spindle.sync_accel=t[0]->sync_accel;
    }
    int rc=planner_cycle(r,s,m,n);
    if(n) {
        t[0]->sync_accel=r->spindle.sync_accel;
        if(r->tag_changed) tp->execTag=t[0]->tag;
    }
    for(int i=0;i<n;i++) {
        copy_result(t[i],s+i);
        t[i]->active=m[i].active;
    }
    tp->currentPos=r->position;
    tp->spindle.offset=r->spindle.offset;
    tp->spindle.revs=r->spindle.revs;
    tp->spindle.waiting_for_index=r->waiting_index;
    tp->spindle.waiting_for_atspeed=r->waiting_speed;
    tp->aborting=r->feed.aborting;
    tp->pausing=r->feed.pausing;
    tp->execId=r->exec_id;
    tp->motionType=r->motion_type;
    tp->activeDepth=r->depth;
    tp->done=r->done;
    if(r->queue_action==2) {
        tcqInit(&tp->queue);
        tp->goalPos=tp->currentPos;
        tp->depth=0;
        if(rc==TP_ERR_STOPPED) tp->synchronized=tp->reverse_run=0;
    } else if(r->queue_action==1) tcqPop(&tp->queue);
    else if(r->queue_action==-1) tcqBackStep(&tp->queue);
    return rc;
}

int run_tick(TP_STRUCT *tp, int stepping, double scale) {
    Segment s[3];
    int n=tcqLen(&tp->queue);
    if(n<1) return -1;
    if(n>3) n=3;
    window(tp,s,n,stepping,1);
    if(n>1 && s[0].c.termination==TC_TERM_COND_PARABOLIC) {
        // The offline parabolic fixtures use linear XYZ junctions.
        if(s[0].c.motion!=TC_LINEAR || s[1].c.motion!=TC_LINEAR) return -1;
        PmCartesian a=tcqItem(&tp->queue,0)->coords.line.xyz.uVec;
        PmCartesian b=tcqItem(&tp->queue,1)->coords.line.xyz.uVec;
        s[0].junction_dot=a.x*b.x+a.y*b.y+a.z*b.z;
    }
    Feed feed={scale,1.5,tp->vLimit,tp->pausing,tp->aborting};
    int removed=planner_tick(s,n,tp->cycleTime,feed);
    for(int i=0;i<n;i++) {
        TC_STRUCT *t=tcqItem(&tp->queue,i);
        copy_result(t,s+i);
    }
    return removed;
}
