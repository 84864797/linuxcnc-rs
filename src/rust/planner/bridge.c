// SPDX-License-Identifier: GPL-2.0-only
// Single-owner C adapter. TC_STRUCT remains opaque to Rust.
#include <math.h>
#include <stddef.h>
#include "tp_types.h"
#include "blendmath.h"
#include "runtime.h"

typedef struct {
    PmCartesian point,binormal,normal,first,second,center1,center2;
    double radius1,radius2,radius,tolerance;
    int convex1,convex2;
} Junction;
typedef struct {PmCartesian center; double first,second;} Trim;
extern int planner_trim(const Junction *,int,Trim *);

static int trim_pair(BlendPoints3 *out,const BlendParameters *p,const BlendGeom3 *g,int kind) {
    Junction j={g->P,g->binormal,g->normal,g->u1,g->u2,g->center1,g->center2,
                g->radius1,g->radius2,p->R_plan,p->tolerance,p->convex1,p->convex2};
    Trim t;
    int result=planner_trim(&j,kind,&t);
    if(!result) {
        out->arc_center=t.center;
        out->trim1=t.first;
        out->trim2=t.second;
    }
    return result;
}
int blendLineArcPostProcess(BlendPoints3 *out,const BlendPoints3 *in,BlendParameters *p,
        const BlendGeom3 *g,const PmCartLine *line,const PmCircle *arc) {
    return trim_pair(out,p,g,0);
}
int blendArcLinePostProcess(BlendPoints3 *out,const BlendPoints3 *in,BlendParameters *p,
        const BlendGeom3 *g,const PmCircle *arc,const PmCartLine *line) {
    return trim_pair(out,p,g,1);
}
int blendArcArcPostProcess(BlendPoints3 *out,const BlendPoints3 *in,BlendParameters *p,
        const BlendGeom3 *g,const PmCircle *a,const PmCircle *b) {
    return trim_pair(out,p,g,2);
}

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

static Segment snapshot(TP_STRUCT *tp, TC_STRUCT *t, int stepping) {
        int rotary=t->motion_type==TC_LINEAR && t->coords.line.xyz.tmag_zero &&
                   t->coords.line.uvw.tmag_zero;
        return (Segment){cycle_input(tp,t,NULL,stepping),t->maxvel,t->reqvel,
            t->kink_vel,t->term_vel,t->finalized,t->atspeed,t->synchronized,rotary,
            t->is_blending,t->optimization_state,t->active_depth,t->splitting,t->remove,
            t->tolerance,t->blend_vel,0.};
}
static void window(TP_STRUCT *tp, Segment *s, int n, int stepping, int stride) {
    for (int i=0;i<n;i++) s[i]=snapshot(tp,tcqItem(&tp->queue,stride*i),stepping);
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
extern int planner_check_layout(uint32_t,size_t,size_t,size_t,size_t,size_t,size_t);
extern int planner_publish(TC_QUEUE_STRUCT *,const TC_STRUCT *,const TC_STRUCT *,const TC_STRUCT *,size_t);
typedef struct { SphericalArc arc; double speed,acceleration; } Choice;
extern int planner_join(Segment *,Segment *,void *,void *,Feed,double,const PlannerLimits *,Choice *);
extern int planner_limit(Segment *,const void *,const PlannerLimits *);
typedef struct { int peaks,gap; } Lookahead;
extern int planner_optimize_pair(Lookahead *,Segment *,Segment *,double,double,double,int);

int runtime_configure(TP_STRUCT *tp,Runtime *r,const PlannerLimits *p) {
    if(!tp || !r || !p || !tp->queue.queue || tp->queue._len || tp->queue._rlen ||
       p->depth<1 || p->depth>256 || p->gap_cycles<0) return TP_ERR_RANGE;
    for(int i=0;i<3;i++)
        if(!isfinite(p->velocity[i]) || p->velocity[i]<=0. ||
           !isfinite(p->acceleration[i]) || p->acceleration[i]<=0.) return TP_ERR_RANGE;
    r->limits=*p;
    return 0;
}

// Walk only unpublished-to-execution pairs, including across a ring wrap.
static void replan(TP_STRUCT *tp,const Runtime *r) {
    Lookahead state={0};
    int n=tcqLen(&tp->queue);
    for(int x=1;x<n && x<=r->limits.depth;x++) {
        TC_STRUCT *a=tcqItem(&tp->queue,n-x-1), *b=tcqItem(&tp->queue,n-x);
        if(!a || !b || a->active || b->active || a->progress || b->progress ||
           a->remove || b->remove || a->splitting || b->splitting ||
           a->blending_next || b->blending_next || a->synchronized || b->synchronized) break;
        Segment u=snapshot(tp,a,0),v=snapshot(tp,b,0);
        int more=planner_optimize_pair(&state,&u,&v,tp->cycleTime,r->feed.maximum,tp->vLimit,x);
        a->finalvel=u.c.final_velocity;
        a->optimization_state=u.peak;
        b->finalvel=v.c.final_velocity;
        b->maxvel=v.maximum;
        b->active_depth=v.depth;
        if(!more) break;
    }
}

static void ignore_digital(int channel,int value) {(void)channel;(void)value;}
static void ignore_analog(int channel,double value) {(void)channel;(void)value;}

int runtime_init(TP_STRUCT *tp,Runtime *r,size_t bytes,unsigned version) {
    if(!tp || !r || bytes!=sizeof(*r) || !tp->queue.queue || tp->queue.size<=0 ||
       tp->queue._len || tp->queue._rlen || !isfinite(tp->cycleTime) || tp->cycleTime<=0. ||
       !isfinite(tp->vLimit) || tp->vLimit<=0.) return TP_ERR_RANGE;
    if(planner_check_layout(version,bytes,sizeof(Meta),sizeof(Segment),sizeof(syncdio_t),
                            sizeof(SphericalArc),sizeof(TC_QUEUE_STRUCT))) return TP_ERR_FAIL;
    *r=(Runtime){.feed={1.,1.,tp->vLimit,0,0},.frequency=10.,.digital=ignore_digital,
        .analog=ignore_analog,.waiting_speed=INT_MIN,.waiting_index=INT_MIN,.done=1,
        .position=tp->currentPos,.unlock_request=-1,.limits={.depth=50,.gap_cycles=4}};
    tp->spindle.waiting_for_index=tp->spindle.waiting_for_atspeed=INT_MIN;
    tp->goalPos=tp->currentPos;
    tp->done=1;
    return 0;
}

static int xyz_only(const TC_STRUCT *t) {
    if(t->motion_type==TC_LINEAR)
        return !t->coords.line.abc.tmag && !t->coords.line.uvw.tmag;
    return t->motion_type==TC_CIRCULAR && !t->coords.circle.abc.tmag &&
        !t->coords.circle.uvw.tmag && !t->coords.circle.xyz.spiral &&
        !t->coords.circle.xyz.rHelix.x && !t->coords.circle.xyz.rHelix.y &&
        !t->coords.circle.xyz.rHelix.z;
}

static int connected(const EmcPose *a,const EmcPose *b) {
    double d[]={a->tran.x-b->tran.x,a->tran.y-b->tran.y,a->tran.z-b->tran.z,
        a->a-b->a,a->b-b->b,a->c-b->c,a->u-b->u,a->v-b->v,a->w-b->w};
    for(unsigned i=0;i<9;i++) if(!(fabs(d[i])<=1e-9)) return 0;
    return 1;
}

int runtime_enqueue(TP_STRUCT *tp,Runtime *r,const TC_STRUCT *input,int *mode) {
    if(!tp || !r || !input || !mode || !tp->queue.queue || tp->aborting || tp->reverse_run ||
       tp->nextId==INT_MAX || input->active || input->progress!=0. ||
       !isfinite(r->feed.maximum) || r->feed.maximum<=0. ||
       (input->motion_type!=TC_LINEAR && input->motion_type!=TC_CIRCULAR) ||
       !isfinite(input->target) || input->target<=0. || !isfinite(input->maxvel) ||
       input->maxvel<=0. || !isfinite(input->maxaccel) || input->maxaccel<=0. ||
       !isfinite(input->reqvel) || input->reqvel<=0. || !isfinite(input->tolerance) ||
       input->tolerance<0. || !isfinite(tp->cycleTime) || tp->cycleTime<=0. ||
       (input->synchronized && !(input->uu_per_rev>0.))) return TP_ERR_RANGE;
    TC_STRUCT next=*input,prev,arc={0};
    TC_STRUCT *last=tcqLast(&tp->queue);
    next.id=tp->nextId;
    next.cycle_time=tp->cycleTime;
    EmcPose start,goal;
    if(tcGetPosReal(&next,TC_GET_STARTPOINT,&start) || !connected(&start,&tp->goalPos) ||
       tcGetPosReal(&next,TC_GET_ENDPOINT,&goal) || !connected(&goal,&goal)) return TP_ERR_GEOM;
    if(r->limits.velocity[0]>0.) {
        Segment s=snapshot(tp,&next,0);
        if(!xyz_only(&next) || next.synchronized || planner_limit(&s,&next.coords,&r->limits))
            return TP_ERR_GEOM;
        next.maxvel=s.maximum;
        next.maxaccel=s.c.max_accel;
    }
    int selected=NO_BLEND,consume=0;
    int edit=last && !last->active && !last->progress && !last->finalized &&
             !last->splitting && !last->remove && !last->blending_next;
    // An immutable tail must not start an unchecked overlapping junction.
    if(r->limits.velocity[0]>0. && last && !edit &&
       last->term_cond==TC_TERM_COND_PARABOLIC) return TP_ERR_FAIL;
    if(edit) {
        prev=*last;
        if(prev.term_cond==TC_TERM_COND_PARABOLIC) {
            Choice result={0};
            Segment a=snapshot(tp,&prev,0),b=snapshot(tp,&next,0);
            if(!next.finalized && !prev.synchronized && !next.synchronized &&
               prev.indexer_jnum==-1 && next.indexer_jnum==-1 && !next.atspeed &&
               !next.syncdio.anychanged && xyz_only(&prev) && xyz_only(&next) &&
               (prev.canon_motion_type==1)==(next.canon_motion_type==1)) {
                Feed feed={r->feed.maximum,r->feed.maximum,tp->vLimit,0,0};
                selected=planner_join(&a,&b,&prev.coords,&next.coords,feed,tp->cycleTime,&r->limits,&result);
            }
            if(selected==NO_BLEND) {
                prev=*last; next.coords=input->coords;
                prev.term_cond=TC_TERM_COND_STOP;
                prev.finalvel=0.;
            } else if(selected==ARC_BLEND || selected==TANGENT_SEGMENTS_BLEND) {
                prev.term_cond=TC_TERM_COND_TANGENT;
                prev.finalvel=result.speed;
                prev.kink_vel=result.speed;
                if(selected==ARC_BLEND) {
                    prev.target=a.c.length;
                    next.target=b.c.length;
                    arc.id=next.id;
                    arc.canon_motion_type=prev.canon_motion_type;
                    arc.tag=prev.tag;
                    arc.enables=prev.enables;
                    arc.motion_type=TC_SPHERICAL;
                    arc.coords.arc.xyz=result.arc;
                    EmcPose end;
                    if(tcGetPosReal(&prev,TC_GET_ENDPOINT,&end)) return TP_ERR_GEOM;
                    arc.coords.arc.abc=(PmCartesian){end.a,end.b,end.c};
                    arc.coords.arc.uvw=(PmCartesian){end.u,end.v,end.w};
                    arc.target=arc.nominal_length=result.arc.angle*result.arc.radius;
                    arc.reqvel=arc.target_vel=fmin(result.speed,fmin(prev.reqvel,next.reqvel));
                    arc.finalvel=arc.maxvel=result.speed;
                    arc.maxaccel=result.acceleration;
                    arc.acc_ratio_tan=.5;
                    arc.cycle_time=tp->cycleTime;
                    arc.kink_vel=-1.;
                    arc.indexer_jnum=-1;
                    arc.term_cond=TC_TERM_COND_TANGENT;
                    arc.finalized=1;
                    double lead;
                    consume=planner_consume(prev.motion_type==TC_LINEAR,prev.syncdio.anychanged,
                        prev.blend_prev,prev.atspeed,prev.target,0.,result.speed,tp->cycleTime,
                        r->limits.gap_cycles,&lead);
                    if(consume) {
                        arc.coords.arc.xyz.line_length=lead;
                        arc.target=arc.nominal_length=arc.target+lead;
                        arc.id=prev.id;
                    }
                }
            }
            next.blend_prev=selected==PARABOLIC_BLEND;
        }
        prev.finalized=1;
    }
    if(planner_publish(&tp->queue,consume?&arc:edit?&prev:NULL,selected==ARC_BLEND&&!consume?&arc:NULL,
                       &next,sizeof(next))) return TP_ERR_FAIL;
    replan(tp,r);
    tp->nextId++;
    tp->goalPos=goal;
    tp->depth=tcqLen(&tp->queue);
    tp->done=r->done=0;
    *mode=selected;
    return TP_ERR_OK;
}
extern int planner_set_direction(int *,int,double,int,int);
int runtime_direction(TP_STRUCT *tp,Runtime *r,int dir) {
    if(!tp || !r || !isfinite(r->velocity)) return TP_ERR_RANGE;
    int reverse=tp->reverse_run;
    int rc=planner_set_direction(&reverse,dir,r->velocity,tp->spindle.waiting_for_index,
                                 tp->spindle.waiting_for_atspeed);
    tp->reverse_run=reverse;
    return rc;
}
int runtime_command(TP_STRUCT *tp,enum PlannerCommand cmd) {
    if(!tp) return TP_ERR_MISSING_INPUT;
    switch(cmd) {
        case PLANNER_PAUSE: tp->pausing=1; break;
        case PLANNER_RESUME:
            if(tp->aborting) return TP_ERR_FAIL;
            tp->pausing=0;
            break;
        case PLANNER_ABORT:
            tp->aborting=tp->pausing=1;
            tp->syncdio=(syncdio_t){0};
            break;
        default: return TP_ERR_RANGE;
    }
    return TP_ERR_OK;
}

int runtime_cycle(TP_STRUCT *tp,Runtime *r,long period_ns,PlannerStatus *out) {
    if(!tp || !r || !out || period_ns<=0 || fabs(tp->cycleTime*1e9-period_ns)>.5 ||
       !isfinite(tp->vLimit) || tp->vLimit<0. || !isfinite(r->frequency) ||
       !isfinite(r->spindle.feedback) || !isfinite(r->spindle.measured) ||
       !isfinite(r->spindle.speed)) return TP_ERR_RANGE;
    TC_STRUCT *current=tcqItem(&tp->queue,0);
    if(current && current->synchronized &&
       (tp->spindle.spindle_num<0 || tp->spindle.spindle_num>=r->spindle_count ||
        !(current->uu_per_rev>0.) || !isfinite(current->uu_per_rev))) return TP_ERR_RANGE;
    int rc=runtime_tick(tp,r);
    if(rc<0) return rc;
    tp->depth=tcqLen(&tp->queue);
    *out=(PlannerStatus){tp->currentPos,r->dtg,r->velocity,r->requested,r->remaining,
        tp->execId,tp->motionType,tp->depth,tp->activeDepth,tp->done,tp->pausing,
        tp->aborting,r->waiting_speed,r->waiting_index,r->index_enable,r->synced,
        r->unlock_request};
    return rc;
}

int runtime_tick(TP_STRUCT *tp,Runtime *r) {
    if(!tp || !r || !r->digital || !r->analog || !tp->queue.queue ||
       !isfinite(tp->cycleTime) || tp->cycleTime<=0 || !isfinite(r->feed.scale) ||
       r->feed.scale<0 || !isfinite(r->feed.maximum) || r->feed.maximum<0 ||
       (unsigned)r->spindle_count>EMCMOT_MAX_SPINDLES ||
       (unsigned)r->digital_count>EMCMOT_MAX_DIO || (unsigned)r->analog_count>EMCMOT_MAX_AIO)
        return TP_ERR_RANGE;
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
    if(rc<0) return rc;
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
    } else if(r->queue_action==1) {
        if(tcqPop(&tp->queue)) return TP_ERR_FAIL;
    } else if(r->queue_action==-1 && tcqBackStep(&tp->queue)) return TP_ERR_REVERSE_EMPTY;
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
