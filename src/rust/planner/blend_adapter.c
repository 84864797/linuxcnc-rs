// SPDX-License-Identifier: GPL-2.0-only
// C ABI used by the optional differential tests.
#include "tc.h"
#include "blendmath.h"
#include "blend_adapter.h"

extern void planner_tolerance(double,double,double,double,double *,double *);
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

typedef struct {
    PmCartesian point,binormal,normal,first,second,center1,center2;
    double radius1,radius2,radius,tolerance;
    int convex1,convex2;
} Junction;
typedef struct {PmCartesian center; double first,second;} Trim;
extern int planner_trim(const Junction *,int,Trim *);

static int trim_pair(BlendPoints3 *out,const BlendParameters *p,const BlendGeom3 *g,int kind) {
    // BlendGeom3 has no circle data on a straight leg.
    Junction j = {.point=g->P, .binormal=g->binormal, .radius=p->R_plan,
                  .tolerance=p->tolerance};
    if (kind == 0) {
        j.first = g->u1;
    } else {
        j.center1 = g->center1;
        j.radius1 = g->radius1;
        j.convex1 = p->convex1;
    }
    if (kind == 1) {
        j.second = g->u2;
    } else {
        j.center2 = g->center2;
        j.radius2 = g->radius2;
        j.convex2 = p->convex2;
    }
    if (kind == 2) j.normal = g->normal;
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
