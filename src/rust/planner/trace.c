// SPDX-License-Identifier: GPL-2.0-only
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "tp_types.h"
#include "blendmath.h"

int tcFindBlendTolerance(const TC_STRUCT *, const TC_STRUCT *, double *, double *);

void profile_step(TP_STRUCT *, TC_STRUCT *, const TC_STRUCT *, int, double *, double *);
static TC_STRUCT space[512];

static void snapshot(TC_QUEUE_STRUCT *q, int ret) {
    TC_STRUCT *head = tcqItem(q, 0), *tail = tcqLast(q);
    TC_STRUCT *mid = tcqItem(q, tcqLen(q)/2);
    printf("Q %d %d %d %d %d %d %d %d %d %d %d %d %d\n",
           ret, tcqLen(q), tcqFull(q), q->start, q->end, q->rend, q->_rlen, q->allFull,
           head ? head->id : -1, tail ? tail->id : -1, mid ? mid->id : -1,
           tcqItem(q,-1)!=NULL, tcqItem(q,tcqLen(q))!=NULL);
}

static void queue_trace(int size) {
    TC_QUEUE_STRUCT q = {0};
    TC_STRUCT tc = {0};
    memset(space,0,sizeof(space));
    snapshot(&q,tcqCreate(&q, size, space));
    snapshot(&q,tcqPop(&q));
    for(int i=0;i<=size;i++) {
        tc.id = i+1;
        snapshot(&q,tcqPut(&q,&tc));
    }
    snapshot(&q,tcqPopBack(&q));
    snapshot(&q,tcqInit(&q));
    for(int i=0;i<1200;i++) {
        tc.id = i+1;
        tc.syncdio.aios[EMCMOT_MAX_AIO-1] = i+0.5;
        tc.is_blending = i%3;
        snapshot(&q,tcqPut(&q,&tc));
        TC_STRUCT *t = tcqLast(&q);
        if(!t || t->syncdio.aios[EMCMOT_MAX_AIO-1]!=i+0.5 || t->is_blending!=i%3)
            puts("BAD SEGMENT COPY");
        snapshot(&q,tcqPop(&q));
    }
    for(int i=0;i<202;i++) snapshot(&q,tcqBackStep(&q));
    snapshot(&q,tcqRemove(&q,-1));
    snapshot(&q,tcqRemove(&q,size+1));
    snapshot(&q,tcqRemove(&q,tcqLen(&q)/2));
    snapshot(&q,tcqDelete(&q));
}

static void bits(double x) {
    uint64_t u;
    memcpy(&u,&x,sizeof u);
    printf(" %016llx",(unsigned long long)u);
}

static void blend_trace(void) {
    TC_STRUCT a={0}, b={0};
    BlendPoints3 pts={0};
    BlendParameters p={0};
    for(int i=0;i<12000;i++) {
        a.nominal_length=i%31==0 ? 1e-14 : 0.1+(i%99)*0.5;
        b.nominal_length=0.01+(i%37)*0.02;
        a.tolerance=(i%6)*0.05;
        b.tolerance=(i%5)*0.03;
        double nominal;
        tcFindBlendTolerance(&a,&b,&p.tolerance,&nominal);
        p.L1=a.nominal_length*0.5;
        p.L2=b.nominal_length*0.5;
        p.v_req=0.05+(i%29)*0.5;
        p.v_goal=1.2*p.v_req;
        p.theta=0.001+(i%1569)*0.001;
        p.phi=3.141592653589793-2.*p.theta;
        p.a_max=50.+i%1000;
        p.a_n_max=p.a_max*0.75;
        int result=blendComputeParameters(&p);
        printf("B %d %d",i,result);
        bits(nominal); bits(p.tolerance); bits(p.R_plan); bits(p.d_plan);
        bits(p.v_plan); bits(p.v_actual); bits(p.s_arc);
        a.motion_type=i%13 ? TC_LINEAR : TC_CIRCULAR;
        a.blend_prev=i%7==0;
        a.atspeed=i%11==0;
        a.syncdio.anychanged=i%5==0;
        a.cycle_time=0.001;
        pts.trim1=p.d_plan;
        a.target=pts.trim1+p.v_plan*(i%10)*a.cycle_time;
        int rc=blendCheckConsume(&p,&pts,i%17 ? &a : NULL,4);
        printf(" %d %d",rc,p.consume);
        bits(p.line_length); putchar('\n');
    }
}

static void cycle_trace(void) {
    TP_STRUCT tp = {0};
    TC_STRUCT c = {0}, next = {0};
    uint32_t seed=20910;
    for(int series=0;series<1000;series++) {
        seed=seed*1664525u+1013904223u;
        tp.reverse_run=series%7==0;
        c.cycle_time=series%83==0 ? 1e-13 : (1+seed%8)*0.00025;
        c.target=series%9==0 ? 0.00001 : (1+seed%500)/100.;
        c.progress=tp.reverse_run ? c.target : 0.;
        c.currentvel=(seed%31)/10.;
        c.maxaccel=10.+seed%900;
        c.acc_ratio_tan=0.5;
        c.motion_type=1+series%4;
        c.term_cond=(series/4)%4;
        c.kink_accel_reduce=(seed%11)/20.;
        c.kink_accel_reduce_prev=(seed%7)/20.;
        c.blend_prev=series%3==0;
        c.accel_mode=(series/16)%2;
        c.finalvel=series%5 ? 1.+seed%5 : 0.;
        c.vel_at_blend_start=0.;
        next.target_vel=1.+seed%7;
        for(int i=0;i<100;i++){
            c.target_vel=(i>=40 && i<60) ? 0. : 1.+seed%15;
            c.blending_next=i>75;
            double a,d;
            profile_step(&tp,&c,series%11 ? &next : NULL,series%13==0,&a,&d);
            printf("P %d %d %d",series,i,c.on_final_decel);
            bits(c.progress); bits(c.currentvel); bits(c.vel_at_blend_start);
            bits(a); bits(d); putchar('\n');
        }
    }
}

void path_trace(void);
int main(void) {
    const int sizes[]={1,2,32,200,220,221,256,512};
    for(unsigned i=0;i<sizeof sizes/sizeof sizes[0];i++) queue_trace(sizes[i]);
    cycle_trace();
    blend_trace();
    path_trace();
    return 0;
}
