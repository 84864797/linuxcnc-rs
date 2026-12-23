// SPDX-License-Identifier: GPL-2.0-only
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "runtime.h"
#include "blendmath.h"
#define CHECK(x) do { if(!(x)) {fprintf(stderr,"case %d line %d: %s\n",scenario,__LINE__,#x);exit(1);} } while(0)
static int scenario,writes;
static void digital(int i,int v){CHECK(i==3 && v==1);writes++;}
int tcGetPosReal(const TC_STRUCT *,int,EmcPose *);
static TC_STRUCT move(int second,int circular){
    TC_STRUCT t={.motion_type=TC_LINEAR,.canon_motion_type=2,.maxaccel=120.,
        .maxvel=2.,.reqvel=2.,.target_vel=2.,.target=1.,.nominal_length=1.,
        .term_cond=second?TC_TERM_COND_EXACT:TC_TERM_COND_PARABOLIC,.indexer_jnum=-1,
        .kink_vel=-1.,.tolerance=.15,.acc_ratio_tan=.5};
    if(circular){
        t.motion_type=TC_CIRCULAR;
        PmCircle c={.normal={0,0,1},.angle=1.5707963267948966,.radius=1.};
        c.center=second?(PmCartesian){-1,0,0}:(PmCartesian){0,1,0};
        c.rTan.x=second?1:-1;
        c.rPerp.y=c.rTan.x;
        t.coords.circle.xyz=c;
        CHECK(!findSpiralArcLengthFit(&c,&t.coords.circle.fit));
        t.target=t.nominal_length=c.angle;
    }else{
        t.coords.line.xyz=second?(PmCartLine){.end={0,1,0},.uVec={0,1,0},.tmag=1.}:
                                  (PmCartLine){.start={-1,0,0},.uVec={1,0,0},.tmag=1.};
    }
    return t;
}
static void check_path(void) {
    TC_STRUCT storage[8]={0};
    TP_STRUCT tp={.vLimit=4.,.cycleTime=.001,.nextId=15};
    Runtime r;
    int mode=99;
    TC_STRUCT a=move(0,scenario<4 && (scenario&1)),b=move(1,scenario<4 && (scenario&2));
    if(scenario==5) a.term_cond=TC_TERM_COND_EXACT;
    if(scenario==6) b.coords.line.xyz=(PmCartLine){.end={1,0,0},.uVec={1,0,0},.tmag=1.};
    if(scenario==7) b.atspeed=1;
    if(scenario==8) a.tolerance=b.tolerance=1e-10;
    a.syncdio.anychanged=1;a.syncdio.dio_mask=8;a.syncdio.dios[3]=1;
    if(scenario==9 || scenario==10) {
        a.coords.line.xyz.start.x=-.01;
        a.target=a.nominal_length=a.coords.line.xyz.tmag=.01;
        if(scenario==9) a.syncdio.anychanged=0;
    }
    if(scenario==12) {
        b=move(1,1);
        b.acc_ratio_tan=.8;
    }
    CHECK(!tcqCreate(&tp.queue,scenario==4 || scenario==9?2:8,storage));
    CHECK(!tcGetPosReal(&a,TC_GET_STARTPOINT,&tp.currentPos));
    CHECK(runtime_init(&tp,&r,sizeof r,0)<0);
    CHECK(runtime_init(&tp,&r,sizeof r-1,PLANNER_ABI_VERSION)<0);
    CHECK(!runtime_init(&tp,&r,sizeof r,PLANNER_ABI_VERSION));
    writes=0;r.digital_count=4;r.digital=digital;
    PlannerLimits limits={{2.,1.,.01},{100.,80.,.1},20,50};
    if(scenario>=9) {
        if(scenario==12) limits.acceleration[1]=1.;
        limits.velocity[0]=NAN;
        CHECK(runtime_configure(&tp,&r,&limits)==TP_ERR_RANGE);
        limits.velocity[0]=2.;
        CHECK(!runtime_configure(&tp,&r,&limits));
    }
    CHECK(!runtime_enqueue(&tp,&r,&a,&mode) && mode==NO_BLEND);
    CHECK(runtime_configure(&tp,&r,&limits)==TP_ERR_RANGE);
    if(scenario==4){
        TC_STRUCT saved=storage[0];
        CHECK(runtime_enqueue(&tp,&r,&b,&mode)<0);
        CHECK(tp.nextId==16 && tp.queue._len==1 && !memcmp(&saved,storage,sizeof saved));
        return;
    }
    CHECK(!runtime_enqueue(&tp,&r,&b,&mode));
    CHECK(mode==(scenario<4 || (scenario>=9 && scenario<=11)?ARC_BLEND:scenario==6?TANGENT_SEGMENTS_BLEND:
                 scenario==8?PARABOLIC_BLEND:NO_BLEND));
    CHECK(tp.nextId==17 && tp.depth==(scenario<4 || scenario==10 || scenario==11?3:2));
    if(scenario==9) {
        EmcPose start;
        CHECK(storage[0].motion_type==TC_SPHERICAL && storage[0].id==15);
        CHECK(storage[0].coords.arc.xyz.line_length>0.);
        CHECK(!tcGetPosReal(storage,TC_GET_STARTPOINT,&start));
        CHECK(fabs(start.tran.x+.01)<1e-12 && fabs(start.tran.y)<1e-12);
    }
    if(scenario==10) CHECK(storage[0].motion_type==TC_LINEAR && !storage[1].coords.arc.xyz.line_length);
    if(scenario==11) {
        CHECK(storage[0].maxaccel==100. && storage[0].maxvel==2.);
        CHECK(storage[2].maxaccel==80. && storage[2].maxvel==1.);
        CHECK(storage[1].maxaccel==80. && storage[1].maxvel<=1.);
    }
    if(scenario==12) {
        CHECK(storage[0].term_cond==TC_TERM_COND_STOP);
        CHECK(fabs(storage[1].maxvel-sqrt(.6))<1e-12);
    }
    if(scenario<4) {
        CHECK(storage[1].motion_type==TC_SPHERICAL && storage[1].id==storage[2].id);
        CHECK(storage[0].target<a.target && storage[2].target<b.target);
        for(int i=0;i<2;i++) {
            EmcPose p,q;
            CHECK(!tcGetPosReal(storage+i,TC_GET_ENDPOINT,&p));
            CHECK(!tcGetPosReal(storage+i+1,TC_GET_STARTPOINT,&q));
            CHECK(hypot(p.tran.x-q.tran.x,p.tran.y-q.tran.y)<1e-10);
        }
    }
    EmcPose goal;
    CHECK(!tcGetPosReal(&b,TC_GET_ENDPOINT,&goal));
    r.digital_count=65;
    CHECK(runtime_tick(&tp,&r)==TP_ERR_RANGE && !writes);
    r.digital_count=4;
    PlannerStatus status={0};
    CHECK(runtime_cycle(&tp,&r,2000000,&status)==TP_ERR_RANGE && !writes);
    r.spindle.feedback=NAN;
    CHECK(runtime_cycle(&tp,&r,1000000,&status)==TP_ERR_RANGE && !writes);
    r.spindle.feedback=0.;
    for(int i=0;tp.queue._len;i++){
        CHECK(i<5000);
        if(i==30) CHECK(!runtime_command(&tp,PLANNER_PAUSE));
        if(i==100) CHECK(!runtime_command(&tp,PLANNER_RESUME));
        CHECK(runtime_cycle(&tp,&r,1000000,&status)==0);
        CHECK(status.queued==tp.queue._len && status.position.tran.x==tp.currentPos.tran.x);
        if(i==99) CHECK(status.paused && status.velocity==0.);
    }
    CHECK(writes==(scenario!=9));
    CHECK(hypot(tp.currentPos.tran.x-goal.tran.x,tp.currentPos.tran.y-goal.tran.y)<1e-9);
    CHECK(runtime_cycle(&tp,&r,1000000,&status)==TP_ERR_WAITING && status.done);
    TC_STRUCT last=move(0,0);
    last.coords.line.xyz.start.z=tp.currentPos.tran.z+1.;
    CHECK(runtime_enqueue(&tp,&r,&last,&mode)==TP_ERR_GEOM && !tp.queue._len);
    last.coords.line.xyz.start=last.coords.line.xyz.end=tp.currentPos.tran;
    last.coords.line.xyz.end.x+=last.target;
    CHECK(!runtime_enqueue(&tp,&r,&last,&mode));
    CHECK(!runtime_command(&tp,PLANNER_ABORT));
    CHECK(runtime_command(&tp,PLANNER_RESUME)<0);
    CHECK(runtime_cycle(&tp,&r,1000000,&status)==TP_ERR_STOPPED);
    CHECK(!status.queued && status.done && !status.aborting && writes==(scenario!=9));
}
static void check_lookahead(void) {
    TC_STRUCT storage[8]={0},a=move(0,0);
    TP_STRUCT tp={.vLimit=4.,.cycleTime=.001,.currentPos={.tran={-1,0,0}}};
    Runtime r;
    int mode;
    CHECK(!tcqCreate(&tp.queue,8,storage));
    CHECK(!runtime_init(&tp,&r,sizeof r,PLANNER_ABI_VERSION));
    CHECK(!runtime_enqueue(&tp,&r,&a,&mode));
    a.target=a.nominal_length=a.coords.line.xyz.tmag=.01;
    a.coords.line.xyz.start.x=0.;
    a.coords.line.xyz.end.x=.01;
    CHECK(!runtime_enqueue(&tp,&r,&a,&mode) && mode==TANGENT_SEGMENTS_BLEND);
    double before=storage[0].finalvel;
    CHECK(before>0. && before<1.);
    a.coords.line.xyz.start.x=.01;
    a.coords.line.xyz.end.x=.02;
    CHECK(!runtime_enqueue(&tp,&r,&a,&mode));
    CHECK(storage[0].finalvel>before && storage[0].finalvel<=2.);
    storage[0].active=1;
    TC_STRUCT saved=storage[0];
    a.coords.line.xyz.start.x=.02;
    a.coords.line.xyz.end.x=.03;
    CHECK(!runtime_enqueue(&tp,&r,&a,&mode));
    CHECK(!memcmp(&saved,storage,sizeof saved));
}
static void check_wrapped_tail(void) {
    TC_STRUCT storage[80]={0},a=move(0,0);
    TP_STRUCT tp={.vLimit=4.,.cycleTime=.001};
    Runtime r;
    int mode;
    CHECK(!tcqCreate(&tp.queue,80,storage));
    CHECK(!runtime_init(&tp,&r,sizeof r,PLANNER_ABI_VERSION));
    PlannerLimits limits={{1.,2.,3.},{6.,20.,30.},0,3};
    CHECK(!runtime_configure(&tp,&r,&limits));
    tp.queue.start=tp.queue.end=12;
    a.coords.line.xyz.uVec=(PmCartesian){.6,.8,0.};
    for(int i=0;i<72;i++) {
        a.coords.line.xyz.start=tp.goalPos.tran;
        a.coords.line.xyz.end=(PmCartesian){.6*(i+1),.8*(i+1),0.};
        CHECK(!runtime_enqueue(&tp,&r,&a,&mode));
        CHECK(!i || mode==TANGENT_SEGMENTS_BLEND);
    }
    CHECK(storage[0].maxaccel==10. && fabs(storage[0].maxvel-1./.6)<1e-12);
    CHECK(storage[2].finalvel>0. && !storage[3].finalvel);
}
// Measure motion at the commanded positions, independently of reported limits.
static void check_axis_motion(void) {
    TC_STRUCT storage[8]={0}, line=move(0,0);
    TP_STRUCT tp={.cycleTime=.001,.vLimit=4.,.currentPos={.tran={-1,0,0}}};
    Runtime r;
    PlannerLimits limits={{.5,1.,1.},{10.,20.,20.},4,50};
    PlannerStatus status={0};
    int mode;
    CHECK(!tcqCreate(&tp.queue,8,storage));
    CHECK(!runtime_init(&tp,&r,sizeof r,PLANNER_ABI_VERSION));
    CHECK(!runtime_configure(&tp,&r,&limits));
    line.term_cond=TC_TERM_COND_STOP;
    CHECK(!runtime_enqueue(&tp,&r,&line,&mode));
    double previous=0., peak=0.;
    for(int tick=0;tp.queue._len;tick++) {
        CHECK(tick<3000);
        if(tick==400) CHECK(!runtime_command(&tp,PLANNER_PAUSE));
        if(tick==600) CHECK(!runtime_command(&tp,PLANNER_RESUME));
        double x=tp.currentPos.tran.x;
        CHECK(!runtime_cycle(&tp,&r,1000000,&status));
        double vx=(tp.currentPos.tran.x-x)/tp.cycleTime;
        CHECK(vx>=-1e-10 && vx<=limits.velocity[0]+1e-10);
        CHECK(fabs(vx-previous)<=limits.acceleration[0]*tp.cycleTime+1e-10);
        if(tick>=500 && tick<600) CHECK(status.paused && vx==0.);
        peak=fmax(peak,vx);
        previous=vx;
    }
    CHECK(peak>.49 && fabs(tp.currentPos.tran.x)<1e-10);
    CHECK(previous<=limits.acceleration[0]*tp.cycleTime+1e-10);
}
int main(void){
    for(scenario=0;scenario<13;scenario++) check_path();
    check_lookahead();
    scenario++;
    check_wrapped_tail();
    scenario++;
    check_axis_motion();
    puts("16 automatic enqueue and runtime interface scenarios passed");
    return 0;
}
