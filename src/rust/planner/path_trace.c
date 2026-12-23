// SPDX-License-Identifier: GPL-2.0-only
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "tp_types.h"
#include "blendmath.h"
#include "runtime.h"

int optimize_path(TP_STRUCT *, int, double);
int run_tick(TP_STRUCT *, int, double);
int planner_circle(const PmCircle *,const SpiralArcLengthFit *,double,PmCartesian *);
int tcGetPosReal(const TC_STRUCT *,int,EmcPose *);

static void bits(double x) {
    uint64_t n;
    memcpy(&n,&x,sizeof n);
    printf(" %016llx",(unsigned long long)n);
}
static void point(PmCartesian p) { bits(p.x); bits(p.y); bits(p.z); }
static void pose(EmcPose p) {
    point(p.tran); bits(p.a); bits(p.b); bits(p.c); bits(p.u); bits(p.v); bits(p.w);
}

// Also test continuity independently of agreement between the two implementations.
static void check_join(const TC_STRUCT *before, const TC_STRUCT *after) {
    EmcPose a,b;
    assert(tcGetPosReal(before,TC_GET_ENDPOINT,&a)==0);
    assert(tcGetPosReal(after,TC_GET_STARTPOINT,&b)==0);
    double u[]={a.tran.x,a.tran.y,a.tran.z,a.a,a.b,a.c,a.u,a.v,a.w};
    double v[]={b.tran.x,b.tran.y,b.tran.z,b.a,b.b,b.c,b.u,b.v,b.w};
    for(int j=0;j<9;j++) assert(fabs(u[j]-v[j])<1e-12);
}

static TC_STRUCT storage[64];
static void lookahead(void) {
    for(int k=0;k<500;k++) {
        TP_STRUCT tp={.cycleTime=0.001,.vLimit=4.};
        assert(tcqCreate(&tp.queue,64,storage)==0);
        int count=1+k%39;
        for(int i=0;i<count;i++) {
            int j=i+7*k;
            TC_STRUCT t={.target=0.0001+(j%47)*0.01,.reqvel=3.,.maxvel=7.+j%8,
                .maxaccel=25.+j%15,.acc_ratio_tan=0.5,.motion_type=1+j%4,
                .kink_vel=j%6 ? -1.:1.5,.term_cond=j%11 ? TC_TERM_COND_TANGENT : TC_TERM_COND_STOP,
                .finalvel=0.25,.atspeed=j%13==0,.finalized=(i!=count-1 || k%2),
                .blending_next=j%53==0,.splitting=j%61==0,.synchronized=j%3,
                .is_blending=j%7==0,.active_depth=-20};
            if(j%23==0) t.progress=0.25*t.target;
            if(t.motion_type==TC_LINEAR && j%3==0)
                t.coords.line.xyz.tmag_zero=t.coords.line.uvw.tmag_zero=1;
            assert(tcqPut(&tp.queue,&t)==0);
        }
        assert(optimize_path(&tp,k%30,1.5)==0);
        for(int i=0;i<count;i++){
            TC_STRUCT *t=tcqItem(&tp.queue,i);
            printf("L %d %d %d %d",k,i,t->active_depth,t->optimization_state);
            bits(t->maxvel); bits(t->finalvel); putchar('\n');
        }
    }
}

static void geometry(void) {
    TC_STRUCT unknown = {0};
    EmcPose unchanged = {.tran={1.,2.,3.}, .a=4., .b=5., .c=6., .u=7., .v=8., .w=9.};
    assert(tcGetPosReal(&unknown, TC_GET_PROGRESS, &unchanged) == TP_ERR_FAIL);
    assert(unchanged.tran.x == 1. && unchanged.tran.y == 2. && unchanged.tran.z == 3. &&
           unchanged.a == 4. && unchanged.b == 5. && unchanged.c == 6. &&
           unchanged.u == 7. && unchanged.v == 8. && unchanged.w == 9.);

    for(int k=0;k<120;k++){
        double angle=0.01+0.11*k;
        PmCircle c={.center={1.,-2.,0.5},.rTan={2.,0.,0.},.rPerp={0.,1.2,1.6},
            .rHelix={0.,-0.8*(k%5),0.6*(k%5)},.radius=2.,.angle=angle,.spiral=(k%3-1)*0.75};
        SpiralArcLengthFit f={0};
        assert(findSpiralArcLengthFit(&c,&f)==0);
        double h=c.rHelix.y*c.rHelix.y+c.rHelix.z*c.rHelix.z;
        double length=sqrt(f.total_planar_length*f.total_planar_length+h);
        SphericalArc arc={.start={3.,-2.,0.5},.center={1.,-2.,0.5},.rStart={2.,0.,0.},
            .rEnd={0.,1.2,1.6},.uTan={0.,0.6,0.8},.radius=2.,.line_length=(k%4)*0.25,
            .angle=1.5707963267948966,.Sangle=1.};
        PmCartLine abc={.start={1.,-2.,3.},.uVec={0.,0.6,0.8},.tmag=30.};
        PmCartLine uvw={.start={7.,6.,5.},.end={7.,6.,5.},.uVec={-1.,0.,0.},
                        .tmag=k%2 ? 0.:2.,.tmag_zero=k%2};
        PmCartLine xyz={.start={0.,-1.,3.},.uVec={1.,0.,0.},.tmag=length};
        TC_STRUCT tc={.target=length,.motion_type=1+k%4};
        switch(tc.motion_type) {
        case TC_LINEAR: tc.coords.line=(PmLine9){xyz,abc,uvw}; break;
        case TC_CIRCULAR: tc.coords.circle=(PmCircle9){c,abc,uvw,f}; break;
        case TC_SPHERICAL:
            tc.target=arc.angle*arc.radius+arc.line_length;
            tc.coords.arc=(Arc9){arc,abc.start,uvw.start}; break;
        case TC_RIGIDTAP:
            tc.coords.rigidtap.xyz=xyz;
            tc.coords.rigidtap.aux_xyz=(PmCartLine){.start={length,-1.,3.},.uVec={-1.,0.,0.},.tmag=length};
            tc.coords.rigidtap.abc=abc.start;
            tc.coords.rigidtap.uvw=uvw.start;
            tc.coords.rigidtap.state=(k/4)%6; break;
        }
        for(int i=0;i<=100;i++){
            PmCartesian p;
            printf("G %d %d",k,i);
            bits(f.b0); bits(f.b1); bits(f.total_planar_length);
            assert(planner_circle(&c,&f,i*length/100.,&p)==0);
            point(p);
            assert(arcPoint(&arc,i*(arc.angle*arc.radius+arc.line_length)/100.,&p)==0);
            point(p);
            putchar('\n');
            EmcPose pos;
            tc.progress=tc.target*i/100.;
            int mode=i==0 ? TC_GET_STARTPOINT : i==100 ? TC_GET_ENDPOINT : TC_GET_PROGRESS;
            assert(tcGetPosReal(&tc,mode,&pos)==0);
            printf("N %d %d",k,i); pose(pos); putchar('\n');
        }
    }
}

static void continuous(int k){
    TP_STRUCT tp={.cycleTime=0.001,.vLimit=5.};
    assert(tcqCreate(&tp.queue,64,storage)==0);
    double start=0., x=0., y=0.;
    const double dx[]={1.,0.,-1.,0.},dy[]={0.,1.,0.,-1.};
    for(int i=0;i<12;i++){
        double length=0.008+((i+3*k)%13)*0.00317;
        TC_STRUCT t={.id=i,.cycle_time=tp.cycleTime,.target=length,
            .term_cond=(i==11 || (k%4==0 && i==5)) ? TC_TERM_COND_EXACT : TC_TERM_COND_TANGENT,
            .finalized=1,.maxaccel=250.+k,.motion_type=TC_LINEAR,.kink_vel=-1.,
            .target_vel=1.2,.maxvel=1.2,.reqvel=1.2,.accel_mode=k%2};
        int dir=k%2 ? (i/2)%4 : 0;
        double ux=dx[dir],uy=dy[dir];
        PmCartLine abc={.start={start*2.,0.,0.},.uVec={1.,0.,0.},.tmag=2.*length};
        PmCartLine uvw={.start={0.,0.,-start},.uVec={0.,0.,-1.},.tmag=length};
        if(k%2 && i%2) {
            const double angle=1.5707963267948966;
            double r=length/angle;
            t.motion_type=TC_CIRCULAR;
            t.acc_ratio_tan=0.5;
            t.coords.circle.xyz=(PmCircle){.center={x-r*uy,y+r*ux,0.},
                .rTan={r*uy,-r*ux,0.},.rPerp={r*ux,r*uy,0.},.radius=r,.angle=angle};
            t.coords.circle.abc=abc;
            t.coords.circle.uvw=uvw;
            assert(findSpiralArcLengthFit(&t.coords.circle.xyz,&t.coords.circle.fit)==0);
            x+=r*(ux-uy); y+=r*(uy+ux);
        } else {
            t.coords.line.xyz=(PmCartLine){.start={x,y,0.},.uVec={ux,uy,0.},.tmag=length};
            t.coords.line.abc=abc;
            t.coords.line.uvw=uvw;
            x+=ux*length; y+=uy*length;
        }
        start+=length;
        assert(tcqPut(&tp.queue,&t)==0);
    }
    assert(optimize_path(&tp,30,1.)==0);
    int ticks=0;
    while(tcqLen(&tp.queue)){
        assert(++ticks<5000);
        TC_STRUCT *cur=tcqItem(&tp.queue,0);
        int done=run_tick(&tp,0,1.);
        assert(done>=0);
        TC_STRUCT *next=tcqItem(&tp.queue,1);
        TC_STRUCT *active=done && next ? next : cur;
        assert(active->progress>=0. && active->progress<=active->target);
        assert(isfinite(active->currentvel) && active->currentvel>=0.);
        EmcPose p;
        assert(tcGetPosReal(active,TC_GET_PROGRESS,&p)==0);
        printf("T %d %d %d %d %d",k,ticks,cur->id,cur->splitting,done);
        bits(cur->cycle_time); bits(cur->term_vel); bits(cur->progress);
        bits(active->progress); bits(active->currentvel); pose(p); putchar('\n');
        if(done){
            if(next) {
                check_join(cur,next);
                if(cur->term_cond==TC_TERM_COND_EXACT) assert(next->progress==0.);
                printf("X %d %d",k,cur->id);
                bits(next->currentvel); bits(next->progress); putchar('\n');
            }
            assert(tcqPop(&tp.queue)==0);
        }
    }
}

static void parabolic(int k) {
    TP_STRUCT tp={.cycleTime=0.001,.vLimit=1.4};
    assert(tcqCreate(&tp.queue,64,storage)==0);
    const PmCartesian directions[]={{1.,0.,0.},{0.,1.,0.},{-.6,0.,.8},{-1.,0.,0.}};
    TC_STRUCT a={.cycle_time=tp.cycleTime,.target=.06,.motion_type=TC_LINEAR,
        .term_cond=TC_TERM_COND_PARABOLIC,.finalized=1,.maxaccel=90.+k,
        .target_vel=1.25,.reqvel=1.25,.maxvel=2.,.tolerance=(k/4%3)*.0005,
        .synchronized=k/12%3};
    a.coords.line.xyz=(PmCartLine){.uVec={1.,0.,0.},.tmag=a.target};
    TC_STRUCT b=a;
    b.term_cond=TC_TERM_COND_EXACT;
    b.blend_prev=1;
    b.finalized=k%2;
    b.maxaccel=130.;
    b.target=.035;
    b.target_vel=b.reqvel=.85;
    b.coords.line.xyz=(PmCartLine){.start={a.target,0.,0.},.uVec=directions[k%4],.tmag=b.target};
    assert(tcqPut(&tp.queue,&a)==0 && tcqPut(&tp.queue,&b)==0);
    TC_STRUCT *p=tcqItem(&tp.queue,0), *q=tcqItem(&tp.queue,1);
    int overlap=0,held=0;
    for(int i=0;i<1000;i++) {
        tp.pausing=k>=36 && p->blending_next && held++<4;
        double scale=k%3==0 ? .7 : k%3==1 ? 1. : 1.6;
        int done=run_tick(&tp,0,scale);
        assert(done>=0 && q->target_vel==b.target_vel);
        assert(isfinite(p->currentvel) && isfinite(q->currentvel));
        assert(p->progress>=0. && p->progress<=a.target);
        assert(q->progress>=0. && q->progress<=b.target);
        if(!p->blending_next && !done) assert(q->progress==0.);
        if(!done && q->progress>0. && p->progress<a.target) overlap++;
        PmCartesian u=directions[k%4];
        PmCartesian xyz={p->progress+q->progress*u.x,q->progress*u.y,q->progress*u.z};
        printf("M %d %d %d %d %d",k,i,p->blending_next,q->is_blending,done);
        bits(p->blend_vel); bits(q->blend_vel); bits(p->vel_at_blend_start);
        bits(p->currentvel); bits(q->currentvel); bits(p->progress); bits(q->progress);
        point(xyz); putchar('\n');
        if(done) {
            assert(overlap>0 && p->progress==a.target);
            return;
        }
    }
    assert(0 && "parabolic segment did not finish");
}

void sync_tick(TP_STRUCT *,double,double,int,double *,double *);

static void spindle_trace(int k) {
    TP_STRUCT tp={.cycleTime=.001};
    assert(tcqCreate(&tp.queue,64,storage)==0);
    TC_STRUCT s={.motion_type=TC_LINEAR,.target=10.,.uu_per_rev=.25+.01*k,
        .maxvel=15.,.maxaccel=200.,.synchronized=1+k%2,.sync_accel=k%3==0};
    assert(tcqPut(&tp.queue,&s)==0);
    s.synchronized=k%4==1 ? 0 : 1;
    if(k%5) assert(tcqPut(&tp.queue,&s)==0);
    TC_STRUCT *t=tcqItem(&tp.queue,0), *n=tcqItem(&tp.queue,1);
    double speed=300.,history=0.;
    for(int i=1;i<=200;i++) {
        int dir=k%3==2 ? -1:1;
        double pos=i*.01+(i%11)*.0001;
        t->progress=i*.004;
        t->currentvel=i*.4;
        if(n) n->progress=i*.0001;
        sync_tick(&tp,pos,dir*10.,dir,&speed,&history);
        assert(isfinite(t->target_vel));
        if(n && n->synchronized) assert(n->target_vel==t->target_vel);
        printf("S %d %d %d",k,i,t->sync_accel);
        bits(tp.spindle.offset); bits(tp.spindle.revs);
        bits(t->target_vel); bits(n?n->target_vel:0.); putchar('\n');
    }
}

static void tap_trace(int k) {
    TP_STRUCT tp={.cycleTime=.001};
    assert(tcqCreate(&tp.queue,64,storage)==0);
    TC_STRUCT s={.motion_type=TC_RIGIDTAP,.target=15.,.uu_per_rev=1.,
        .maxvel=25.,.maxaccel=90.,.synchronized=TC_SYNC_POSITION};
    s.coords.rigidtap=(PmRigidTap){.reversal_target=5.,.reversal_scale=1.+.125*k,
        .xyz={.start={1.,2.,3.},.uVec={0.,.6,-.8},.tmag=15.}};
    assert(tcqPut(&tp.queue,&s)==0);
    TC_STRUCT *t=tcqItem(&tp.queue,0);
    PmRigidTap *tap=&t->coords.rigidtap;
    double speed=600., history=0., extra=.002*k;
    double positions[]={0.,4.,5.,5.1,5.08,2.,0.,-.1,-.08,0.};
    int states[]={TAPPING,TAPPING,REVERSING,REVERSING,RETRACTION,RETRACTION,
                  FINAL_REVERSAL,FINAL_REVERSAL,FINAL_PLACEMENT,FINAL_PLACEMENT};
    for(int i=0;i<10;i++) {
        double progress[]={0.,4.,5.,5.1,5.1+extra,3.,tap->reversal_target,
                           tap->reversal_target+extra,tap->reversal_target+extra,0.};
        t->progress=progress[i];
        int dir=k%2 ? -1:1;
        sync_tick(&tp,dir*positions[i],0.,dir,&speed,&history);
        assert((int)tap->state==states[i]);
        assert(isfinite(t->target_vel) && t->target_vel>=0.);
        printf("R %d %d %d %d %d",k,i,tap->state,t->synchronized,tap->aux_xyz.tmag_zero);
        bits(speed); bits(t->target); bits(t->progress); bits(t->target_vel);
        bits(tap->reversal_target); bits(tap->spindlerevs_at_reversal); bits(tp.spindle.revs);
        point(tap->aux_xyz.start); point(tap->aux_xyz.end); point(tap->aux_xyz.uVec);
        bits(tap->aux_xyz.tmag); putchar('\n');
    }
    assert(!t->synchronized && fabs(speed-600.)<1e-10 && t->target_vel==t->maxvel);
}

static int writes;
static void digital(int channel,int value) {
    assert((channel==1 && value==1) || (channel==4 && value==0));
    printf("D %d %d\n",channel,value);
    writes++;
}
static void analog(int channel,double value) {
    assert(channel==2);
    printf("A %d",channel); bits(value); putchar('\n');
    writes++;
}

// Exercise the actual upstream tpRunCycle against the Rust state machine.
static void execute_path(int k) {
    int mode=k%14;
    TP_STRUCT tp={.cycleTime=.001,.vLimit=2.};
    tp.spindle.waiting_for_index=INT_MIN;
    tp.spindle.waiting_for_atspeed=-99; // stale ID must be discarded
    tp.spindle.spindle_num=(k/14)%2;
    assert(tcqCreate(&tp.queue,64,storage)==0);
    Runtime r={.feed={.scale=1.,.maximum=1.5},.frequency=10.,
        .digital_count=6,.analog_count=4,.digital=digital,.analog=analog,
        .spindle={.direction=1,.measured=1.}};
    int overlap=mode>=6 && mode<=9;
    int position=mode==1 || mode==2 || mode==10 || mode==13;
    int count=position || mode==4 || mode==12 ? 1 : 3;
    for(int j=0;j<count;j++) {
        TC_STRUCT t={.id=100+j,.cycle_time=.001,.target=.04+.003*j,.maxvel=2.,
            .reqvel=1.,.target_vel=1.,.maxaccel=125.+k,.motion_type=TC_LINEAR,
            .canon_motion_type=2,.indexer_jnum=mode==4 ? 3 : -1,.atspeed=j==0,
            .synchronized=position ? TC_SYNC_POSITION : mode==12 ? TC_SYNC_VELOCITY : 0,
            .uu_per_rev=1.,.term_cond=TC_TERM_COND_EXACT,.tolerance=.0008,
            .acc_ratio_tan=.6,.finalized=1,.active_depth=3-j};
        if(mode==5 && j+1<count) {
            t.term_cond=TC_TERM_COND_TANGENT;
            t.finalvel=.8;
        }
        if(overlap && j==0) t.term_cond=TC_TERM_COND_PARABOLIC;
        t.blend_prev=overlap && j==1;
        t.syncdio.anychanged=1;
        t.syncdio.dio_mask=(1u<<1)|(1u<<3)|(1u<<4)|(1u<<7);
        t.syncdio.dios[1]=1; t.syncdio.dios[4]=-1; t.syncdio.dios[7]=1;
        t.syncdio.aio_mask=(1u<<2)|(1u<<5);
        t.syncdio.aios[2]=j-1.25;
        if(mode==13) {
            t.motion_type=TC_RIGIDTAP;
            t.target=10.04;
            t.coords.rigidtap=(PmRigidTap){.reversal_target=.04,.reversal_scale=1.5,
                .xyz={.uVec={0.,0.,-1.},.tmag=t.target}};
            r.spindle.speed=600.;
            assert(tcqPut(&tp.queue,&t)==0);
            continue;
        }
        PmCartLine abc={.uVec={0.,1.,0.},.tmag=.012};
        PmCartLine uvw={.uVec={0.,0.,-1.},.tmag=.004};
        if(overlap && j<2 && ((mode-6)&(1<<j))) {
            double angle=1.5707963267948966,radius=t.target/angle;
            t.motion_type=TC_CIRCULAR;
            t.coords.circle.xyz=(PmCircle){.normal={0.,0.,1.},.rTan={radius,0.,0.},
                .rPerp={0.,radius,0.},.radius=radius,.angle=angle};
            t.coords.circle.abc=abc; t.coords.circle.uvw=uvw;
            assert(findSpiralArcLengthFit(&t.coords.circle.xyz,&t.coords.circle.fit)==0);
        } else {
            t.coords.line.xyz=(PmCartLine){.tmag=t.target,
                .uVec={overlap && j==1 ? 0.:1.,overlap && j==1 ? 1.:0.,0.}};
            t.coords.line.abc=abc; t.coords.line.uvw=uvw;
        }
        assert(tcqPut(&tp.queue,&t)==0);
    }
    writes=0;
    tp.reverse_run=mode==10;
    int lock_tick=-1,previous_writes=0;
    r.spindle_count=k/14<2 ? 2 : EMCMOT_MAX_SPINDLES;
    int direction=1,delay=0;
    for(int i=0;i<1000;i++) {
        for(int j=0;j<r.spindle_count;j++) r.at_speed[j]=j!=r.spindle_count-1 || i>=3;
        if(i>=6) r.index_enable=0;
        if(mode==13) {
            if(i>=6) r.spindle.feedback+=direction*.001;
            if(direction*r.spindle.speed<0. && ++delay==3) {
                direction=-direction;
                delay=0;
            }
        } else r.spindle.feedback=(i-5)*.001;
        r.unlocked=i>=5 && (lock_tick<0 || i<lock_tick+3);
        if((mode==2 && i==4) || (mode==3 && i==22)) tp.aborting=1;
        tp.pausing=mode==11 && i>=20 && i<37;
        TC_STRUCT *t=tcqItem(&tp.queue,0), *next=tcqItem(&tp.queue,1);
        int rc=runtime_tick(&tp,&r);
        if(r.unlock_request==0 && lock_tick<0) lock_tick=i;
        if(!t) {
            assert(rc==TP_ERR_WAITING && tp.done && !r.synced);
            assert(writes==(mode==2?0:mode==3?3:count*3));
            if(mode==4) assert(lock_tick>=0 && i==lock_tick+4);
            if(mode==13) assert(r.spindle.speed==600. && fabs(tp.currentPos.tran.z)<1e-12);
        } else if(mode==10) {
            assert(rc==TP_ERR_REVERSE_EMPTY && !writes);
        } else if(rc==TP_ERR_WAITING) {
            assert(!writes && t->progress==0.);
            if(i<3) assert(tp.spindle.waiting_for_atspeed==t->id);
            else if(position) assert(tp.spindle.waiting_for_index==t->id && r.index_enable);
        } else if(rc==TP_ERR_STOPPED) {
            assert((mode==2 || mode==3) && tcqLen(&tp.queue)==0);
        } else {
            assert(rc==TP_ERR_OK && isfinite(r.velocity));
            if(position) assert(i>=6 && (r.synced || (mode==13 && !t->synchronized)));
            if(overlap && next && previous_writes==3 && writes==6)
                assert(next->currentvel>=t->currentvel && tp.execId==next->id);
        }
        previous_writes=writes;
        printf("C %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d",k,i,rc,tcqLen(&tp.queue),
            tp.execId,tp.motionType,tp.activeDepth,tp.done,tp.spindle.waiting_for_atspeed,
            tp.spindle.waiting_for_index,r.index_enable,r.synced,r.unlock_request,writes,t?t->active:0);
        bits(r.velocity); bits(r.requested); bits(r.remaining); bits(tp.spindle.offset);
        bits(tp.spindle.revs); bits(r.spindle.speed); pose(tp.currentPos); pose(r.dtg); putchar('\n');
        if(!t || mode==10) return;
    }
    assert(0 && "runtime did not drain");
}

static void fillet_trace(int k) {
    double turn=.12+(k%90)*.031, tilt=(k/90)*.53;
    double radius=.05+.003*(k%11), theta=(3.141592653589793-turn)*.5;
    double trim=radius/tan(theta);
    PmCartesian corner={3.,-1.,.5};
    PmCartLine a={.start={-1.,-1.,.5},.end=corner,.uVec={1.,0.,0.},.tmag=4.};
    PmCartLine b={.start=corner,.uVec={cos(turn),sin(turn)*cos(tilt),sin(turn)*sin(tilt)},.tmag=4.};
    SphericalArc arc={0};
    assert(planner_fillet(&a,&b,radius,trim,theta,k%2,&arc)==0);
    PmCartesian u,v;
    double len;
    assert(arcLength(&arc,&len)==0);
    assert(arcTangent(&arc,&u,0)==0 && arcTangent(&arc,&v,1)==0);
    assert(fabs(arc.radius-radius)<1e-12 && fabs(arc.angle-turn)<1e-12);
    assert(fabs(u.x-1.)<1e-11 && fabs(v.x-b.uVec.x)<1e-11 &&
           fabs(v.y-b.uVec.y)<1e-11 && fabs(v.z-b.uVec.z)<1e-11);
    printf("F %d",k); point(arc.start); point(arc.center); point(arc.end);
    point(arc.binormal); point(u); point(v); bits(len); bits(arc.spiral);
    if (arc.line_length > 0.) {
        PmCartesian lead;
        double d = arc.line_length * .5;
        assert(arcPoint(&arc,d,&lead)==0);
        assert(fabs(lead.x-(arc.start.x-d))<1e-12 &&
               lead.y==arc.start.y && lead.z==arc.start.z);
        point(lead);
    }
    for(int j=0;j<=10;j++) {
        PmCartesian p;
        double d=arc.line_length+(len-arc.line_length)*j/10.;
        assert(arcPoint(&arc,d,&p)==0);
        assert(isfinite(p.x) && isfinite(p.y) && isfinite(p.z));
        point(p);
    }
    putchar('\n');
    if(k%45!=0) return;
    for(int hz=k==0?0:10; hz<=10; hz+=10) {
        TP_STRUCT tp={.cycleTime=.001,.vLimit=15.};
        Runtime r={.feed={.scale=1.,.maximum=1.5},.frequency=hz,.digital=digital,.analog=analog};
        tp.spindle.waiting_for_index=tp.spindle.waiting_for_atspeed=INT_MIN;
        tp.currentPos.tran=a.start;
        assert(tcqCreate(&tp.queue,64,storage)==0);
        TC_STRUCT t={.cycle_time=.001,.maxvel=12.,.reqvel=10.,.target_vel=10.,
            .maxaccel=200.,.canon_motion_type=2,.indexer_jnum=-1,.finalized=1,
            .term_cond=TC_TERM_COND_TANGENT,.acc_ratio_tan=.5,.finalvel=2.};
        if(!arc.line_length) {
            t.id=1; t.motion_type=TC_LINEAR;
            t.coords.line.xyz=a;
            t.coords.line.xyz.end=arc.start;
            t.target=t.coords.line.xyz.tmag=a.tmag-trim;
            assert(tcqPut(&tp.queue,&t)==0);
        }
        t.id=2; t.motion_type=TC_SPHERICAL;
        t.target=len;
        t.coords.arc=(Arc9){.xyz=arc};
        assert(tcqPut(&tp.queue,&t)==0);
        t.id=3; t.motion_type=TC_LINEAR;
        t.term_cond=TC_TERM_COND_EXACT; t.finalvel=0.;
        t.coords.line=(PmLine9){.xyz=b};
        t.coords.line.xyz.start=arc.end;
        t.target=t.coords.line.xyz.tmag=b.tmag-trim;
        assert(tcqPut(&tp.queue,&t)==0);
        int ticks=0;
        while(tcqLen(&tp.queue)) {
            int rc=runtime_tick(&tp,&r);
            if(++ticks>=10000 || rc!=TP_ERR_OK) {
                TC_STRUCT *cur=tcqItem(&tp.queue,0);
                fprintf(stderr,"fillet %d tick %d rc %d segment %d progress %.17g / %.17g speed %.17g\n",
                    k,ticks,rc,cur->id,cur->progress,cur->target,cur->currentvel);
                exit(1);
            }
            printf("J %d %d %d %d",k,hz,ticks,tp.execId);
            point(tp.currentPos.tran); bits(r.velocity); putchar('\n');
        }
        PmCartesian end=tp.currentPos.tran;
        assert(fabs(end.x-(corner.x+4.*b.uVec.x))<1e-10);
        assert(fabs(end.y-(corner.y+4.*b.uVec.y))<1e-10);
        assert(fabs(end.z-(corner.z+4.*b.uVec.z))<1e-10);
    }
}

static void reverse_trace(int k) {
    TP_STRUCT tp={.cycleTime=.001,.vLimit=2.};
    Runtime r={.feed={.scale=1.,.maximum=1.5},.digital=digital,.analog=analog};
    tp.spindle.waiting_for_index=tp.spindle.waiting_for_atspeed=INT_MIN;
    assert(tcqCreate(&tp.queue,64,storage)==0);
    assert(runtime_direction(&tp,&r,7)==TP_ERR_FAIL);
    tp.spindle.waiting_for_index=99;
    assert(runtime_direction(&tp,&r,1)==TP_ERR_FAIL);
    tp.spindle.waiting_for_index=INT_MIN;
    tp.spindle.waiting_for_atspeed=99;
    assert(runtime_direction(&tp,&r,1)==TP_ERR_FAIL);
    tp.spindle.waiting_for_atspeed=INT_MIN;
    double length=.03+.002*k;
    for(int j=0;j<5;j++){
        TC_STRUCT t={.id=j+1,.cycle_time=.001,.target=length,.maxvel=1.,
            .reqvel=1.,.target_vel=1.,.maxaccel=150.,.motion_type=TC_LINEAR,
            .canon_motion_type=2,.indexer_jnum=-1,.term_cond=TC_TERM_COND_EXACT,.finalized=1};
        t.coords.line.xyz=(PmCartLine){.start={length*j,0.,0.},.uVec={1.,0.,0.},.tmag=length};
        assert(tcqPut(&tp.queue,&t)==0);
    }
    int phase=0;
    for(int i=0;i<3000;i++){
        TC_STRUCT *t=tcqItem(&tp.queue,0);
        if(!t) {
            assert(phase==4 && fabs(tp.currentPos.tran.x-5.*length)<1e-12);
            return;
        }
        if(phase==0 && t->id==4 && t->progress>length*.4) {
            assert(runtime_direction(&tp,&r,1)==TP_ERR_FAIL);
            tp.pausing=1; phase=1;
        } else if(phase==1 && r.velocity==0.) {
            assert(runtime_direction(&tp,&r,1)==0);
            tp.pausing=0; phase=2;
        } else if(phase==2 && t->id==1 && t->progress<length*.6) {
            assert(runtime_direction(&tp,&r,0)==TP_ERR_FAIL);
            tp.pausing=1; phase=3;
        } else if(phase==3 && r.velocity==0.) {
            assert(runtime_direction(&tp,&r,0)==0);
            tp.pausing=0; phase=4;
        }
        double prev=tp.currentPos.tran.x;
        assert(runtime_tick(&tp,&r)==TP_ERR_OK);
        double x=tp.currentPos.tran.x;
        assert(tp.reverse_run ? x<=prev : x>=prev);
        assert(fabs(x-((t->id-1)*length+t->progress))<1e-12);
        printf("V %d %d %d %d %d %d",k,i,phase,tp.execId,tp.queue._len,tp.queue._rlen);
        bits(x); bits(r.velocity); bits(t->progress); putchar('\n');
    }
    assert(0 && "direction change stalled");
}

static void trim_trace(int kind) {
    int accepted=0;
    for(int k=0;k<2400;k++) {
        double turn=.18+(k%75)*.033, tilt=(k/75)*.27;
        double c=cos(turn),s=sin(turn),y=cos(tilt),z=sin(tilt);
        double r1=1.+(k%11)*.2,r2=2.+(k%13)*.15;
        BlendParameters p={.R_plan=.01+.002*(k%17),.convex1=k%2,.convex2=(k/2)%2,
                           .tolerance=k%5==0 ? 1e-6 : .45};
        double a=p.convex1?r1:-r1,b=p.convex2?r2:-r2;
        BlendGeom3 g={.P={1.,-2.,3.},.u1={1.,0.,0.},.u2={c,s*y,s*z},
            .normal={c-1.,s*y,s*z},.binormal={0.,-z,y},.radius1=r1,.radius2=r2,
            .center1={1.,-2.+a*y,3.+a*z},.center2={1.-s*b,-2.+c*y*b,3.+c*z*b}};
        BlendPoints3 out={0},in={0};
        PmCartLine line={0};
        PmCircle first={0},second={0};
        int rc=kind==0?blendLineArcPostProcess(&out,&in,&p,&g,&line,&second):
               kind==1?blendArcLinePostProcess(&out,&in,&p,&g,&first,&line):
                       blendArcArcPostProcess(&out,&in,&p,&g,&first,&second);
        printf("H %d %d %d",kind,k,rc);
        if(!rc) {
            accepted++;
            assert(isfinite(out.trim1) && isfinite(out.trim2));
            assert(out.trim1>=0. && out.trim2>=0.);
            point(out.arc_center); bits(out.trim1); bits(out.trim2);
        }
        putchar('\n');
    }
    assert(accepted>0 && accepted<2400);
}

static void resize_trace(void) {
    for(int k=0;k<2048;k++) {
        int keep=k%2;
        double len=k%17==0 ? 0. : .1+.003*(k%300);
        PmCartLine l={.start={1.,2.,3.},.end={1.,3.2,4.6},.uVec={0.,.6,.8},
                      .tmag=2.,.tmag_zero=k%23==0};
        PmCircle c={.center={2.,-1.,.5},.normal={0.,0.,1.},.rTan={3.,0.,0.},
            .rPerp={0.,3.,0.},.rHelix={0.,0.,k%19==0?.1:0.},.radius=3.,
            .angle=1.8,.spiral=(k%9-4)*.07};
        int line=pmCartLineStretch(&l,len,keep);
        int circle=pmCircleStretch(&c,len,keep);
        assert((line!=0)==(k%17==0 || k%23==0));
        assert((circle!=0)==(k%17==0 || k%19==0));
        printf("Z %d %d %d",k,line,circle);
        point(l.start);point(l.end);bits(l.tmag);
        point(c.rTan);point(c.rPerp);bits(c.radius);bits(c.angle);bits(c.spiral);
        putchar('\n');
    }
}

void path_trace(void) {
    resize_trace();
    for(int kind=0;kind<3;kind++) trim_trace(kind);
    lookahead();
    geometry();
    for(int k=0;k<80;k++) continuous(k);
    for(int k=0;k<72;k++) parabolic(k);
    for(int k=0;k<60;k++) spindle_trace(k);
    for(int k=0;k<24;k++) tap_trace(k);
    for(int k=0;k<56;k++) execute_path(k);
    for(int k=0;k<540;k++) fillet_trace(k);
    for(int k=0;k<16;k++) reverse_trace(k);
}
