// SPDX-License-Identifier: GPL-2.0-only
// Feed the same recorded pin transitions to the public homing API in both builds.
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include "rtapi.h"
#include "hal.h"
#include "motion.h"
#include "homing.h"

static hal_bit_t bits[8];
static hal_s32_t states[2];
static int errors, unlocked[2];
static emcmot_joint_t js[2];
void *hal_malloc(long n) { return calloc(1,n); }
int hal_pin_bit_newf(hal_pin_dir_t d,hal_bit_t **p,int id,const char *fmt,...) {
    static int n;
    assert(n<8);
    *p=&bits[n++];
    return 0;
}
int hal_pin_s32_newf(hal_pin_dir_t d,hal_s32_t **p,int id,const char *fmt,...) {
    static int n;
    assert(n<2);
    *p=&states[n++];
    return 0;
}
void rtapi_print_msg(msg_level_t level,const char *fmt,...) {
    if (level==RTAPI_MSG_ERR) ++errors;
}
static void unlock(int i,int v) { unlocked[i]=v; }
static int feedback(int i) { return unlocked[i]; }

int main(int argc,char **argv) {
    assert(argc==2);
    int test=atoi(argv[1]);
    int n=test==8 || test==9 ? 2 : 1;
    homeMotFunctions(unlock,feedback);
    assert(!homing_init(1,.001,n,0,js));
    for (int i=0;i<n;i++) {
        emcmot_joint_t *j=&js[i];
        j->flag=EMCMOT_JOINT_ACTIVE_BIT|EMCMOT_JOINT_INPOS_BIT;
        j->min_pos_limit=-12; j->max_pos_limit=18; j->vel_limit=3;
        j->pos_cmd=1; j->pos_fb=.5; j->motor_pos_fb=2; j->backlash_filt=.125;
        int flags=0;
        double search=4, latch=1;
        if (test==0 || test==1 || test==7 || test==9) search=latch=0;
        if (test==1) flags=HOME_ABSOLUTE_ENCODER|HOME_NO_FINAL_MOVE;
        if (test==2) latch=-1;
        if (test==3) flags=HOME_USE_INDEX;
        if (test==4) {search=0; flags=HOME_USE_INDEX|HOME_INDEX_NO_ENCODER_RESET;}
        if (test==7) flags=HOME_UNLOCK_FIRST;
        if (test==10) flags=HOME_IS_SHARED;
        if (test==11) flags=HOME_IGNORE_LIMITS;
        if (test==12) latch=0;
        set_joint_homing_params(i,1.25,3,2,search,latch,flags,test==8?-1:i,true);
        bits[4*i]=test==10 || test==13;
    }
    do_home_joint(test==9?-1:0);
    for (int t=0;t<620;t++) {
        for (int i=0;i<n;i++) {
            emcmot_joint_t *j=&js[i];
            int phase=states[i];
            j->free_tp.active=j->free_tp.enable && phase!=21 && test!=14;
            if (phase==5 || phase==10 || phase==14) bits[4*i]=0;
            if ((phase==7 && t>=110+i*5) || phase==12) bits[4*i]=1;
            if (phase==18) bits[4*i+3]=0;
            if (phase==7 && (test==5 || test==11)) j->on_pos_limit=1;
            if (test==6 && t==102) do_cancel_homing(i);
        }
        read_homing_in_pins(n);
        int done=do_homing();
        write_homing_out_pins(n);
        for (int i=0;i<n;i++) {
            emcmot_joint_t *j=&js[i];
            printf("%d %d %d %d %d %d %d %d %d %d %d %a %a %a %a %a %a\n",
                t,i,states[i],done,get_homing_is_active(),get_homing(i),get_homed(i),
                get_index_enable(i),unlocked[i],errors,j->free_tp.enable,
                j->pos_cmd,j->pos_fb,j->motor_offset,j->free_tp.curr_pos,j->free_tp.pos_cmd,j->free_tp.max_vel);
        }
    }
    if (test!=5 && test!=6 && test!=10 && test!=12 && test!=14) assert(get_allhomed());
    else assert(!get_allhomed());
    return 0;
}
