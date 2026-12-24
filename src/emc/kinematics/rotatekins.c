/********************************************************************
* Description: rotatekins.c
*   Simple example kinematics for a rotary table in software
*
*   Derived from a work by Fred Proctor & Will Shackleford
*
* Author: Chris Radek
* License: GPL Version 2
* System: Linux
*    
* Copyright (c) 2006 All rights reserved.
*
********************************************************************/

#include "kinematics.h"		/* these decls */

// Keep the LinuxCNC ABI in C; the XY rotation is computed in Rust.
typedef void rotate_transform(double axes[9]);
extern rotate_transform rust_rotate_forward, rust_rotate_inverse;

int kinematicsForward(const double *joints,
		      EmcPose * pos,
		      const KINEMATICS_FORWARD_FLAGS * fflags,
		      KINEMATICS_INVERSE_FLAGS * iflags)
{
    double axes[9] = {
        joints[0], joints[1], joints[2], joints[3], joints[4],
        joints[5], joints[6], joints[7], joints[8]
    };
    rust_rotate_forward(axes);
    pos->tran.x = axes[0];
    pos->tran.y = axes[1];
    pos->tran.z = axes[2];
    pos->a = axes[3];
    pos->b = axes[4];
    pos->c = axes[5];
    pos->u = axes[6];
    pos->v = axes[7];
    pos->w = axes[8];

    return 0;
}

int kinematicsInverse(const EmcPose * pos,
		      double *joints,
		      const KINEMATICS_INVERSE_FLAGS * iflags,
		      KINEMATICS_FORWARD_FLAGS * fflags)
{
    double axes[9] = {
        pos->tran.x, pos->tran.y, pos->tran.z,
        pos->a, pos->b, pos->c, pos->u, pos->v, pos->w
    };
    rust_rotate_inverse(axes);
    joints[0] = axes[0];
    joints[1] = axes[1];
    joints[2] = axes[2];
    joints[3] = axes[3];
    joints[4] = axes[4];
    joints[5] = axes[5];
    joints[6] = axes[6];
    joints[7] = axes[7];
    joints[8] = axes[8];

    return 0;
}

/* implemented for these kinematics as giving joints preference */
int kinematicsHome(EmcPose * world,
		   double *joint,
		   KINEMATICS_FORWARD_FLAGS * fflags,
		   KINEMATICS_INVERSE_FLAGS * iflags)
{
    *fflags = 0;
    *iflags = 0;

    return kinematicsForward(joint, world, fflags, iflags);
}

KINEMATICS_TYPE kinematicsType()
{
    return KINEMATICS_BOTH;
}

#include "rtapi.h"		/* RTAPI realtime OS API */
#include "rtapi_app.h"		/* RTAPI realtime module decls */
#include "hal.h"

KINS_NOT_SWITCHABLE
EXPORT_SYMBOL(kinematicsType);
EXPORT_SYMBOL(kinematicsForward);
EXPORT_SYMBOL(kinematicsInverse);
MODULE_LICENSE("GPL");

int comp_id;
int rtapi_app_main(void) {
    comp_id = hal_init("rotatekins");
    if(comp_id > 0) {
	hal_ready(comp_id);
	return 0;
    }
    return comp_id;
}

void rtapi_app_exit(void) { hal_exit(comp_id); }
