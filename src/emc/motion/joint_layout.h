// SPDX-License-Identifier: GPL-2.0-only
#ifndef EMCMOT_JOINT_LAYOUT_H
#define EMCMOT_JOINT_LAYOUT_H
#include <stddef.h>
typedef struct {
    size_t width, acceleration_limit, free_planner, cubic, position, coarse_position;
    size_t velocity, acceleration, feedback, flags, keyboard_jog, wheel_jog, minimum, maximum;
    size_t wheel_count, velocity_limit, minimum_jog, maximum_jog;
} RustJointFields;

_Static_assert(sizeof(EMCMOT_JOINT_FLAG) == 2 && EMCMOT_JOINT_INPOS_BIT == 0x0004,
        "Rust joint status flag layout");

static const RustJointFields rust_joint = {
    .width = sizeof(emcmot_joint_t),
    .acceleration_limit = offsetof(emcmot_joint_t, acc_limit),
    .free_planner = offsetof(emcmot_joint_t, free_tp),
    .cubic = offsetof(emcmot_joint_t, cubic),
    .position = offsetof(emcmot_joint_t, pos_cmd),
    .coarse_position = offsetof(emcmot_joint_t, coarse_pos),
    .velocity = offsetof(emcmot_joint_t, vel_cmd),
    .acceleration = offsetof(emcmot_joint_t, acc_cmd),
    .feedback = offsetof(emcmot_joint_t, pos_fb),
    .flags = offsetof(emcmot_joint_t, flag),
    .keyboard_jog = offsetof(emcmot_joint_t, kb_jjog_active),
    .wheel_jog = offsetof(emcmot_joint_t, wheel_jjog_active),
    .minimum = offsetof(emcmot_joint_t, min_pos_limit),
    .maximum = offsetof(emcmot_joint_t, max_pos_limit),
    .wheel_count = offsetof(emcmot_joint_t, old_jjog_counts),
    .velocity_limit = offsetof(emcmot_joint_t, vel_limit),
    .minimum_jog = offsetof(emcmot_joint_t, min_jog_limit),
    .maximum_jog = offsetof(emcmot_joint_t, max_jog_limit),
};

extern void motion_stop_joints(emcmot_joint_t *,size_t,const RustJointFields *,bool,bool);
extern bool motion_jog_active(const emcmot_joint_t *,size_t,const RustJointFields *);
extern bool motion_start_teleop(emcmot_joint_t *,size_t,const RustJointFields *,bool,bool,int *,int *);
extern int motion_interpolation(emcmot_joint_t *,size_t,const RustJointFields *,double,double,bool);
#endif
