// SPDX-License-Identifier: GPL-2.0-only
#ifndef EMC_MOTION_JOINT_IO_H
#define EMC_MOTION_JOINT_IO_H

#include <stddef.h>
#include "motion.h"

typedef struct {
    size_t motor_feedback, feedback, position, velocity, flags, motor_offset;
    size_t error, error_peak, error_limit, minimum_error, maximum_error;
    size_t velocity_limit, acceleration_limit, backlash, correction, filtered, filter_velocity;
} RustJointIoFields;

static const RustJointIoFields rust_joint_io = {
    .motor_feedback = offsetof(emcmot_joint_t, motor_pos_fb),
    .feedback = offsetof(emcmot_joint_t, pos_fb),
    .position = offsetof(emcmot_joint_t, pos_cmd),
    .velocity = offsetof(emcmot_joint_t, vel_cmd),
    .flags = offsetof(emcmot_joint_t, flag),
    .motor_offset = offsetof(emcmot_joint_t, motor_offset),
    .error = offsetof(emcmot_joint_t, ferror),
    .error_peak = offsetof(emcmot_joint_t, ferror_high_mark),
    .error_limit = offsetof(emcmot_joint_t, ferror_limit),
    .minimum_error = offsetof(emcmot_joint_t, min_ferror),
    .maximum_error = offsetof(emcmot_joint_t, max_ferror),
    .velocity_limit = offsetof(emcmot_joint_t, vel_limit),
    .acceleration_limit = offsetof(emcmot_joint_t, acc_limit),
    .backlash = offsetof(emcmot_joint_t, backlash),
    .correction = offsetof(emcmot_joint_t, backlash_corr),
    .filtered = offsetof(emcmot_joint_t, backlash_filt),
    .filter_velocity = offsetof(emcmot_joint_t, backlash_vel),
};

_Static_assert(sizeof(EMCMOT_JOINT_FLAG) == 2 && EMCMOT_JOINT_FERROR_BIT == 0x0040,
        "Rust following-error flag layout");
_Static_assert(sizeof(emcmot_comp_entry_t) == 24 && offsetof(emcmot_comp_entry_t, rev_slope) == 20
        && EMCMOT_COMP_SIZE == 256 && offsetof(emcmot_comp_t, array) ==
        offsetof(emcmot_comp_t, entry) + sizeof(emcmot_comp_entry_t *),
        "Rust screw-compensation table layout");

extern void motion_joint_feedback(emcmot_joint_t *, double, int, int, const RustJointIoFields *);
extern void motion_joint_compensate(emcmot_joint_t *, emcmot_comp_t *, double, double,
        const RustJointIoFields *);

#endif
