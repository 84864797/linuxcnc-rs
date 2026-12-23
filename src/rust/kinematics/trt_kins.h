/* SPDX-License-Identifier: GPL-2.0-only */
/* Private HAL/ABI adapter for the Rust XYZAC/XYZBC kernels. */
#ifndef TRT_KINS_H
#define TRT_KINS_H

#include "kinematics.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    int32_t mapping[16];
    int32_t max_joints;
    int32_t initialized;
    const double *rot;      /* x, y, z in the HAL pin order */
    const double *offset;   /* x, y, z */
    const double *tool;     /* Z tool offset */
} trt_module;

void linuxcnc_rs_trt_abi(void);
int linuxcnc_rs_trt_map(const char *coordinates, int32_t max_joints,
                       bool allow_duplicates, int32_t *mapping);
int linuxcnc_rs_trt_layout(size_t module, size_t mapping, size_t max_joints,
                          size_t pins, size_t pose, size_t length,
                          size_t pose_length, size_t flags_length);

int xyzacKinematicsForward(const double *, EmcPose *,
                          const KINEMATICS_FORWARD_FLAGS *, KINEMATICS_INVERSE_FLAGS *);
int xyzacKinematicsInverse(const EmcPose *, double *,
                          const KINEMATICS_INVERSE_FLAGS *, KINEMATICS_FORWARD_FLAGS *);
int xyzbcKinematicsForward(const double *, EmcPose *,
                          const KINEMATICS_FORWARD_FLAGS *, KINEMATICS_INVERSE_FLAGS *);
int xyzbcKinematicsInverse(const EmcPose *, double *,
                          const KINEMATICS_INVERSE_FLAGS *, KINEMATICS_FORWARD_FLAGS *);
#endif
