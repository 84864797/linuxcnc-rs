// SPDX-License-Identifier: GPL-2.0-only
// Direct offline test of the kins_util.c C wrappers around the Rust mapping
// (no HAL, no plugin loading). One case runs per process so the module-level
// static map starts empty. Build links kins_util.o and kinematics_rust.o.
#include "motion.h"
#include "hal.h"
#include "kinematics.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

void rtapi_print(const char *fmt, ...) {}
void rtapi_print_msg(msg_level_t level, const char *fmt, ...) {}
KINEMATICS_TYPE kinematicsType(void) { return KINEMATICS_BOTH; }

static int failures;
#define CHECK(cond) do { if (!(cond)) { \
    fprintf(stderr, "%s:%d: %s failed: %s\n", __FILE__, __LINE__, argv[1], #cond); \
    failures++; } } while (0)

static void fill_joints(double joints[EMCMOT_MAX_JOINTS], double base)
{
    for (int j = 0; j < EMCMOT_MAX_JOINTS; ++j) joints[j] = base + j;
}

static void fill_pose(EmcPose *pose, double base)
{
    double *f = (double *)pose;
    for (int i = 0; i < 9; ++i) f[i] = base + i;
}

int main(int argc, char **argv)
{
    if (argc != 2) { fprintf(stderr, "usage: %s <case>\n", argv[0]); return 2; }

    if (!strcmp(argv[1], "uninit")) {
        // No map_coordinates_to_jnumbers yet: both transforms fail without
        // touching caller buffers.
        EmcPose pose;
        double joints[EMCMOT_MAX_JOINTS];
        double before[EMCMOT_MAX_JOINTS];
        fill_pose(&pose, 100);
        double pose_before[9];
        memcpy(pose_before, &pose, sizeof pose_before);
        fill_joints(joints, -50);
        memcpy(before, joints, sizeof before);
        CHECK(mapped_joints_to_position(16, joints, &pose) == -1);
        CHECK(!memcmp(pose_before, &pose, sizeof pose_before));
        CHECK(position_to_mapped_joints(16, &pose, joints) == -1);
        CHECK(!memcmp(before, joints, sizeof before));
        // A null pointer is refused as well.
        CHECK(mapped_joints_to_position(16, NULL, &pose) == -1);
        CHECK(position_to_mapped_joints(16, NULL, joints) == -1);
        CHECK(mapped_joints_to_position(16, joints, NULL) == -1);
        CHECK(position_to_mapped_joints(16, &pose, NULL) == -1);
    } else if (!strcmp(argv[1], "basic")) {
        int axes[EMCMOT_MAX_JOINTS];
        for (int i = 0; i < EMCMOT_MAX_JOINTS; ++i) axes[i] = 12345;
        CHECK(map_coordinates_to_jnumbers("XYYZ", 16, 1, axes) == 0);
        int expect[EMCMOT_MAX_JOINTS] = {0, 1, 1, 2, -1, -1, -1, -1,
                                         -1, -1, -1, -1, -1, -1, -1, -1};
        CHECK(!memcmp(axes, expect, sizeof expect));
        double joints[EMCMOT_MAX_JOINTS];
        fill_joints(joints, 10);
        EmcPose pose;
        fill_pose(&pose, 1000);
        CHECK(mapped_joints_to_position(16, joints, &pose) == 0);
        double *p = (double *)&pose;
        // X = joint 0, Y = joint 1 (the first Y), Z = joint 3; other fields keep
        // the caller's sentinel values.
        CHECK(p[0] == 10 && p[1] == 11 && p[2] == 13);
        CHECK(p[3] == 1003 && p[4] == 1004 && p[5] == 1005);
        CHECK(p[6] == 1006 && p[7] == 1007 && p[8] == 1008);
        double in[9] = {1, 2, 3, 4, 5, 6, 7, 8, 9};
        double out[EMCMOT_MAX_JOINTS];
        double expect_out[EMCMOT_MAX_JOINTS];
        for (int j = 0; j < EMCMOT_MAX_JOINTS; ++j) {
            out[j] = -999.0 - j;
            expect_out[j] = -999.0 - j;
        }
        expect_out[0] = 1;
        expect_out[1] = 2;
        expect_out[2] = 2;
        expect_out[3] = 3;
        CHECK(position_to_mapped_joints(16, (const EmcPose *)in, out) == 0);
        CHECK(!memcmp(out, expect_out, sizeof expect_out));
        // max_joints limits how many joints are written.
        for (int j = 0; j < EMCMOT_MAX_JOINTS; ++j) out[j] = -999.0 - j;
        CHECK(position_to_mapped_joints(2, (const EmcPose *)in, out) == 0);
        CHECK(out[0] == 1 && out[1] == 2 && out[2] == -1001);
    } else if (!strcmp(argv[1], "reinit")) {
        int axes[EMCMOT_MAX_JOINTS];
        CHECK(map_coordinates_to_jnumbers("XYZ", 16, 1, axes) == 0);
        CHECK(map_coordinates_to_jnumbers("XYZ", 16, 1, axes) == 0);
        CHECK(map_coordinates_to_jnumbers("xyz", 16, 1, axes) == 0);
        // A different mapping is refused and the original keeps working.
        CHECK(map_coordinates_to_jnumbers("XZY", 16, 1, axes) == -1);
        double joints[EMCMOT_MAX_JOINTS];
        fill_joints(joints, 200);
        EmcPose pose;
        fill_pose(&pose, 500);
        CHECK(mapped_joints_to_position(16, joints, &pose) == 0);
        double *p = (double *)&pose;
        CHECK(p[0] == 200 && p[1] == 201 && p[2] == 202);
        CHECK(p[3] == 503 && p[8] == 508);
    } else if (!strcmp(argv[1], "error-state")) {
        // The C order stores the coordinates string before the per-letter
        // checks: after a bad character the same string can be retried, a
        // different one is refused as altered, and the map stays unusable.
        int axes[EMCMOT_MAX_JOINTS];
        CHECK(map_coordinates_to_jnumbers("XYZ?", 16, 1, axes) == -1);
        CHECK(map_coordinates_to_jnumbers("XYZ", 16, 1, axes) == -1);
        CHECK(map_coordinates_to_jnumbers("XYZ?", 16, 1, axes) == -1);
        EmcPose pose;
        double joints[EMCMOT_MAX_JOINTS];
        fill_pose(&pose, 1);
        fill_joints(joints, 2);
        CHECK(mapped_joints_to_position(16, joints, &pose) == -1);
        CHECK(position_to_mapped_joints(16, &pose, joints) == -1);
    } else if (!strncmp(argv[1], "err-", 4)) {
        // Each error case starts with an empty map in its own process: the
        // first failed parse stores the coordinates string, so a second,
        // different string would only report "altered".
        int axes[EMCMOT_MAX_JOINTS];
        if (!strcmp(argv[1], "err-bad-char")) {
            CHECK(map_coordinates_to_jnumbers("XYZQ", 16, 1, axes) == -1);
        } else if (!strcmp(argv[1], "err-trailing-space")) {
            CHECK(map_coordinates_to_jnumbers("X Y ", 16, 1, axes) == -1);
        } else if (!strcmp(argv[1], "err-spaces")) {
            CHECK(map_coordinates_to_jnumbers("   ", 16, 1, axes) == -1);
        } else if (!strcmp(argv[1], "err-empty")) {
            CHECK(map_coordinates_to_jnumbers("", 16, 1, axes) == -1);
        } else if (!strcmp(argv[1], "err-too-long")) {
            char too_long[34];
            memset(too_long, 'X', 33);
            too_long[33] = 0;
            CHECK(map_coordinates_to_jnumbers(too_long, 16, 1, axes) == -1);
        } else if (!strcmp(argv[1], "err-max-zero")) {
            CHECK(map_coordinates_to_jnumbers("XYZ", 0, 1, axes) == -1);
        } else if (!strcmp(argv[1], "err-max-high")) {
            CHECK(map_coordinates_to_jnumbers("XYZ", 17, 1, axes) == -1);
        } else if (!strcmp(argv[1], "err-max-negative")) {
            CHECK(map_coordinates_to_jnumbers("XYZ", -1, 1, axes) == -1);
        } else if (!strcmp(argv[1], "err-too-many")) {
            CHECK(map_coordinates_to_jnumbers("XYZ", 2, 1, axes) == -1);
        } else if (!strcmp(argv[1], "err-overflow")) {
            // 17 letters with max_joints=16 sits at the historical boundary.
            // The C baseline wrote axis_idx_for_jno[16] before rejecting; the
            // Rust path rejects without writing past the array.
            int guarded[EMCMOT_MAX_JOINTS + 4];
            for (int i = 0; i < EMCMOT_MAX_JOINTS + 4; ++i) guarded[i] = 0x5a5a;
            CHECK(map_coordinates_to_jnumbers("XYZABCUVWXYZABCUV", 16, 1, guarded) == -1);
            for (int i = EMCMOT_MAX_JOINTS; i < EMCMOT_MAX_JOINTS + 4; ++i)
                CHECK(guarded[i] == 0x5a5a);
        } else if (!strcmp(argv[1], "err-null")) {
            CHECK(map_coordinates_to_jnumbers(NULL, 16, 1, axes) == -1);
        } else {
            fprintf(stderr, "unknown case %s\n", argv[1]);
            return 2;
        }
        // A failed parse leaves the map unavailable and does not touch buffers.
        EmcPose pose;
        double joints[EMCMOT_MAX_JOINTS];
        fill_pose(&pose, 1);
        fill_joints(joints, 2);
        CHECK(mapped_joints_to_position(16, joints, &pose) == -1);
        CHECK(position_to_mapped_joints(16, &pose, joints) == -1);
        CHECK(((double *)&pose)[0] == 1 && joints[0] == 2);
    } else if (!strcmp(argv[1], "dup-disallowed")) {
        int axes[EMCMOT_MAX_JOINTS];
        CHECK(map_coordinates_to_jnumbers("XYY", 16, 0, axes) == -1);
        EmcPose pose;
        double joints[EMCMOT_MAX_JOINTS];
        fill_pose(&pose, 1);
        fill_joints(joints, 2);
        CHECK(mapped_joints_to_position(16, joints, &pose) == -1);
    } else if (!strcmp(argv[1], "dup-case")) {
        int axes[EMCMOT_MAX_JOINTS];
        // Case variations count as the same letter.
        CHECK(map_coordinates_to_jnumbers("xX", 16, 0, axes) == -1);
    } else if (!strcmp(argv[1], "identity")) {
        // identityKinematicsSetup/Forward/Inverse use the same map.
        kparms kp;
        memset(&kp, 0, sizeof kp);
        kp.max_joints = 16;
        kp.allow_duplicates = 1;
        double joints[EMCMOT_MAX_JOINTS];
        fill_joints(joints, 20);
        EmcPose pose;
        fill_pose(&pose, 700);
        // Before setup, forward/inverse are refused.
        CHECK(identityKinematicsForward(joints, &pose, NULL, NULL) == -1);
        CHECK(identityKinematicsInverse(&pose, joints, NULL, NULL) == -1);
        CHECK(identityKinematicsSetup(0, NULL, &kp) == -1);
        CHECK(identityKinematicsSetup(0, "XYYZ", NULL) == -1);
        CHECK(identityKinematicsSetup(0, "XYYZ", &kp) == 0);
        CHECK(identityKinematicsSetup(0, "X", &kp) == -1);
        CHECK(identityKinematicsForward(NULL, &pose, NULL, NULL) == -1);
        CHECK(identityKinematicsInverse(&pose, NULL, NULL, NULL) == -1);
        fill_pose(&pose, 700);
        CHECK(identityKinematicsForward(joints, &pose, NULL, NULL) == 0);
        double *p = (double *)&pose;
        CHECK(p[0] == 20 && p[1] == 21 && p[2] == 23);
        CHECK(p[3] == 703 && p[8] == 708);
        double out[EMCMOT_MAX_JOINTS];
        for (int j = 0; j < EMCMOT_MAX_JOINTS; ++j) out[j] = -999.0 - j;
        CHECK(identityKinematicsInverse(&pose, out, NULL, NULL) == 0);
        CHECK(out[0] == 20 && out[1] == 21 && out[2] == 21 && out[3] == 23);
        CHECK(out[4] == -1003);
    } else if (!strcmp(argv[1], "identity-spaces")) {
        kparms kp = {.max_joints = 16, .allow_duplicates = 1};
        double joints[16] = {11, 22, 33};
        EmcPose pose = {0};
        CHECK(identityKinematicsSetup(0, "X Y Z A B C U V W X Y Z A B C U", &kp) == 0);
        CHECK(identityKinematicsForward(joints, &pose, NULL, NULL) == 0);
        CHECK(pose.tran.x == 11 && pose.tran.y == 22 && pose.tran.z == 33);
        CHECK(identityKinematicsInverse(&pose, joints, NULL, NULL) == 0);
        CHECK(joints[9] == 11 && joints[10] == 22 && joints[11] == 33);
    } else if (!strcmp(argv[1], "identity-setup-fails")) {
        kparms kp;
        memset(&kp, 0, sizeof kp);
        kp.max_joints = 16;
        kp.allow_duplicates = 1;
        CHECK(identityKinematicsSetup(0, "XYZQ", &kp) == -1);
        double joints[EMCMOT_MAX_JOINTS];
        fill_joints(joints, 20);
        EmcPose pose;
        fill_pose(&pose, 700);
        CHECK(identityKinematicsForward(joints, &pose, NULL, NULL) == -1);
    } else {
        fprintf(stderr, "unknown case %s\n", argv[1]);
        return 2;
    }
    return failures ? 1 : 0;
}
